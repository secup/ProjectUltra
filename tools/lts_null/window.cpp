#include "lts_null/window.hpp"

#include <algorithm>
#include <limits>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "rx/analytic_design.hpp"
#include "sim/receiver.hpp"
#include "sweep_common/reply_window.hpp"
#include "sync/lts_window_scan.hpp"

namespace ultra::ltsnull {

namespace {

constexpr std::size_t kStep = 1024;     // rx's step (RobustReceiver::kStepSamples)
constexpr double kPriorSpanHz = 20.0;   // the prior is drawn uniformly in +-20 Hz
constexpr double kNoiseGainDb = -20.0;  // unit noise 20 dB below the card's full scale

// The scene's sound-card samples.
std::vector<float> sceneAudio(Scene scene, std::size_t samples, const sim::Random& random) {
    std::vector<float> audio(samples, 0.0F);
    if (scene == Scene::Silence) return audio;
    sim::Receiver receiver({.noise_sigma = 1.0, .rx_gain_db = kNoiseGainDb}, random.child("noise"));
    for (float& sample : audio)
        sample = receiver.step(0.0F, false);
    return audio;
}

// The window's candidates as rx finds them: the stream arriving a step at a time.
std::size_t readsAsRx(const sync::LtsSearch& search, std::span<const dsp::Complex> analytic,
                      double cfo_hz, SampleTime from, SampleTime to) {
    sync::LtsWindowScan scan(search, from, to);
    std::vector<sync::LtsCandidate> found;
    for (std::size_t end = std::min(kStep, analytic.size()); !scan.complete();
         end = std::min(end + kStep, analytic.size())) {
        scan.advance(analytic.first(end), 0, cfo_hz, found);
        if (end == analytic.size()) scan.finish();
    }
    return found.size();
}

}  // namespace

sync::LtsSearch nullSearch(const phy::OfdmGeometry& geometry, double false_per_window) {
    return {geometry, sweep::kReplyStarts, false_per_window};
}

WindowCounts nullWindow(const sync::LtsSearch& search, Scene scene, const sim::Random& random) {
    dsp::AnalyticFilter filter(rx::kReceiverAnalytic, kSampleRateHz);
    const auto pair = static_cast<SampleTime>(search.pairSamples());
    const auto delay = static_cast<SampleTime>(phy::kDesignDelaySamples);
    // The filter's whole response, then the search's context, before the window's first start;
    // after its last peak, the span that decides it.
    const SampleTime from = 2 * static_cast<SampleTime>(filter.delaySamples()) + 1 + 2 * pair;
    const SampleTime to = from + static_cast<SampleTime>(sweep::kReplyStarts) - 1;
    const SampleTime last_peak = to + delay;
    const auto samples = static_cast<std::size_t>(last_peak + delay + 2 * pair) + kStep;
    const std::vector<float> audio = sceneAudio(scene, samples, random);
    std::vector<dsp::Complex> analytic(samples);
    filter.process(audio, analytic);

    WindowCounts counts;
    sim::Random prior = random.child("prior");
    counts.cfo_hz = kPriorSpanHz * (2.0 * prior.uniform() - 1.0);
    const std::vector<double> statistic = search.statistic(analytic, 0, counts.cfo_hz);
    for (SampleTime peak = from; peak <= last_peak; ++peak) {
        const double value = statistic[static_cast<std::size_t>(peak)];
        counts.crossings += value >= search.threshold() ? 1 : 0;
        counts.max_statistic = std::max(counts.max_statistic, value);
    }
    constexpr SampleTime kAnywhere = std::numeric_limits<SampleTime>::max() / 4;
    for (const sync::LtsCandidate& c :
         search.find(analytic, 0, counts.cfo_hz, -kAnywhere, kAnywhere).candidates)
        counts.retained += c.peak >= from && c.peak <= last_peak ? 1 : 0;
    counts.reads = readsAsRx(search, analytic, counts.cfo_hz, from, to);
    return counts;
}

}  // namespace ultra::ltsnull
