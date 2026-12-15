#include "air.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "base/design_channel.hpp"
#include "base/rung.hpp"
#include "dsp/analytic.hpp"
#include "signature.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace cs {

namespace {
constexpr double kPeak = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr double kDialHz = 7.3;
// The receive chain's start-up: an overlap-save FIR's output n has its whole input history from
// its FFT length on (a block's delay plus taps - 1), and the chain's are in series. 6144 covers
// the 4096-point IF (any filter of 2048 taps or fewer) then the 2048-point analytic filter;
// chainRefusal checks it per run.
constexpr std::size_t kSettle = 6144;
// The lead: 29 whole segments from the start-up, then a guard before the first candidate the
// null scores, longer than the chain's memory (its taps, IF and analytic, less one each), so no
// antenna sample reaches both the reference and a score: 3000 holds every IF that settles in
// kSettle with the analytic filter (2482 at 300-2700/150 tilted +-12 dB; Codex 133507).
constexpr std::size_t kLeadSegments = 29;
constexpr std::size_t kNullGuard = 3000;
constexpr std::size_t kLead = kSettle + kLeadSegments * kSegment + kNullGuard;
constexpr std::size_t kTail = 14400;
constexpr ultra::dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};
}  // namespace

namespace {
std::size_t overlapSaveLength(std::size_t taps) {
    std::size_t length = 1;
    while (length < 2 * taps)
        length *= 2;
    return length;
}
}  // namespace

std::optional<std::string> chainRefusal(const IfChoice& if_filter) {
    const std::size_t analytic_taps = ultra::dsp::analyticTaps(kAnalytic, kFs).size();
    const std::size_t if_taps = if_filter ? if_filter->taps().size() : 0;
    const std::size_t settle =
        overlapSaveLength(analytic_taps) + (if_filter ? overlapSaveLength(if_taps) : 0);
    const std::size_t memory = analytic_taps - 1 + (if_filter ? if_taps - 1 : 0);
    if (settle > kSettle)
        return "the receive chain settles in " + std::to_string(settle) +
               " samples, after the lead's " + std::to_string(kSettle);
    if (memory > kNullGuard)
        return "the receive chain remembers " + std::to_string(memory) +
               " samples, past the lead's guard of " + std::to_string(kNullGuard);
    return std::nullopt;
}

ChannelKind parseChannel(const std::string& s) {
    if (s == "good") return ChannelKind::Good;
    if (s == "moderate") return ChannelKind::Moderate;
    if (s == "poor") return ChannelKind::Poor;
    return ChannelKind::Awgn;
}

double rayDelayS(ChannelKind channel) {
    if (channel == ChannelKind::Moderate) return ultra::kItuModerate.delay_s;
    if (channel == ChannelKind::Poor) return ultra::kItuPoor.delay_s;
    return ultra::kItuGood.delay_s;
}

Heard transmit(std::span<const float> signature, double snr_db, ChannelKind channel, bool real_sync,
               std::uint64_t seed, const IfChoice& if_filter) {
    using namespace ultra;
    const tx::Controlled controlled =
        tx::controlPeak(signature, tx::robustPeakControl(Modulation::Fsk16), kPeak);
    std::vector<float> audio(kLead, 0.0F);
    const std::size_t chirp_at = audio.size();
    const std::vector<float> chirp = sync::dualChirp(sync::kWideChirp, kPeak);
    audio.insert(audio.end(), chirp.begin(), chirp.end());
    const std::size_t frame_at = audio.size();
    const std::size_t start = frame_at - controlled.lead;
    audio.resize(std::max(audio.size(), start + controlled.samples.size()) + kTail, 0.0F);
    for (std::size_t n = 0; n < controlled.samples.size(); ++n)
        audio[start + n] += controlled.samples[n];

    const sim::Random random = sim::Random(seed).child("channel");
    dsp::AnalyticFilter tx_analytic(kAnalytic, kFs);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, kPeak, kNoiseSigma);
    path_config.dial_offset_hz = kDialHz;
    if (channel == ChannelKind::Good) path_config.fading = kItuGood;
    if (channel == ChannelKind::Moderate) path_config.fading = kItuModerate;
    if (channel == ChannelKind::Poor) path_config.fading = kItuPoor;
    sim::Path path(path_config, random.child("path"));
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    receiver_config.if_filter = if_filter;
    sim::Receiver receiver(receiver_config, random.child("receiver"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kFs);
    Heard out;
    out.analytic.resize(audio.size());
    rx_analytic.process(heard, out.analytic);

    const double tx_delay = static_cast<double>(tx_analytic.delaySamples());
    // The receiver's delays: the IF filter's (in `heard`, so the chirp detector sees it) and the
    // analytic filter's (after it).
    const double if_delay = static_cast<double>(receiver.latencySamples());
    const double rx_delay = static_cast<double>(rx_analytic.delaySamples());
    const double true_first = static_cast<double>(frame_at) + tx_delay + if_delay + rx_delay;
    double first = true_first;
    out.cfo_hz = kDialHz;
    if (real_sync) {
        sync::ChirpDetector detector(sync::kWideChirp, 1.0);
        std::vector<sync::ChirpDetection> found;
        detector.push(heard, found);
        detector.finish(found);
        const double true_chirp = static_cast<double>(chirp_at) + tx_delay + if_delay;
        double best = std::numeric_limits<double>::infinity();
        const sync::ChirpDetection* hit = nullptr;
        for (const sync::ChirpDetection& d : found) {
            const double at = static_cast<double>(d.start) + d.start_fraction;
            if (std::abs(at - true_chirp) < std::min(best, 2400.0)) {
                best = std::abs(at - true_chirp);
                hit = &d;
            }
        }
        if (hit == nullptr) {
            out.chirp_found = false;
            return out;
        }
        first = static_cast<double>(hit->start) + hit->start_fraction +
                static_cast<double>(frame_at - chirp_at) + rx_delay;
        out.cfo_hz = hit->cfo_hz;
    }
    out.first = static_cast<std::size_t>(std::lround(first));
    out.timing_error = static_cast<double>(out.first) - true_first;
    out.noise = noiseSumsPerBin(out.analytic, kSettle, chirp_at, out.cfo_hz);
    return out;
}

NoiseRecord noiseOnly(double seconds, std::uint64_t seed, const IfChoice& if_filter) {
    using namespace ultra;
    const std::size_t total = kLead + static_cast<std::size_t>(seconds * kFs);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    receiver_config.if_filter = if_filter;
    sim::Receiver receiver(receiver_config, sim::Random(seed).child("channel").child("receiver"));
    std::vector<float> heard(total);
    for (std::size_t n = 0; n < total; ++n)
        heard[n] = receiver.step(0.0F, false);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kFs);
    NoiseRecord out;
    out.analytic.resize(total);
    rx_analytic.process(heard, out.analytic);
    out.first = kLead;
    out.noise = noiseSumsPerBin(out.analytic, kSettle, kLead, kDialHz);
    return out;
}

BinNoiseSums knownNoise(const IfChoice& if_filter) {
    const NoiseRecord rec = noiseOnly(300.0, 0x6e6f697365ULL, if_filter);
    return noiseSumsPerBin(rec.analytic, kSettle, rec.analytic.size(), kDialHz);
}

}  // namespace cs
