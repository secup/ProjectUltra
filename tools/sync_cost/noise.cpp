#include "sync_cost/noise.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <span>
#include <stdexcept>
#include <vector>

#include "sim/random.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::synccost {

namespace {

// The detector counts pairs. A parallel view of the same audio counts individual
// sweep clusters, using the detector's threshold and 5 ms maximum spread.
class Exposure {
   public:
    Exposure(const sync::ChirpGeometry& geometry, SampleTime duration)
        : detector_(geometry, sync::kFalseChirpsPerHour),
          correlator_(geometry),
          up_(detector_.threshold(), samplesFromSeconds(0.005)),
          down_(detector_.threshold(), samplesFromSeconds(0.005)),
          begin_(detector_.reportLag()),
          end_(begin_ + duration) {}

    void push(std::span<const float> samples) {
        found_.clear();
        detector_.push(samples, found_);
        for (const auto& pair : found_)
            if (inside(pair.start)) ++pairs;
        for (const float sample : samples) {
            const auto s = correlator_.step(sample);
            if (auto p = up_.step(s.position, s.up); p && inside(p->position)) ++up;
            if (auto p = down_.step(s.position, s.down); p && inside(p->position)) ++down;
        }
    }

    // Observe starts only in the interior. The trailing guard lets all of them
    // close in the live detector, with no silence or artificial end of stream.
    SampleTime length() const { return end_ + begin_; }
    double threshold() const { return detector_.threshold(); }
    double pairThreshold() const { return detector_.pairThreshold(); }
    SampleTime guard() const { return begin_; }
    std::uint64_t pairs = 0, up = 0, down = 0;

   private:
    bool inside(SampleTime start) const { return start >= begin_ && start < end_; }
    sync::ChirpDetector detector_;
    sync::ChirpCorrelator correlator_;
    sync::SweepTracker up_, down_;
    SampleTime begin_, end_;
    std::vector<sync::ChirpDetection> found_;
};

}  // namespace

void reportNoise(const sync::ChirpGeometry& geometry, std::uint64_t seed, std::uint64_t seconds) {
    if (seconds == 0) {
        std::cout << "Noise only: unmeasured.\n";
        return;
    }
    auto random = sim::Random(seed).child("noise-only");
    Exposure counts(geometry, samplesFromSeconds(static_cast<double>(seconds)));
    std::vector<float> audio(4096);
    for (SampleTime left = counts.length(); left > 0;) {
        const auto n = std::min(left, static_cast<SampleTime>(audio.size()));
        auto block = std::span(audio).first(static_cast<std::size_t>(n));
        for (float& sample : block)
            sample = static_cast<float>(random.gaussian());
        counts.push(block);
        left -= n;
    }
    const double hours = static_cast<double>(seconds) / 3600.0;
    const auto rate = [hours](std::uint64_t n) {
        return std::format("{} ({:.5f}/h)", n, static_cast<double>(n) / hours);
    };
    std::cout << std::format(
        "Noise only: {} s, pairs {}, up clusters {}, down clusters {} (each sweep's threshold "
        "{:.3f}, the pair's {:.3f}). False chirp budget {}/h.\n",
        seconds, rate(counts.pairs), rate(counts.up), rate(counts.down), counts.threshold(),
        counts.pairThreshold(), sync::kFalseChirpsPerHour);
    if (counts.pairs == 0)
        std::cout << std::format("Zero pairs, Poisson one-sided 95% upper {:.5f}/h.\n",
                                 -std::log(0.05) / hours);
}

void checkExposure() {
    const auto& g = sync::kWideChirp;
    const auto chirp = sync::dualChirp(g, 1.0);
    const auto size = static_cast<SampleTime>(chirp.size());
    Exposure counts(g, size);
    std::vector<float> samples(static_cast<std::size_t>(counts.length()));
    // A complete chirp inside, with a chirp in each guard. Split across calls.
    for (const auto offset : {-size, SampleTime{0}, size})
        std::ranges::copy(chirp, samples.begin() + counts.guard() + offset + size / 8);
    const auto split = static_cast<std::size_t>(counts.guard() + size / 3);
    counts.push(std::span(samples).first(split));
    counts.push(std::span(samples).subspan(split));
    if (counts.up != 1 || counts.down != 1 || counts.pairs != 1)
        throw std::logic_error("count one interior chirp and both sweeps, excluding guards");
}

}  // namespace ultra::synccost
