#include "v1_card.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include "sweep_common/stations.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::parity {

V1Card::V1Card(const sim::StationConfig& radio, const char* local, const char* peer,
               const char* receive_dir, bool call_narrow)
    : timing_(sweep::stationKeying(radio.keying, radio.card)),
      playout_(timing_, 16),
      capture_(radio.card.period_samples) {
    if (timing_.method != audio::KeyingMethod::Ptt)
        throw std::invalid_argument("v1 common card requires PTT");
    const V1Config config{local, peer, receive_dir, {this, queue, active}, call_narrow ? 1 : 0};
    station_.reset(pu_v1_create(&config));
    if (!station_) throw std::runtime_error("cannot create v1 station");
}

int V1Card::queue(void* card, const float* samples, std::size_t count) noexcept {
    if (!samples || !count) return 0;
    try {
        return static_cast<V1Card*>(card)->submit({samples, count}) ? 1 : 0;
    } catch (...) {
        return 0;
    }
}

int V1Card::active(void* card) noexcept {
    const auto& self = *static_cast<const V1Card*>(card);
    return self.playout_.busy() || self.report_.samples < self.tail_until_ ? 1 : 0;
}

bool V1Card::submit(std::span<const float> samples) {
    // v1 scales the real samples. Match the common radio's PEP with one
    // gain on the entire key-down, preserving every guard and relative level.
    if (!std::ranges::all_of(samples, [](float x) { return std::isfinite(x); })) return false;
    const double raw = tx::envelopePeak(samples);
    if (!std::isfinite(raw) || raw <= 0.0) return false;
    const double gain = sweep::kPeak / raw;
    std::vector<float> scaled;
    scaled.reserve(samples.size());
    for (float x : samples) {
        const double y = static_cast<double>(x) * gain;
        if (!std::isfinite(y) || std::abs(y) > 1.0) return false;
        scaled.push_back(static_cast<float>(y));
    }
    levels_.push_back({report_.samples, samples.size(), raw, gain});
    return playout_.submit({.decided = report_.samples,
                            .audio = std::make_unique<audio::KeyDownAudio>(std::move(scaled))});
}

bool V1Card::period(std::span<const float> heard, std::span<float> played) {
    if (heard.size() != capture_.size() || played.size() != capture_.size())
        throw std::runtime_error("unexpected v1 card period");
    const SampleTime start = report_.samples;
    for (std::size_t i = 0; i < heard.size(); ++i) {
        const auto at = start + static_cast<SampleTime>(i) - timing_.input_latency;
        capture_[i] = playout_.deaf(at) ? 0.0F : heard[i];
    }
    if (!pu_v1_period(station_.get(), capture_.data(), capture_.size(), &report_))
        throw std::runtime_error("v1 station callback failed");
    const bool line = playout_.period(start, played);
    audio::KeyDownReport sent{};
    while (playout_.takeReport(sent)) {
        if (sent.first_missing || sent.frame_end != sent.planned_end ||
            completed_ >= levels_.size() ||
            sent.frame_end - sent.frame_start != static_cast<SampleTime>(levels_[completed_].count))
            throw std::runtime_error("v1 playout report disagrees with queued samples");
        levels_[completed_].frame_start = sent.frame_start;
        levels_[completed_].frame_end = sent.frame_end;
        ++completed_;
        // v1's logical busy margin is applied once at the end of the queue.
        // Do not add audio, prolong physical PTT or erase input for that margin.
        tail_until_ = sent.frame_end + sweep::samplesOf(0.1);
    }
    return line;
}

}  // namespace ultra::parity
