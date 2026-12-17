#include "sim/card.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <span>
#include <vector>

#include "base/units.hpp"

namespace ultra::sim {

namespace {

double cardSamplesPerAirSample(double clock_ppm) {
    return 1.0 + fractionFromPpm(clock_ppm);
}

}  // namespace

VirtualCard::VirtualCard(const CardConfig& config, CardClient& client)
    : config_(config),
      client_(client),
      to_air_(kCardResampler, kSampleRateHz, cardSamplesPerAirSample(config.clock_ppm)),
      from_air_(kCardResampler, kSampleRateHz, 1.0 / cardSamplesPerAirSample(config.clock_ppm)),
      period_in_(config.period_samples),
      period_out_(config.period_samples),
      input_latency_(0) {
    assert(config.period_samples > 0);
    // Input buffering: the air hands over at most one period per block, and to play that block the
    // card may run one period more than the block holds, plus its clock's share and both
    // resamplers' look-ahead. With this much buffered, a period never waits for the air.
    const auto period = static_cast<double>(config.period_samples);
    const auto prefill = config.period_samples +
                         static_cast<std::size_t>(std::ceil(period * (1.0 + dsp::kMaxStepOffset))) +
                         2 * (to_air_.halfWidth() + from_air_.halfWidth()) + 2;
    heard_.assign(prefill, 0.0f);
    input_latency_ = prefill;
    // The output buffer's silence plays ahead of the first callback's audio.
    resample(std::vector<float>(config.output_latency_samples, 0.0F));
}

void VirtualCard::runPeriod() {
    assert(heard_.size() >= config_.period_samples);
    for (float& sample : period_in_) {
        sample = heard_.front();
        heard_.pop_front();
    }
    ptt_.push_back(client_.period(period_in_, period_out_));
    ++periods_;
    resample(period_out_);
    stamp();
}

void VirtualCard::resample(std::span<const float> card_audio) {
    resampled_.clear();
    to_air_.process(card_audio, resampled_);
    unkeyed_.insert(unkeyed_.end(), resampled_.begin(), resampled_.end());
}

// Air sample m plays card position q = m * step: its audio from the resampler (emitted once the
// resampler has its look-ahead), its PTT that of the callback that ran at q, period
// q / period_samples. A sample waits for both.
void VirtualCard::stamp() {
    const double step = cardSamplesPerAirSample(config_.clock_ppm);
    const auto period_of = [step, this](std::size_t air) {
        const auto position = static_cast<std::size_t>(std::floor(static_cast<double>(air) * step));
        return position / config_.period_samples;
    };
    while (!unkeyed_.empty() && period_of(air_stamped_) < periods_) {
        const std::size_t period = period_of(air_stamped_);
        assert(period >= first_ptt_period_);
        played_.push_back({.audio = unkeyed_.front(), .ptt = ptt_[period - first_ptt_period_]});
        unkeyed_.pop_front();
        ++air_stamped_;
    }
    // Retire the periods behind the next sample, but only those issued: a one-sample period at a
    // fast clock skips one (position 10,000 to 10,002), and the next sample's may not have run.
    const std::size_t behind = std::min(periods_, period_of(air_stamped_));
    while (first_ptt_period_ < behind) {
        assert(!ptt_.empty());
        ptt_.pop_front();
        ++first_ptt_period_;
    }
}

void VirtualCard::play(std::span<PlayedSample> played) {
    while (played_.size() < played.size())
        runPeriod();
    for (PlayedSample& sample : played) {
        sample = played_.front();
        played_.pop_front();
    }
}

void VirtualCard::hear(std::span<const float> audio) {
    resampled_.clear();
    from_air_.process(audio, resampled_);
    heard_.insert(heard_.end(), resampled_.begin(), resampled_.end());
}

}  // namespace ultra::sim
