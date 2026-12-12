#include "sim/card.hpp"

#include <cassert>
#include <cmath>
#include <span>
#include <vector>

#include "base/units.hpp"

namespace ultra::sim {

namespace {

double cardSamplesPerAirSample(double clock_ppm) {
    return 1.0 + clock_ppm * 1e-6;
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
    // The output buffer's silence, PTT off, leaves ahead of the client's first period.
    emit(std::vector<float>(config.output_latency_samples, 0.0F));
}

void VirtualCard::runPeriod() {
    assert(heard_.size() >= config_.period_samples);
    for (float& sample : period_in_) {
        sample = heard_.front();
        heard_.pop_front();
    }
    open_ptt_.push_back(client_.period(period_in_, period_out_));
    ++periods_;
    emit(period_out_);
}

// Card audio to the air. Air sample m is the card's output at position q = m * step, emitted only
// once the resampler has its look-ahead: a period's last samples leave during the next call, under
// their own PTT. Position q < output_latency is the buffer's silence; after it, client period
// (q - output_latency) / period_samples.
void VirtualCard::emit(std::span<const float> card_audio) {
    resampled_.clear();
    to_air_.process(card_audio, resampled_);
    const double step = cardSamplesPerAirSample(config_.clock_ppm);
    const std::size_t buffered = config_.output_latency_samples;
    const auto position_of = [step](std::size_t air) {
        return static_cast<std::size_t>(std::floor(static_cast<double>(air) * step));
    };
    for (const float sample : resampled_) {
        const std::size_t position = position_of(air_played_++);
        bool ptt = false;
        if (position >= buffered) {
            const std::size_t period = (position - buffered) / config_.period_samples;
            assert(period >= first_open_period_ && period - first_open_period_ < open_ptt_.size());
            ptt = open_ptt_[period - first_open_period_];
        }
        played_.push_back({.audio = sample, .ptt = ptt});
    }
    const std::size_t next_position = position_of(air_played_);
    while (next_position >= buffered &&
           first_open_period_ < (next_position - buffered) / config_.period_samples) {
        open_ptt_.pop_front();
        ++first_open_period_;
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
