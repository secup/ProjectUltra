#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

#include "sim/air.hpp"

namespace ultra::parity {

// Air records even filter ringing in an otherwise silent gap as clipped.
// Independently require that *every* nonzero sample produced by the station
// was within the radio's on-air spans, before any resampling. No threshold.
class ObservedCard final : public sim::CardClient {
   public:
    ObservedCard(sim::CardClient& client, const sim::CardConfig& config) : client_(client) {
        if (config.clock_ppm != 0.0 || config.output_latency_samples != 0)
            throw std::invalid_argument("playout audit requires matched zero-delay clocks");
    }

    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool ptt = client_.period(heard, played);
        for (const float x : played) {
            if (!std::isfinite(x)) throw std::runtime_error("nonfinite station output");
            if (x != 0.0F) {
                if (!audio_.empty() && audio_.back().end == now_)
                    ++audio_.back().end;
                else
                    audio_.push_back({now_, now_ + 1});
            }
            ++now_;
        }
        return ptt;
    }

    // The card can be ahead of the last air sample by its lookahead. Do
    // not require a transmission for future output beyond the observation.
    SampleTime check(const sim::StationAirSpans& radio, SampleTime until) const {
        if (until < 0 || until > now_) throw std::runtime_error("missing playout coverage");
        auto gate = radio.on_air.begin();
        for (const auto span : audio_) {
            if (span.begin >= until) break;
            while (gate != radio.on_air.end() && gate->end <= span.begin)
                ++gate;
            if (gate == radio.on_air.end() || gate->begin > span.begin ||
                gate->end < std::min(until, span.end))
                throw std::runtime_error("station audio fell outside PTT");
        }
        SampleTime outside = 0;
        for (const auto span : radio.clipped)
            outside += std::max<SampleTime>(0, std::min(until, span.end) - span.begin);
        return outside;
    }

   private:
    sim::CardClient& client_;
    SampleTime now_ = 0;
    std::vector<sim::AirSpan> audio_;
};

}  // namespace ultra::parity
