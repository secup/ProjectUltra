#pragma once

// The station a StationController runs, on its sound card's callback. For that class alone.

#include <atomic>
#include <cstddef>
#include <span>

#include "app/heard_audio.hpp"
#include "app/station_controller.hpp"
#include "rig/radio_use.hpp"

namespace ultra::app {

class StationController::Station final : public audio::CardCallback {
   public:
    Station(const StationPlan& plan, HeardQueue& heard)
        : core(plan.station),
          answering(plan.station.answering),
          tap_(heard, plan.card.period_samples) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const SampleTime first = core.now();
        tap_.listen(heard.size(), [this, first](std::size_t i) {
            return core.hears(first + static_cast<SampleTime>(i));
        });
        const bool keyed = core.period(heard, played);
        tap_.period(heard, played);
        return keyed;
    }
    // What its radio may be asked now, from any thread.
    rig::RadioUse use() const { return rig::radioUse(core, answering); }
    engine::StationCore core;
    std::atomic<session::Answering> answering;  // what `core` was last given

   private:
    HeardTap tap_;
};

}  // namespace ultra::app
