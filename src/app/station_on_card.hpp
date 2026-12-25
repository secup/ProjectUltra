#pragma once

// The station a StationController runs, on its sound card's callback. For that class alone.

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <span>

#include "app/heard_audio.hpp"
#include "app/key_edges.hpp"
#include "app/station_controller.hpp"
#include "rig/radio_use.hpp"

namespace ultra::app {

class StationController::Station final : public audio::CardCallback {
   public:
    Station(const StationPlan& plan, HeardQueue& heard)
        : core(plan.station),
          tap_(heard, plan.card.period_samples),
          by_vox_(plan.ptt.kind == audio::PttKind::Vox) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const SampleTime first = core.now();
        tap_.listen(heard.size(), [this, first](std::size_t i) {
            return core.hears(first + static_cast<SampleTime>(i));
        });
        const bool line = core.period(heard, played);
        tap_.period(heard, played);
        keying.note(first, by_vox_ ? soundsIn(played) : line);
        return line;
    }
    // What its radio may be asked now, from any thread.
    rig::RadioUse use() const { return keys_soon_ ? rig::RadioUse::Station : rig::radioUse(core); }
    // The core was told, or is about to be, to key what its status does not show.
    void keysSoon(bool soon) { keys_soon_ = soon; }
    engine::StationCore core;
    KeyEdges keying;

   private:
    // A VOX has no line: it is keyed from the transmission's first sound to its end.
    bool soundsIn(std::span<const float> played) const {
        return std::ranges::any_of(played, [](float sample) { return sample != 0.0F; }) ||
               (keying.keyed() && core.transmitting());
    }

    HeardTap tap_;
    bool by_vox_;
    std::atomic<bool> keys_soon_{false};
};

}  // namespace ultra::app
