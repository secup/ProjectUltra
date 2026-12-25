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
#include "rx/channel_sense.hpp"

namespace ultra::app {

class StationController::Station final : public audio::CardCallback {
   public:
    Station(const StationPlan& plan, HeardQueue& heard)
        : core(plan.station),
          tap_(heard, plan.card.period_samples),
          by_vox_(plan.ptt.kind == audio::PttKind::Vox),
          clear_first_(rx::ChannelSense::clearSamples(plan.station.band)) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const SampleTime first = core.now();
        tap_.listen(heard.size(), [this, first](std::size_t i) {
            return core.hears(first + static_cast<SampleTime>(i));
        });
        const bool line = core.period(heard, played);
        tap_.period(heard, played);
        keying.note(first, by_vox_ ? soundsIn(played) : line);
        if (core.transmitting()) opening_ = false;
        return line;
    }
    // What its radio may be asked now, from any thread.
    rig::RadioUse use() const {
        if (keys_soon_) return rig::RadioUse::Station;
        return listensLongEnough() ? rig::RadioUse::Soon : rig::radioUse(core);
    }
    // A call was placed and has not keyed yet; false too before it may key whatever is heard.
    void opens(bool opening) { opening_ = opening; }
    // The call has not keyed yet, and waits for the frequency.
    bool waitsToOpen() const {
        const engine::StationStatus now = core.status();
        return opening_ && now.frequency && now.frequency->waiting_since && !core.transmitting();
    }
    // The core was told, or is about to be, to key what its status does not show.
    void keysSoon(bool soon) { keys_soon_ = soon; }
    engine::StationCore core;
    KeyEdges keying;

   private:
    // Its key-down is further off than a caller's answer: nothing must be heard for seconds before
    // it. A call's later key-downs, unanswered, may come as soon as the frequency is clear.
    bool listensLongEnough() const {
        const engine::StationStatus now = core.status();
        if (!opening_ || core.transmitting() || now.receiving) return false;
        return now.frequency && now.frequency->waiting_since &&
               clear_first_ - now.frequency->reading.clear_for >
                   samplesFromMs(rig::kAnswerRoom.count());
    }
    // A VOX has no line: it is keyed from the transmission's first sound to its end.
    bool soundsIn(std::span<const float> played) const {
        return std::ranges::any_of(played, [](float sample) { return sample != 0.0F; }) ||
               (keying.keyed() && core.transmitting());
    }

    HeardTap tap_;
    bool by_vox_;
    SampleTime clear_first_;  // nothing heard for this long before a call's first key-down
    std::atomic<bool> opening_{false};
    std::atomic<bool> keys_soon_{false};
};

}  // namespace ultra::app
