#pragma once

// The OFDM call's rung command at the receiver (docs/design/engine.md, The OFDM rung command):
// after link's commander has taken each burst, a decoded descriptor retires the command it did not
// carry, rate's controller (when the station has a policy) wishes from the burst, and a harness's
// scripted wish (campaign C_sr, rate.md) replaces that wish at a named settled burst. Every
// scripted wish is reported as taken, ignored, carried or retired: an intervention is never
// silent. No audio and no clock.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "engine/scripted_outcome.hpp"
#include "link/rung_command.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

// What a call settles for its OFDM controller.
struct OfdmCall {
    Band band;
    RungCode first;             // the settled rung before any descriptor
    std::size_t payload_bytes;  // the announced stream's length (streamWindow)
    rate::LadderRate full_rate;
};

// The bursts the call's sender makes at `rung`, from the rules it cuts them by; no length where the
// band does not carry it.
rate::RungBursts rungBursts(const OfdmCall& call, RungCode rung);

// The OFDM controller with a policy, on the call's full rates, its announced stream `payload_bytes`
// long. nullopt without a policy or a reducer; a policy make() refuses is a configuration the
// station's check refused first.
std::optional<rate::OfdmController> ofdmController(
    const rate::OfdmReducer* reducer, const std::optional<rate::OfdmRatePolicy>& policy,
    const OfdmCall& call);

// A harness's wish (never the app's): at the call's `settled_burst`-th settled OFDM burst (one,
// counted from 1, whose descriptor decoded or a member was accepted), `rung` goes to link's
// commander in place of the controller's wish.
struct ScriptedWish {
    std::uint32_t settled_burst;
    RungCode rung;
};

// OFDM data rungs only, settled_burst from 1 and strictly increasing (so no duplicates).
bool validScriptedWishes(std::span<const ScriptedWish> wishes);

// The controller's members of one closed burst (`events`, its descriptor's verdict first, and
// `refused`, whether wire refused each): every member rx reported, failures included, with its
// information at every rung and whether its block was accepted. rate weighs at most `announced`
// slots (a decoded descriptor's count): rx accepts only a descriptor that names every slot of
// the expected shape, so none is dropped today, but a slot past the count was never sent and
// its noise would read as a fade.
std::vector<rate::OfdmSlot> ofdmSlots(std::span<const rx::RxEvent> events,
                                      const std::vector<bool>& refused,
                                      std::optional<std::size_t> announced);

struct ScriptedEvent {
    std::uint32_t settled_burst;  // the scripted entry's
    RungCode rung;
    ScriptedOutcome outcome;
};

class OfdmWishes {
   public:
    // `controller`: absent, the call holds (only scripted wishes are commanded). `scripted`: as
    // validScriptedWishes accepts.
    OfdmWishes(std::optional<rate::OfdmController> controller, std::vector<ScriptedWish> scripted);

    // One closed OFDM burst, after `commander.burst(...)` took it: `burst` as the controller
    // weighs it, `settled` the rung the burst proved (its decoded descriptor's, else an accepted
    // member's read rung; nullopt: nothing proven). Retires, wishes and reports in that order.
    std::vector<ScriptedEvent> burst(link::RungCommander& commander,
                                     const rate::OfdmBurstView& burst,
                                     std::optional<RungCode> settled);
    // A burst that closed on its decoded descriptor alone (rx cut it before any member): it
    // settles `rung` and retires as any decoded descriptor does, and is counted, but is not
    // weighed (its members' absence is rx's, not the channel's) and has no ACK of its own: a
    // scripted wish it triggers goes out on the next one.
    std::vector<ScriptedEvent> descriptorOnly(link::RungCommander& commander, RungCode rung);
    // Any other burst the commander took (a robust one, the sender having stepped down on its
    // own): a taken scripted wish that link no longer commands is retired. Nothing is counted,
    // weighed or wished.
    std::vector<ScriptedEvent> reconcile(const link::RungCommander& commander);

    // The OFDM side active again at `rung` after the robust side (rate::OfdmController::enter);
    // nothing without a controller.
    void enter(RungCode rung) {
        if (controller_) controller_->enter(rung);
    }

    std::uint32_t settledBursts() const { return settled_bursts_; }

   private:
    // Ends the taken scripted wish once `settled` carried it or link no longer commands it (and
    // is not provisional: a flip back would restore it).
    void endPending(const link::RungCommander& commander, std::optional<RungCode> settled,
                    std::vector<ScriptedEvent>& events);
    std::vector<ScriptedEvent> close(link::RungCommander& commander,
                                     const rate::OfdmBurstView* burst, bool descriptor,
                                     std::optional<RungCode> settled);

    std::optional<rate::OfdmController> controller_;
    std::vector<ScriptedWish> scripted_;
    std::size_t next_scripted_ = 0;
    std::uint32_t settled_bursts_ = 0;
    // A taken scripted wish not yet carried or retired.
    std::optional<ScriptedWish> pending_;
};

}  // namespace ultra::engine
