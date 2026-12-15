#pragma once

// The OFDM call's rung command at the receiver (docs/design/engine.md, The OFDM rung command):
// after link's commander has taken each burst, a decoded descriptor retires the command it did not
// carry, rate's controller (when the station has a policy) wishes from the burst, and a harness's
// scripted wish (campaign C_sr, rate.md) replaces that wish at a named settled burst. Every
// scripted wish is reported as taken, ignored, carried or retired: an intervention is never
// silent. No audio and no clock.

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "link/rung_command.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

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

enum class ScriptedOutcome : std::uint8_t {
    Taken,    // it became link's outstanding command
    Ignored,  // link ignored it: a command already out, a provisional rung, or the rung held
    Carried,  // a later burst settled at its rung: the sender moved
    Retired,  // dropped uncarried: a decoded descriptor elsewhere settled the burst after it
};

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

    std::uint32_t settledBursts() const { return settled_bursts_; }

   private:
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
