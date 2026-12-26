#pragma once

// The radio as a station's owner holds it: its sound card, its transmit switch unless its VOX keys
// it, and its CAT where the settings name a radio (docs/design/app.md, Keying). The radio is let go
// before the card stops.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "app/card.hpp"
#include "app/operator_settings.hpp"
#include "audio/ptt_line.hpp"
#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"
#include "rig/radio.hpp"
#include "rig/radio_use.hpp"

namespace ultra::app {

// What keys a radio and reaches it by CAT, once opened. Each opening may pulse a serial port's
// lines, so a station that starts again on the same radio goes on with it. It has one holder, which
// closes it: a port opens for no second one.
struct RadioConnection {
    audio::PttConfig ptt;
    std::optional<rig::RadioConfig> radio;
    std::unique_ptr<audio::PttSwitch> keying;  // null: VOX, with no CAT to ask by
    std::shared_ptr<rig::Radio> cat;

    // Whether it is what `plan` asks for.
    bool serves(const RadioPlan& plan) const;
};

// The fault of a radio that may still be transmitting.
inline constexpr const char* kNoRelease = "no response to the PTT release command";

class Radio {
   public:
    // Opens the card, that will call `station`, which outlives this; none, and `error`, when
    // it cannot be.
    static std::unique_ptr<Radio> open(const Machine& machine, const audio::SoundCardConfig& card,
                                       audio::CardCallback& station, std::string& error);
    // Before start: reaches what keys the radio and its CAT, and releases it. False, and `error`,
    // when that fails. A radio on CAT may take seconds, so any one thread may do it. `use`: what
    // the radio may be asked now (rig::radioUse), called from two threads until stop().
    // `kept`: what another Radio, stopped, had open, for this one to go on with if it serves the
    // plan, at once then and with the `use` it has; closed before anything is opened if not.
    bool connect(const Machine& machine, const RadioPlan& plan, std::function<rig::RadioUse()> use,
                 RadioConnection kept, std::string& error);

    bool start(std::string& error) { return card_->start(error); }
    // Releases the radio, then stops the card. A release that does not get through is tried for up
    // to three seconds; mayTransmit() tells of one that never did.
    void stop();
    // Stopped: what it leaves open.
    RadioConnection takeConnection() { return std::move(connection_); }
    // Empty while the station runs on it, else why it does not: the card's fault or the switch's.
    // Every one is terminal.
    std::string fault();
    // No command gets through, and the radio may be keyed: only its operator can release it.
    bool mayTransmit();
    // As far as its switch answered; never for VOX.
    bool keyed() const { return line_ && keys_ && line_->keyed(); }
    // The radio on CAT; null where the settings name none.
    rig::Radio* cat() { return connection_.cat.get(); }
    // Tells the station when the radio stands on another frequency or mode than at the last look,
    // by a command or by its own knob: it then listens anew. False until the station has taken
    // that, which the next look tries again: no call goes out before.
    bool followDial(engine::StationCore& station);
    // CAT can say, while the radio is keyed, whether it transmits.
    bool tellsWhenKeyed() const { return connection_.cat && connection_.cat->tellsWhenKeyed(); }
    // The longest its switch took to answer; none for VOX.
    std::optional<double> slowestCommandMs() const;
    std::string captureName() const { return card_->captureName(); }
    std::string playbackName() const { return card_->playbackName(); }

   private:
    explicit Radio(std::unique_ptr<Card> card) : card_(std::move(card)) {}

    bool openConnection(const Machine& machine, const RadioPlan& plan,
                        std::function<rig::RadioUse()> use, std::string& error);

    std::unique_ptr<Card> card_;
    RadioConnection connection_;
    std::unique_ptr<audio::PttLine> line_;  // after the card it follows: destroyed first
    bool keys_ = false;                     // by the line: not for VOX, whose line only asks CAT
    std::optional<std::int64_t> dial_hz_;   // where the station listened last, as the radio says
    std::string dial_mode_;
    bool retuned_ = false;  // the station does not know it yet
    bool released_ = true;  // false once the line closed without a release
};

}  // namespace ultra::app
