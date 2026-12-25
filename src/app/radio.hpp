#pragma once

// The radio as a station's owner holds it: its sound card, its transmit switch unless its VOX keys
// it, and its CAT where the settings name a radio (docs/design/app.md, Keying). The radio is let go
// before the card stops.

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/operator_settings.hpp"
#include "audio/ptt_line.hpp"
#include "audio/sound_card.hpp"
#include "rig/radio.hpp"
#include "rig/radio_use.hpp"

namespace ultra::app {

class Radio {
   public:
    // Opens the plan's card, that will call `station`, which outlives this; none, and `error`, when
    // it cannot be.
    static std::unique_ptr<Radio> open(const Machine& machine, const StationPlan& plan,
                                       audio::CardCallback& station, std::string& error);
    // Before start: reaches what keys the radio and its CAT, and releases it. False, and `error`,
    // when that fails. A radio on CAT may take seconds, so any one thread may do it. `use`: what
    // the radio may be asked now (rig::radioUse), called from two threads until stop().
    bool connect(const Machine& machine, const StationPlan& plan,
                 std::function<rig::RadioUse()> use, std::string& error);

    bool start(std::string& error) { return card_->start(error); }
    // Releases the radio, then stops the card. A release that does not get through is tried for up
    // to three seconds; mayTransmit() tells of one that never did.
    void stop();
    // Empty while the station runs on it, else why it does not: the card's fault or the switch's.
    // Every one is terminal.
    std::string fault();
    // No command gets through, and the radio may be keyed: only its operator can release it.
    bool mayTransmit();
    // As far as its switch answered; never for VOX.
    bool keyed() const { return line_ && keys_ && line_->keyed(); }
    // The radio on CAT; null where the settings name none.
    rig::Radio* cat() { return cat_.get(); }
    // CAT can say, while the radio is keyed, whether it transmits.
    bool tellsWhenKeyed() const { return cat_ && cat_->tellsWhenKeyed(); }
    // The longest its switch took to answer; none for VOX.
    std::optional<double> slowestCommandMs() const;
    std::string captureName() const { return card_->captureName(); }
    std::string playbackName() const { return card_->playbackName(); }

   private:
    explicit Radio(std::unique_ptr<Card> card) : card_(std::move(card)) {}

    std::unique_ptr<Card> card_;
    std::shared_ptr<rig::Radio> cat_;
    std::unique_ptr<audio::PttLine> line_;  // after the card it follows: destroyed first
    bool keys_ = false;                     // by the line: not for VOX, whose line only asks CAT
    bool released_ = true;                  // false once the line closed without a release
};

}  // namespace ultra::app
