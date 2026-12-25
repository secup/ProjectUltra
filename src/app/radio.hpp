#pragma once

// The radio as a station's owner holds it: its sound card and, unless its VOX keys it, its transmit
// switch (docs/design/app.md, Keying). The switch is let go before the card stops.

#include <memory>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/operator_settings.hpp"
#include "audio/ptt_line.hpp"
#include "audio/sound_card.hpp"

namespace ultra::app {

class Radio {
   public:
    // Opens the plan's card, that will call `station`, which outlives this, and its switch, the
    // radio released; none, and `error`, when either cannot be.
    static std::unique_ptr<Radio> open(const Machine& machine, const StationPlan& plan,
                                       audio::CardCallback& station, std::string& error);

    bool start(std::string& error) { return card_->start(error); }
    // Releases the radio, then stops the card. A release that does not get through is tried for up
    // to three seconds; mayTransmit() tells of one that never did.
    void stop();
    // Empty while the station runs on it, else why it does not: the card's fault or the switch's.
    // Every one is terminal.
    std::string fault();
    // No command gets through, and the radio may be keyed: only its operator can release it.
    bool mayTransmit();
    // The longest its switch took to answer; none for VOX.
    std::optional<double> slowestCommandMs() const;
    std::string captureName() const { return card_->captureName(); }
    std::string playbackName() const { return card_->playbackName(); }

   private:
    explicit Radio(std::unique_ptr<Card> card) : card_(std::move(card)) {}

    std::unique_ptr<Card> card_;
    std::unique_ptr<audio::PttLine> line_;  // after the card it follows: destroyed first
    bool released_ = true;                  // false once the line closed without a release
};

}  // namespace ultra::app
