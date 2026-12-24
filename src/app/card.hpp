#pragma once

// The sound card as a station's owner sees it: it runs, or it says why it no longer does. A real
// one, or in a test the simulator's.

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

class Card {
   public:
    Card() = default;
    virtual ~Card() = default;
    Card(const Card&) = delete;
    Card& operator=(const Card&) = delete;

    virtual bool start(std::string& error) = 0;
    virtual void stop() = 0;
    // Empty while the card runs the station's periods, else why it does not. Every fault is
    // terminal: the station has lost its clock. Once stopped, what went wrong before the stop.
    virtual std::string fault() = 0;
    // The devices opened, by name.
    virtual std::string captureName() const = 0;
    virtual std::string playbackName() const = 0;
};

// What a station needs of the machine it runs on.
struct Machine {
    engine::Threading threading;
    // Opens a card that will call `callback`, which outlives it; none, and `error`, when it cannot.
    std::function<std::unique_ptr<Card>(const audio::SoundCardConfig&, audio::CardCallback&,
                                        std::string&)>
        open;
    // A station's session seed: another one at every start (engine::StationSettings::seed).
    std::function<std::uint64_t()> seed;
};

// This computer: its sound cards, the station's own threads, a seed off its clock.
Machine thisMachine();

}  // namespace ultra::app
