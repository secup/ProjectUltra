#pragma once

// The sound card as a station's owner sees it: it runs, or it says why it no longer does. A real
// one, or in a test the simulator's.

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "audio/ptt.hpp"
#include "audio/sound_card.hpp"
#include "base/sample_time.hpp"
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
    // For the line that keys the radio (audio::PttLine::Source), from any thread: how often the
    // station's PTT rose or fell, the periods delivered, and the longest gap between two of them.
    virtual std::uint64_t pttEdges() const = 0;
    virtual std::uint64_t periods() const = 0;
    virtual SampleTime stallBound() const = 0;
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
    // Opens the radio's transmit switch, released (audio::openPtt). Never asked for VOX.
    std::function<std::unique_ptr<audio::PttSwitch>(const audio::PttConfig&, std::string&)>
        open_ptt{};
    // A station's session seed: another one at every start (engine::StationSettings::seed).
    std::function<std::uint64_t()> seed;
    // The time of day a monitor gives what it heard.
    std::function<std::chrono::system_clock::time_point()> utc = std::chrono::system_clock::now;
    // The longest the test of the keying asks for the radio to be up, its answers and the release
    // included (radio_test.hpp). The line cuts it there by itself.
    SampleTime longest_radio_test = samplesFromMs(900);
};

// Whether a card opened the devices it was told to, by their names as it says them; else `error`.
// None may stand in for another: the station would play to it.
bool openedAsNamed(const audio::SoundCardConfig& named, const std::string& capture,
                   const std::string& playback, std::string& error);

// This computer's sound devices and serial ports, a name a line; none, and `error`, when its sound
// cannot be asked.
std::optional<std::string> devicesText(std::string& error);

// This computer: its sound cards, the station's own threads, a seed off its clock.
Machine thisMachine();

}  // namespace ultra::app
