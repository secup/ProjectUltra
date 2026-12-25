#pragma once

// The station's radio on CAT (docs/design/rig.md): one connection that keys it, reads its frequency
// and mode, and sets them. audio::PttLine drives the connection on its thread; Radio is what a
// frontend sees of it from any other.

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "audio/ptt.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

// Between two of the reads the radio is asked by itself.
inline constexpr std::chrono::milliseconds kReadEvery{500};

// Between two readings of whether the radio transmits that are to count as two: a line's pulse, or
// a relay that falls late, is over by then.
inline constexpr std::chrono::milliseconds kSettles{300};

inline constexpr const char* kStuckOnAir = "The radio is transmitting. Unkey it by hand.";
inline constexpr const char* kReleaseUnconfirmed =
    "The radio may be transmitting: it did not take its release. Unkey it by hand.";

struct RadioState {
    bool connected = false;  // open: with an error beside it the radio did not answer the last time
    std::optional<std::int64_t> frequency_hz{};  // as last read
    std::string mode{};                          // Hamlib's name for it: USB, PKTUSB; empty: unread
    std::optional<double> age_s{};               // since the frequency was read
    bool live = false;                           // read just now: else show it grey, with its age
    bool busy = false;                           // something the operator asked is under way
    std::string error{};                         // plain words, empty while all is well
    // Not empty: the radio transmits though it was released, or may, since a release was not taken.
    // To be shown over everything else.
    std::string alarm{};
    // It said so twice in a row, kSettles apart, since it was last keyed, released or connected.
    // False for a radio that cannot be asked.
    bool receives = false;
    std::string warning{};  // what this radio's settings ask of its own menu, as long as it is open
};

struct OpenedRadio;
class HamlibLink;
class RadioDesk;

class Radio {
   public:
    // Opens the radio, released, and reads it once. None, and `error`, when it cannot. It may take
    // seconds: before the station runs, or off the window's thread. `use` is called on PttLine's
    // thread and on the frontend's, and must outlive both. `beside`: the path that keys a radio of
    // RadioKeying::Elsewhere; none there for VOX, whose line then keys nothing and only asks.
    static std::optional<OpenedRadio> open(const RadioConfig& config, std::function<RadioUse()> use,
                                           std::unique_ptr<audio::PttSwitch> beside,
                                           std::string& error);
    // The same to ask it alone, for one who only listens: whatever keys it, no command and no line
    // here ever does, nor releases it. `keying` only gives the reads their thread, by rest().
    static std::optional<OpenedRadio> openToRead(const RadioConfig& config, std::string& error);
    ~Radio();
    Radio(const Radio&) = delete;
    Radio& operator=(const Radio&) = delete;

    // Any thread, all of these.
    RadioState state() const;
    // Asks for the frequency and mode now, connecting again first if need be. False, and nothing
    // asked, unless the station is idle and no earlier wish is still to be done; what a
    // call keeps from being done is dropped, and named in the state's error until the next wish.
    bool refresh();
    // The same for setting them: a frequency, a mode by Hamlib's name, or both. Read back after.
    // False too while a release is not confirmed.
    bool tune(std::optional<std::int64_t> frequency_hz, const std::string& mode);
    // Before StationCore::call: true once no command is under way, the operator's last wish is done
    // or refused, and an answer that it transmits is followed by a second; then none starts for a
    // second. A frontend asks again until it is true, looks at `alarm`, then calls.
    bool readyToCall();
    // Asks the radio, keyed as it may be, whether it transmits. For the test of its keying alone: a
    // release asked for meanwhile waits for the answer. With one that never comes the release can
    // still be carried out `within` this time from now, and where that is not sure nothing is
    // asked. None then, and unless tellsWhenKeyed().
    std::optional<bool> transmitsNow(std::chrono::milliseconds within);
    // Whether that answer is the radio's own. Not for one that cannot be asked, nor for one keyed
    // by a line of its CAT port: Hamlib may answer with the line's state.
    bool tellsWhenKeyed() const { return tells_keyed_; }

   private:
    friend class RadioSwitch;
    static std::optional<OpenedRadio> openAs(const RadioConfig& config, bool keys,
                                             std::function<RadioUse()> use,
                                             std::unique_ptr<audio::PttSwitch> beside,
                                             std::string& error);
    Radio(std::unique_ptr<RadioDesk> desk, std::unique_ptr<HamlibLink> link, bool tells_keyed);
    std::unique_ptr<RadioDesk> desk_;
    const bool tells_keyed_;
    std::mutex link_mutex_;                           // one command at a time
    std::unique_ptr<HamlibLink> link_;                // none once the line has closed
    std::chrono::steady_clock::duration key_took_{};  // the last key command
};

struct OpenedRadio {
    std::shared_ptr<Radio> radio;              // for the frontend
    std::unique_ptr<audio::PttSwitch> keying;  // for audio::PttLine
};

}  // namespace ultra::rig
