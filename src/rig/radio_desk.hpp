#pragma once

// Where the frontend's wishes and the radio's answers meet: which command may go next, decided on
// one lock and one clock. The commands themselves run outside it.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "rig/radio.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

struct RadioStep {
    enum class Kind : std::uint8_t {
        Connect,
        Release,
        ReadPtt,
        ReadFrequency,
        ReadMode,
        SetFrequency,
        SetMode
    };
    Kind kind = Kind::Connect;
    std::int64_t frequency_hz = 0;  // SetFrequency's
    std::string mode{};             // SetMode's
};

// How a command ended, as HamlibLink tells it.
struct RadioAnswer {
    bool done = false;
    bool answered = false;   // the radio did answer, if only to refuse
    bool connected = false;  // the connection is still open, answered or not
    std::string error{};
    std::optional<std::int64_t> frequency_hz{};
    std::optional<std::string> mode{};
    std::optional<bool> transmitting{};
    std::chrono::steady_clock::duration took{};
};

// Between the two looks at whether a radio just opened transmits: the line pulse of the opening is
// over by then.
inline constexpr std::chrono::milliseconds kSettles{300};

// How a key command ended.
struct KeyOutcome {
    bool keyed = false;  // what it asked for
    bool done = false;
    bool connected = false;
    bool opened = false;  // it had to open the connection
    std::string error{};
};

class RadioDesk {
   public:
    using Clock = std::chrono::steady_clock;
    // `keys`: the connection is what keys the radio.
    RadioDesk(std::function<RadioUse()> rule, bool keys, std::string warning)
        : use_(std::move(rule)), keys_radio_(keys) {
        known_.warning = std::move(warning);
    }

    // PttLine's thread: the command to send now, if any; answer() must follow it.
    std::optional<RadioStep> next(Clock::time_point now);
    void answer(const RadioStep& step, const RadioAnswer& got, Clock::time_point now);
    // The same thread: a command to key or release the radio goes out, by CAT or beside it.
    void keying();
    // A key command's outcome, and the line's end.
    void keyed(const KeyOutcome& got);
    void closed();

    // Any thread.
    bool ask(std::deque<RadioStep> steps);
    bool holdForCall(Clock::time_point now);
    RadioState state(Clock::time_point now) const;

   private:
    void openedAgain(bool released);
    void noteTransmitting(bool on_air);
    void releaseConfirmed();
    void releaseFailed(const std::string& error);
    std::optional<RadioStep> choose(RadioUse allowed, Clock::time_point now);
    void drop();
    bool busy() const;  // a wish is not done: no other is taken, so every step out is its own

    std::function<RadioUse()> use_;
    bool keys_radio_;
    mutable std::mutex mutex_;
    std::deque<RadioStep> wanted_;  // the operator's, in order
    bool under_way_ = false;        // a step is out
    bool operators_ = false;        // and it is the operator's
    // Each fault ends by a success of its own kind.
    std::string link_fault_;     // the radio does not answer: until it does
    std::string release_fault_;  // a release was not taken: until one is, or it is seen to receive
    std::string wish_fault_;     // the operator's last wish: said until the next one
    std::string key_fault_;      // the last key-up: until one works
    std::size_t read_next_ = 0;  // the reads by themselves take turns
    bool release_owed_ = false;  // a connection opened again: the opening may have keyed it
    int looks_owed_ = 0;         // and whether it transmits is asked, pause or not
    bool looking_ = false;       // the step out is one of these
    int on_air_ = 0;             // readings in a row of a released radio that transmits
    int receives_ = 0;  // and of one that does not, since it was last opened, keyed or released
    RadioState known_;
    std::optional<Clock::time_point> read_at_;  // the frequency's last reading
    Clock::time_point asked_at_{};              // when the step under way went out
    Clock::time_point paused_until_{};          // no reads by themselves where a caller may wait
    Clock::time_point look_at_{};               // nothing to decide before it
    Clock::time_point read_due_{};
    Clock::time_point connect_due_{};
    Clock::time_point check_due_{};  // what an opening left owed
    Clock::time_point held_until_{};
};

}  // namespace ultra::rig
