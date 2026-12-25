#pragma once

// The radio's transmit switch driven from the station's PTT (docs/design/audio.md, PTT), on its
// own thread: a command may block, and the audio callback never may. A transmitter that stays up
// after a fault is the one failure this module must not have, so PttGuard decides from outside the
// station: whatever the station still asks for, a stalled card or a key-down past its longest
// releases the radio, for good.

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

#include "audio/ptt.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio {

enum class PttFault : std::uint8_t {
    None,
    CommandFailed,  // the switch refused a command or lost its connection; the radio was released
    CardStalled,    // keyed with no card period for the bound: the station cannot release it
    HeldTooLong,    // keyed past the longest key-down
    ReleaseFailed,  // a release did not get through: THE RADIO MAY STILL BE TRANSMITTING. Retried
                    // until it does; another fault takes its place once it has
    CommandHangs,   // a command is out past its bound, unanswered: THE RADIO MAY BE TRANSMITTING.
                    // Another fault takes its place once the command returns
};

// Half as long again as a command may take, so that a busy computer raises no false alarm.
inline constexpr SampleTime kCommandBound = kLongestCommand * 3 / 2;

struct PttLimits {
    SampleTime longest = 0;  // the station's longest key-down, its margin included
    SampleTime stall = 0;    // the longest gap between two card periods (cardStallBound)
};

// What the line should be, from what the station asks and the card's life. Pure: `now` is a
// monotonic clock in samples.
class PttGuard {
   public:
    explicit PttGuard(PttLimits limits);
    // `asked`: the station's PTT; `periods`: the card's delivered count. False from the first
    // fault on.
    bool keyed(bool asked, std::uint64_t periods, SampleTime now);
    PttFault fault() const { return fault_; }

   private:
    PttLimits limits_;
    PttFault fault_ = PttFault::None;
    std::uint64_t periods_ = 0;
    SampleTime progress_ = 0;       // when `periods` last changed
    std::optional<SampleTime> up_;  // keyed since
};

// Sends the switch what it is not already at, and settles every failure: a failed key-up is
// released again, and a failed release is tried again at every step until one gets through.
class PttDriver {
   public:
    PttDriver(PttSwitch& radio, PttLimits limits) : radio_(radio), guard_(limits) {}
    // `edges`: how often the station's PTT has risen or fallen, odd while it is up. Two or more
    // since the last step hold a release, and the radio gets it before it is keyed again.
    void step(std::uint64_t edges, std::uint64_t periods, SampleTime now);
    // Releases the radio if it may be keyed; true once it is released.
    bool release();
    bool keyed() const { return at_ == At::Keyed; }
    bool released() const { return at_ == At::Released; }
    // The commands the radio has answered; one step may send two.
    std::uint64_t answered() const { return answered_; }
    PttFault fault() const;

   private:
    enum class At : std::uint8_t { Released, Keyed, Unknown };
    PttSwitch& radio_;
    PttGuard guard_;
    std::uint64_t edges_ = 0;
    At at_ = At::Unknown;  // released once at the start, whatever the path was left at
    bool refused_ = false;
    std::uint64_t answered_ = 0;
};

// Times every command of a switch, so that one that hangs is seen from another thread. An answer
// past the bound counts as a refusal: the switch broke its promise, and what the timing allows for
// a command no longer holds.
class TimedSwitch : public PttSwitch {
   public:
    explicit TimedSwitch(PttSwitch& radio, SampleTime bound) : radio_(radio), bound_(bound) {}
    bool set(bool keyed) override;
    // Any thread: a command is out past the bound. Once told so, that command has failed, however
    // soon after it answers.
    bool overdue();
    // overdue's two halves: when the command out now was sent (0: none is), and whether that one is
    // still out at `now` past the bound.
    SampleTime sentAt() const { return std::abs(since_.load(std::memory_order_acquire)); }
    bool hangs(SampleTime sent, SampleTime now);
    // Any thread: a command failed and settled() has not been called since.
    bool unsettled() const { return unsettled_.load(std::memory_order_acquire); }
    // The commands' own thread: the radio's state is known again, and told.
    void settled() { unsettled_.store(false, std::memory_order_release); }

   private:
    PttSwitch& radio_;
    SampleTime bound_;
    std::atomic<SampleTime> since_{0};  // sentAt's; negative once told as overdue
    std::atomic<bool> unsettled_{false};
};

class PttLine {
   public:
    // What the line follows, read on its thread: SoundCard::pttEdges and
    // SoundCard::periodsDelivered.
    struct Source {
        std::function<std::uint64_t()> edges;
        std::function<std::uint64_t()> periods;
    };
    // `radio` as openPtt returned it, `bound` the longest one of its commands is waited for before
    // it counts as failed. The source must outlive the line.
    PttLine(std::unique_ptr<PttSwitch> radio, Source source, PttLimits limits,
            SampleTime bound = kCommandBound);
    ~PttLine();  // close()
    PttLine(const PttLine&) = delete;
    PttLine& operator=(const PttLine&) = delete;

    // Stops following and releases the radio, retrying for up to two seconds. False: no release got
    // through, and the operator must be told to switch the radio off. One thread, once is enough.
    // It waits for a command that hangs.
    bool close();

    // Any thread. From the first fault the radio is never keyed again: open a new line. From a
    // failed command until a release has got through it is CommandHangs or ReleaseFailed, with no
    // moment between.
    PttFault fault();
    // Any thread: the radio is keyed, as far as its switch answered.
    bool keyed() const { return keyed_.load(std::memory_order_relaxed); }
    // Any thread: the longest a command has taken from the poll before it to its answer. What
    // KeyingTiming::command_latency must cover; the operator's settings show it. The switch's
    // rest() is not in it: no key-up comes while one blocks.
    SampleTime slowestCommand() const { return slowest_.load(std::memory_order_relaxed); }

   private:
    void run();
    void publish();
    std::unique_ptr<PttSwitch> radio_;
    TimedSwitch timed_;
    Source source_;
    PttDriver driver_;
    std::atomic<bool> stop_{false};
    std::atomic<PttFault> fault_{PttFault::None};
    std::atomic<bool> keyed_{false};
    std::atomic<SampleTime> slowest_{0};
    std::thread thread_;
};

}  // namespace ultra::audio
