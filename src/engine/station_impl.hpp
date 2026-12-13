#pragma once

// StationCore's insides, shared by its two threadings (docs/design/engine.md). One control step
// serves both: Inline feeds it in the card's period, Threads from the receiver's queue. They
// differ only in how work reaches it, and in latency.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include "audio/playout.hpp"
#include "audio/spsc_queue.hpp"
#include "engine/station_core.hpp"
#include "rx/robust_receiver.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

inline constexpr std::size_t kQueuedKeyDowns = 4;
inline constexpr SampleTime kReceiverStep = 1024;
inline constexpr SampleTime kVoxLeadInMargin = 480;  // 10 ms beyond the attack
// A bound on the receiver's analytic filter delay, until rx publishes its decision lag as a
// constant.
inline constexpr SampleTime kAnalyticDelayBound = 2048;

// A receiver result for control: a frame's event, or the receiver's progress after a push (air
// time) and the stream it has consumed. `at` is when control may see it: Inline, the decode bound
// after the period.
struct RxItem {
    std::optional<rx::RxEvent> event;
    SampleTime decided_through = 0;
    SampleTime at = 0;
    // The progress item's alone: queued after its push's events, it proves they all reached
    // control.
    SampleTime consumed = 0;
};

// What session accepts now, for the receiver thread to apply at its next push.
struct AcceptanceRequest {
    session::Acceptance kind = session::Acceptance::None;
    wire::StationHash peer = wire::kNoStation;
    SampleTime from = 0;         // the stream sample from which it holds
    std::uint16_t call_seq = 0;  // FromPeer: the call's seq, with the peer its identity
};

// Whether two acceptances are the same session's: the kind and peer, and while FromPeer the
// call's seq too (a renewed call keeps both of the others).
bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b);

// An operator command, carried out in the order given.
struct Command {
    enum class Kind : std::uint8_t { Call, HangUp, TakeCalls, RefuseCalls };
    Kind kind = Kind::HangUp;
    wire::Callsign to{};  // Call's
};

struct StationCore::Impl {
    explicit Impl(const StationSettings& s);

    // The control step, either threading.
    void startSession(SampleTime period);
    void controlStep(std::span<RxItem> items, SampleTime from, SampleTime take_until);
    void deliver(const rx::RxEvent& event, SampleTime at);
    void followAcceptance(SampleTime from);
    void submitJobs(SampleTime take_until);
    bool keysNow(SampleTime not_before, SampleTime end) const;
    void emit(const StationEvent& event);
    bool command(const Command& given);  // frontend: queues it and wakes control
    SampleTime airOf(SampleTime stream) const { return stream - settings.keying.input_latency; }

    // Inline: the whole period.
    bool periodInline(std::span<const float> heard, std::span<float> played);
    void receiveInline(SampleTime at, std::span<const float> heard);

    // Threads (station_threads.cpp).
    bool periodThreads(std::span<const float> heard, std::span<float> played);
    void receiverLoop();
    void controlLoop();
    void controlThreaded();
    void wakeControl();
    bool caughtUp() const;

    StationSettings settings;
    wire::StationHash me;
    audio::Playout playout;
    std::vector<rx::RobustShape> shapes;
    rx::RobustReceiver receiver;
    std::unique_ptr<session::CallControl> calls;  // built once the period size is known
    AcceptanceRequest applied{};                  // the acceptance last handed to the receiver
    SampleTime period_size = 0;                   // the first period's; every period has it

    audio::SpscQueue<Command> commands{64};           // frontend -> control
    audio::SpscQueue<StationEvent> events_out{4096};  // control -> frontend
    std::atomic<SampleTime> card_now{0};              // samples the card has delivered
    std::vector<RxItem> items;                        // control's batch

    // Inline.
    std::vector<float> masked;
    std::vector<rx::RxEvent> fresh;
    std::deque<RxItem> held;  // waiting for their `at`

    // Threads.
    audio::SpscQueue<float> heard_ring{480000};              // callback -> receiver: 10 s
    audio::SpscQueue<RxItem> rx_out{1024};                   // receiver -> control
    audio::SpscQueue<AcceptanceRequest> acceptance_out{64};  // control -> receiver
    std::atomic<SampleTime> first_period{0};                 // set by the first callback
    std::atomic<SampleTime> heard_written{0};                // samples into heard_ring
    // After a sample heard_ring had no room for, nothing more goes in: the receiver never sees a
    // gap inside its stream. A fault the frontend shows (droppedSamples).
    bool overflowed = false;                // the callback's
    std::atomic<std::uint64_t> dropped{0};  // samples heard_ring had no room for
    SampleTime rx_consumed = 0;  // the receiver thread's: the stream position of its next sample
    std::atomic<std::uint64_t> rx_wake{0};        // the receiver's work counter
    std::atomic<std::uint64_t> wake{0};           // control's work counter
    std::atomic<SampleTime> control_through{0};   // stream control has taken all results of
    std::atomic<SampleTime> control_card{0};      // the card position of control's last step
    std::atomic<std::uint64_t> commands_sent{0};  // commands queued by the frontend
    std::atomic<std::uint64_t> commands_done{0};  // commands control has carried out
    std::atomic<bool> jobs_left{false};           // session held a job after control's last step
    // std::thread and a flag, not jthread: Apple's libc++ has no jthread.
    std::atomic<bool> stopping{false};
    std::thread receiver_thread;
    std::thread control_thread;
};

std::vector<rx::RobustShape> controlShapes();
rx::Acceptance acceptanceFor(session::Acceptance kind, wire::StationHash me,
                             wire::StationHash peer);
// Sets the request's acceptance on the receiver from its `from`. A FromPeer request opens a session
// (control sends one only on a change: a call begun, a call answered, another peer), so the
// receiver's drift model starts again there: the peer's sound card is another, and no burst whose
// chirp starts before `from` (the previous acceptance's) teaches it (rx::newSession).
void applyAcceptance(rx::RobustReceiver& receiver, const AcceptanceRequest& request,
                     wire::StationHash me);

}  // namespace ultra::engine
