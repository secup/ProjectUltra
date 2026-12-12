#pragma once

// StationCore: one station's modem, the only interface a frontend, a tool or the simulator sees
// (docs/design/engine.md). It builds the modules and runs them on the audio's sample clock.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "rx/rx_event.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

enum class Threading : std::uint8_t {
    // period() runs the receiver and the control step itself, on the period's audio: a run is a
    // pure function of the audio in and the settings, so the simulator is exact and runs faster
    // than real time.
    Inline,
    // period() only moves samples; start() runs the receiver and control threads (SPEC, Threads
    // and clock). For a real sound card.
    Threads,
};

struct StationSettings {
    wire::Callsign callsign;
    double peak = 0.5;  // the transmit analytic envelope's largest value, in full scale
    audio::KeyingTiming keying;
    Threading threading = Threading::Inline;
};

enum class StationEventKind : std::uint8_t {
    Calling,       // a CONNECT went out to `peer`
    Connected,     // the call is up
    CallFailed,    // the calls went unanswered, or `peer` refused
    Disconnected,  // the call ended
    FrameHeard,    // any frame the receiver demodulated, decoded or not (monitoring, tests)
};

struct StationEvent {
    StationEventKind kind;
    SampleTime at;  // on this station's clock
    wire::Callsign peer;
    rx::FrameEvidence evidence;  // the frame behind the event, where there is one
};

class StationCore {
   public:
    explicit StationCore(const StationSettings& settings);
    ~StationCore();
    StationCore(const StationCore&) = delete;
    StationCore& operator=(const StationCore&) = delete;

    // The sound card's callback, every period: `heard` was recorded, `played` is to fill. Returns
    // the PTT line. Real-time safe in both threadings' audio work; Inline adds the receiver and
    // control steps for the period.
    bool period(std::span<const float> heard, std::span<float> played);

    // Threads only: starts and stops the receiver and control threads.
    void start();
    void stop();

    // Frontend commands, from one frontend thread; queued to the control thread. False when the
    // command queue is full.
    bool call(const wire::Callsign& to);
    bool hangUp();

    // Frontend, one thread: moves the events since the last poll into `events`; returns how many.
    std::size_t poll(std::span<StationEvent> events);

    // Samples the card has delivered: the station's clock.
    SampleTime now() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::engine
