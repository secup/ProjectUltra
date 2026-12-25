#pragma once

// Listening before transmitting (docs/design/engine.md, Listening first): whether the frequency is
// free for a key-down no other station waits for, and how long it has waited. Control's.

#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"
#include "rx/channel_sense.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

class FrequencyWatch {
   public:
    // Nothing heard for this long before a call's first key-down: longer than a voice's pauses.
    static constexpr SampleTime kFirstClear = samplesFromMs(3'000);
    // Stations that waited for one signal's end draw one of kSlots, each longer than the sensor
    // needs to hear another's chirp.
    static constexpr SampleTime kSlot = samplesFromMs(800);
    static constexpr std::uint64_t kSlots = 8;
    // The sensor needs under 2 s of audio for a first verdict: with none by then, nothing comes in.
    static constexpr SampleTime kNoAudio = samplesFromMs(10'000);

    explicit FrequencyWatch(std::uint64_t seed) : rng_(seed) {}

    // `receiving`: a frame is under way, which the receiver hears below what the sensor does.
    void note(const rx::ChannelReading& reading, bool receiving) {
        reading_ = reading;
        receiving_ = receiving;
    }
    const rx::ChannelReading& reading() const { return reading_; }

    // A call is placed: its waits count from none, whatever waited in this same step before it.
    void callBegins();
    // Asked in each control step with such a key-down due: true, it may key now.
    bool free(session::AirUse use, SampleTime now);
    // The step is over: a key-down not asked for in it waits no more.
    void endStep();

    // Why the call it is asked for should fail now, if so: `longest` waited in all, no bound if
    // unset, or nothing received to judge the frequency by.
    session::CallFailure hopeless(std::optional<SampleTime> longest) const;

    // Since when one waits; and all this call's have waited.
    std::optional<SampleTime> waitingSince() const { return since_; }
    SampleTime waited() const { return waited_ + (since_ ? asked_ - *since_ : 0); }

   private:
    rx::ChannelReading reading_;
    bool receiving_ = false;
    std::uint64_t rng_;
    std::optional<SampleTime> since_;
    SampleTime asked_ = 0;   // the latest step it was asked in
    SampleTime waited_ = 0;  // the call's earlier waits
    bool asked_now_ = false;
    bool found_busy_ = false;
    std::optional<SampleTime> no_verdict_since_;
    std::optional<SampleTime> slots_;  // drawn at the first clear moment behind a signal
};

}  // namespace ultra::engine
