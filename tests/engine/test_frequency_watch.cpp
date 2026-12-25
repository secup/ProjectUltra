// When a key-down no station waits for may go (docs/design/engine.md, Listening first).

#include <cstdint>
#include <set>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/frequency_watch.hpp"
#include "rx/channel_sense.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using rx::ChannelUse;
using session::AirUse;
constexpr SampleTime kStep = samplesFromMs(10);

// A watch whose sensor reads one thing at a time.
struct Watched {
    FrequencyWatch watch;
    SampleTime now = 0;
    SampleTime clear_for = 0;
    bool receiving = false;

    explicit Watched(std::uint64_t seed) : watch(seed) {}

    bool step(ChannelUse use, AirUse air) {
        now += kStep;
        clear_for = use == ChannelUse::Clear ? clear_for + kStep : 0;
        watch.note({.use = use, .clear_for = clear_for, .signal = {}}, receiving);
        const bool free = watch.free(air, now);
        watch.endStep();
        return free;
    }

    // How long the frequency was clear when the key-down might go.
    SampleTime clearUntilFree(AirUse air) {
        while (!step(ChannelUse::Clear, air)) {
        }
        return clear_for;
    }
};

}  // namespace

ULTRA_TEST(aFirstKeyDownWaitsLongerThanAVoicePauses) {
    Watched s(1);
    CHECK(s.clearUntilFree(AirUse::Opens) == FrequencyWatch::kFirstClear);
    Watched again(1);
    CHECK(!again.step(ChannelUse::Unknown, AirUse::Repeats));
    CHECK(again.clearUntilFree(AirUse::Repeats) == kStep);
}

// A frame the receiver hears and the sensor does not holds it back too.
ULTRA_TEST(aFrameUnderWayIsNoFreeFrequency) {
    Watched s(1);
    CHECK(s.clearUntilFree(AirUse::Opens) == FrequencyWatch::kFirstClear);
    s.receiving = true;
    CHECK(!s.step(ChannelUse::Clear, AirUse::Opens) && !s.step(ChannelUse::Clear, AirUse::Repeats));
    s.receiving = false;
    CHECK(s.step(ChannelUse::Clear, AirUse::Opens));
}

// Stations that waited for one signal's end part by their draw, in whole slots.
ULTRA_TEST(behindASignalStationsDrawSlots) {
    std::set<SampleTime> drawn;
    for (std::uint64_t seed = 0; seed < 64; ++seed) {
        Watched s(seed);
        CHECK(!s.step(ChannelUse::Busy, AirUse::Opens));
        const SampleTime slots = s.clearUntilFree(AirUse::Opens) - FrequencyWatch::kFirstClear;
        CHECK(slots >= 0 && slots % FrequencyWatch::kSlot == 0);
        drawn.insert(slots / FrequencyWatch::kSlot);
    }
    CHECK(drawn.size() == FrequencyWatch::kSlots && *drawn.rbegin() == 7);
}

// Another station went first: the wait starts again behind it.
ULTRA_TEST(aSignalInsideTheSlotsStartsTheWaitAgain) {
    Watched s(3);
    CHECK(!s.step(ChannelUse::Busy, AirUse::Opens));
    for (SampleTime t = 0; t < FrequencyWatch::kFirstClear - kStep; t += kStep)
        CHECK(!s.step(ChannelUse::Clear, AirUse::Opens));
    CHECK(!s.step(ChannelUse::Busy, AirUse::Opens));
    CHECK(s.clearUntilFree(AirUse::Opens) >= FrequencyWatch::kFirstClear);
}

// A call's waits add up, across the key-downs between them; a new call starts from none.
ULTRA_TEST(aCallsWaitsAddUp) {
    Watched s(4);
    for (int i = 0; i < 5; ++i)
        CHECK(!s.step(ChannelUse::Busy, AirUse::Opens));
    CHECK(s.watch.waitingSince() == kStep && s.watch.waited() == 4 * kStep);
    s.watch.endStep();
    CHECK(!s.watch.waitingSince() && s.watch.waited() == 4 * kStep);
    for (int i = 0; i < 3; ++i)
        CHECK(!s.step(ChannelUse::Busy, AirUse::Repeats));
    CHECK(s.watch.waited() == 6 * kStep);
    s.watch.callBegins();
    CHECK(!s.step(ChannelUse::Busy, AirUse::Opens) && s.watch.waited() == 0);
    CHECK(!s.step(ChannelUse::Busy, AirUse::Opens) && s.watch.waited() == kStep);
    s.watch.callBegins();  // in the step after, no step without a wait between them
    CHECK(!s.step(ChannelUse::Busy, AirUse::Opens) && s.watch.waited() == 0);
}

}  // namespace ultra::engine
