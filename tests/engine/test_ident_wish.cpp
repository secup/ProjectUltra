// An Ident asked for while the peer's reserved time still holds the transmitter (docs/design/
// session.md, An aborted call): whether it may key is judged when it could, not when it was asked.

#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/receiver_gate.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

namespace {

using station_pair::kPeriod;
constexpr auto kStep = static_cast<SampleTime>(kPeriod);

// A station idle after a stop, its callsign owed, whose peer has the air until `held`.
struct Owing {
    StationCore core{station_pair::settingsFor("VE2ABC", 7)};
    session::CallControl& calls;
    SampleTime at = 0;
    int keyed = 0;  // key-downs begun
    bool playing = false;

    explicit Owing(SampleTime held) : calls(ReceiverGate::startSession(core, kStep)) {
        calls.keyedWithoutCallsign(0);
        calls.abort();
        calls.holdJobsUntil(held);
        CHECK(calls.owesIdent());
        CHECK(core.sendOwedIdent());
    }

    // Quiet, or a frame being heard, until `until`.
    void run(SampleTime until, bool receiving) {
        for (; at < until; at += kStep) {
            const bool now = ReceiverGate::stepControl(core, at, kStep, receiving);
            keyed += now && !playing ? 1 : 0;
            playing = now;
        }
    }
};

}  // namespace

ULTRA_TEST(aFrameOverTheEndOfTheHoldKeepsTheIdentBack) {
    constexpr SampleTime kHeld = samplesFromMs(5'000);
    Owing s(kHeld);
    s.run(kHeld - samplesFromMs(2'000), false);
    s.run(kHeld + samplesFromMs(1'000), true);
    CHECK(s.keyed == 0 && s.calls.owesIdent());
    s.run(s.at + kStep, false);
    CHECK(!s.calls.owesIdent());  // handed over at the first quiet step
    s.run(s.at + samplesFromMs(30'000), false);
    CHECK(s.keyed == 1 && !s.calls.owesIdent());
}

ULTRA_TEST(anIdentHeldPastItsMinuteStaysOwed) {
    constexpr SampleTime kHeld = samplesFromMs(65'000);
    Owing s(kHeld);
    s.run(kHeld + samplesFromMs(5'000), false);
    CHECK(s.keyed == 0 && s.calls.owesIdent());
    CHECK(s.core.sendOwedIdent());
    s.run(s.at + samplesFromMs(30'000), false);
    CHECK(s.keyed == 1 && !s.calls.owesIdent());
}

}  // namespace ultra::engine
