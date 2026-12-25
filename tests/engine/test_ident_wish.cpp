// An Ident asked for while the peer's reserved time still holds the transmitter (docs/design/
// session.md, An aborted call): whether it may key is judged when it could, not when it was asked.

#include <array>
#include <cstddef>
#include <span>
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

    // What IdentSettled said since the last look: whether the callsign is still owed.
    std::vector<bool> settled() {
        std::vector<bool> owed;
        std::array<StationEvent, 64> events{};
        for (std::size_t n = core.poll(events); n != 0; n = core.poll(events))
            for (const StationEvent& e : std::span(events).first(n))
                if (e.kind == StationEventKind::IdentSettled) owed.push_back(e.ident_owed);
        return owed;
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
    CHECK(s.settled().empty());   // and not yet sent
    s.run(s.at + samplesFromMs(30'000), false);
    CHECK(s.keyed == 1 && !s.calls.owesIdent());
    CHECK(s.settled() == std::vector{false});
}

ULTRA_TEST(anIdentHeldPastItsMinuteStaysOwed) {
    constexpr SampleTime kHeld = samplesFromMs(65'000);
    Owing s(kHeld);
    s.run(kHeld + samplesFromMs(5'000), false);
    CHECK(s.keyed == 0 && s.calls.owesIdent());
    CHECK(s.settled() == std::vector{true});
    CHECK(s.core.sendOwedIdent());
    s.run(s.at + samplesFromMs(30'000), false);
    CHECK(s.keyed == 1 && !s.calls.owesIdent());
    CHECK(s.settled() == std::vector{false});
    // Asked for with none owed: said at once.
    CHECK(s.core.sendOwedIdent());
    s.run(s.at + 2 * kStep, false);
    CHECK(s.keyed == 1 && s.settled() == std::vector{false});
}

// Stopped again while it waits, or in its middle, it stays owed.
ULTRA_TEST(anIdentStoppedAgainStaysOwed) {
    for (const bool keying : {false, true}) {
        constexpr SampleTime kHeld = samplesFromMs(5'000);
        Owing s(kHeld);
        s.run(kHeld - samplesFromMs(1'000), false);
        while (keying && !s.playing && s.at < samplesFromMs(60'000))
            s.run(s.at + kStep, false);
        CHECK(s.playing == keying && s.settled().empty());
        CHECK(s.core.abort());
        s.run(s.at + samplesFromMs(10'000), false);
        CHECK(s.settled() == std::vector{true} && s.calls.owesIdent());
    }
}

}  // namespace ultra::engine
