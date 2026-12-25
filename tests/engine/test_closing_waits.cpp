// How long the end of one call holds up the next thing (docs/design/link.md, Hanging up;
// session.md, The air an ended call is owed), on both bands.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/band.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;

namespace {

struct Pair {
    Station a;
    Station b;
    Air air{0, 71, 72};

    Pair(Band band, int short_attempts)
        : a(on(band, "VE2ABC", 7, short_attempts)), b(on(band, "W1AW", 8, short_attempts)) {
        if (band == Band::Wide) return;
        const auto filter = sim::IfFilter::design({.low_hz = 1250.0, .high_hz = 1750.0});
        a.radio.emplace(sim::ReceiverConfig{.if_filter = filter}, sim::Random(1));
        b.radio.emplace(sim::ReceiverConfig{.if_filter = filter}, sim::Random(2));
    }

    static StationSettings on(Band band, const char* callsign, std::uint64_t seed, int attempts) {
        StationSettings settings = settingsFor(callsign, seed);
        settings.band = band;
        settings.data_rung = kNoRung;
        settings.short_attempts = attempts;
        return settings;
    }

    // The seconds until `done`, or -1 past `limit`.
    template <typename Done>
    double seconds(double limit, Done done) {
        const SampleTime from = air.at;
        while (air.at - from < samplesFromSeconds(limit)) {
            step(a, b, air, air.level);
            if (done()) return static_cast<double>(air.at - from) / kSampleRateHz;
        }
        return -1.0;
    }
    template <typename Done>
    bool until(double limit, Done done) {
        return seconds(limit, done) >= 0.0;
    }
    void pass(double time) {
        (void)seconds(time, [] { return false; });
    }

    // A calls B, which has nothing to send and has just said so.
    void idleCall() {
        CHECK(a.core.call(callsignOf("W1AW"), 1, true));
        CHECK(until(90.0, [&] { return emptiesOf(b) == 1; }));
    }
    static std::ptrdiff_t emptiesOf(const Station& s) {
        return std::ranges::count(s.controls_sent, session::ControlJob::TurnOver,
                                  &StationEvent::control);
    }
};

bool within(double seconds, double limit) {
    return seconds >= 0.0 && seconds <= limit;
}

// The time a Disconnect takes to be read is 4.5 s wide and 6.6 s at 500 Hz: the rest is waiting.
double limitOf(Band band, double wide, double narrow) {
    return band == Band::Wide ? wide : narrow;
}

}  // namespace

// The station that said Empty hangs up between two of the holder's polls, which come up to a minute
// apart.
ULTRA_TEST(aHangUpBetweenPollsEndsTheCallAtOnce) {
    for (const Band band : kBands)
        for (const double idle : {2.0, limitOf(band, 6.0, 25.0), 60.0}) {
            Pair p(band, 0);
            p.idleCall();
            p.pass(idle);
            CHECK(p.b.core.hangUp());
            CHECK(within(p.seconds(200.0, [&] { return p.a.saw(Kind::Disconnected); }),
                         limitOf(band, 17.0, 26.0)));
            CHECK(within(p.seconds(200.0, [&] { return p.b.core.settled() && p.a.core.settled(); }),
                         limitOf(band, 16.0, 22.0)));
        }
}

// The holder hangs up with its Grant on the air or just behind it: the peer's Empty gives the turn
// back long before the grant's span is over.
ULTRA_TEST(aHangUpBehindAGrantWaitsForThePeersWordOnly) {
    for (const Band band : kBands)
        for (const double into : {1.0, limitOf(band, 5.0, 7.0)}) {
            Pair p(band, 0);
            CHECK(p.a.core.call(callsignOf("W1AW"), 1, true));
            CHECK(p.until(90.0, [&] { return p.b.saw(Kind::Connected); }));
            CHECK(p.until(90.0, [&] { return p.a.airAt(p.air.at - 480) != 0.0F; }));
            p.pass(into);
            CHECK(p.a.core.hangUp());
            CHECK(within(p.seconds(200.0, [&] { return p.b.saw(Kind::Disconnected); }),
                         limitOf(band, 14.0, 21.0)));
            CHECK(simultaneous(p.a, p.b) == 0);
        }
}

// The same with items at the peer, which come in place of the Empty: they get a Close, and no
// receipt.
ULTRA_TEST(aHangUpBehindAGrantRefusesThePeersItems) {
    Pair p(Band::Wide, 0);
    CHECK(p.b.core.queueItem(callsignOf("VE2ABC"), {}, fileOf(60, 2)));
    CHECK(p.a.core.call(callsignOf("W1AW"), 1, true));
    CHECK(p.until(90.0, [&] { return Pair::emptiesOf(p.a) == 1; }));
    CHECK(p.a.core.hangUp());
    CHECK(within(p.seconds(200.0, [&] { return p.b.saw(Kind::Disconnected); }), 25.0));
    CHECK(p.until(60.0, [&] { return p.a.core.settled() && p.b.core.settled(); }));
    CHECK(p.a.count(Kind::FileReceived) == 0 && p.b.count(Kind::FileSent) == 0);
    CHECK(p.b.failed_why.size() == 1 && simultaneous(p.a, p.b) == 0);
}

// A lost Disconnect: the held one answers the next Grant, as ever.
ULTRA_TEST(aMissedEarlyDisconnectGoesAgainBehindTheNextGrant) {
    Pair p(Band::Wide, 0);
    p.idleCall();
    p.pass(60.0);
    p.a.deaf_to_peer = true;
    CHECK(p.b.core.hangUp());
    CHECK(p.until(
        30.0, [&] { return p.b.controls_sent.back().control == session::ControlJob::Disconnect; }));
    p.a.deaf_to_peer = false;
    CHECK(p.until(120.0, [&] { return p.a.saw(Kind::Disconnected); }));
    CHECK(p.until(60.0, [&] { return p.a.core.settled() && p.b.core.settled(); }));
    CHECK(simultaneous(p.a, p.b) == 0);
}

// Both ends count the idle time from the answer to the last burst. Counted from the burst's start,
// the receiver of a long one would hang up into the holder's poll.
ULTRA_TEST(anEarlyDisconnectAfterABurstKeepsOffThePoll) {
    for (const double level : {kQuiet, 0.85})
        for (const double wait : {4.0, 6.0, 8.0, 10.0, 12.0}) {
            Pair p(Band::Wide, 0);
            p.air.level = level;
            CHECK(p.a.core.queueItem(callsignOf("W1AW"), {}, fileOf(200, 1)));
            CHECK(p.a.core.call(callsignOf("W1AW"), 1, true));
            CHECK(p.until(400.0, [&] { return Pair::emptiesOf(p.b) == 1; }));
            p.pass(wait);
            CHECK(p.b.core.hangUp());
            CHECK(within(p.seconds(200.0, [&] { return p.a.saw(Kind::Disconnected); }), 30.0));
            CHECK(simultaneous(p.a, p.b) == 0);
        }
}

// The holder missed the Empty, so it grants again at the end of the span, apart from any poll:
// whenever the hang-up comes, the two never meet.
ULTRA_TEST(anEarlyDisconnectKeepsOffTheGrantsNextAttempt) {
    for (const double wait : {26.0, 30.0, 34.0, 38.0, 42.0, 46.0}) {
        Pair p(Band::Wide, 0);
        p.idleCall();
        CHECK(p.until(90.0, [&] { return Pair::emptiesOf(p.b) == 2; }));
        CHECK(p.until(90.0, [&] { return Pair::emptiesOf(p.a) == 3; }));
        p.a.deaf_to_peer = true;
        CHECK(p.until(30.0, [&] { return Pair::emptiesOf(p.b) == 3; }));
        p.a.deaf_to_peer = false;
        p.pass(wait);
        CHECK(p.b.core.hangUp());
        CHECK(within(p.seconds(200.0, [&] { return p.a.saw(Kind::Disconnected); }), 25.0));
        CHECK(simultaneous(p.a, p.b) == 0);
    }
}

// The callee calls back as soon as its own closing Ident is out: a short call, answered at its
// first signature.
ULTRA_TEST(aCallBackRightAfterAContactIsAnsweredAtOnce) {
    for (const Band band : kBands)
        for (const bool same_caller : {false, true}) {
            Pair p(band, 2);
            CHECK(p.a.core.sendFile(fileOf(20, 1)) && p.a.core.call(callsignOf("W1AW"), 1));
            CHECK(p.until(200.0, [&] {
                return p.b.saw(Kind::Disconnected) && p.a.core.settled() && p.b.core.settled();
            }));
            Station& caller = same_caller ? p.a : p.b;
            CHECK(caller.core.sendFile(fileOf(20, 2)));
            CHECK(caller.core.call(callsignOf(same_caller ? "W1AW" : "VE2ABC"), 2));
            const double up = p.seconds(200.0, [&] { return caller.count(Kind::Connected) == 2; });
            CHECK(within(up, limitOf(band, 10.0, 21.0)) && caller.connected.back().short_call);
            CHECK(simultaneous(p.a, p.b) == 0);
        }
}

// Stopped inside its first frame's chirp, which nobody can have read, the station owes the callee
// nothing. Behind a whole one the callee may still answer: the next call waits, and says until
// when.
ULTRA_TEST(aCallAfterAStopWaitsOnlyForWhoMayAnswer) {
    for (const Band band : kBands)
        for (const bool whole : {false, true}) {
            Pair p(band, 2);
            CHECK(p.a.core.sendFile(fileOf(20, 1)) && p.a.core.call(callsignOf("W1AW"), 1));
            if (whole)
                CHECK(p.until(30.0, [&] { return p.a.sent == 1; }));
            else
                p.pass(1.0);
            CHECK(!p.a.core.status().call_waits);
            CHECK(p.a.core.abort() && p.a.core.call(callsignOf("K1ABC"), 2));
            p.pass(1.0);
            const std::optional<CallWait> waits = p.a.core.status().call_waits;
            CHECK(waits.has_value() == whole);
            const SampleTime from = p.air.at;
            const double keyed = p.seconds(90.0, [&] { return p.a.airAt(p.air.at - 480) != 0.0F; });
            CHECK(whole ? keyed > 30.0 : within(keyed, 1.0));
            if (!waits) continue;
            CHECK(waits->why == CallWait::Why::PeerMayAnswer && waits->until);
            if (!waits->until) continue;
            const auto told = static_cast<double>(*waits->until - from) / kSampleRateHz;
            CHECK(keyed > told - 0.1 && keyed < told + 0.5);
            p.pass(0.1);
            CHECK(!p.a.core.status().call_waits);
        }
}

}  // namespace ultra::engine
