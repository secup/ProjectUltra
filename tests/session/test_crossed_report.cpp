// Crossed calls told apart: by when the own Connect is reported, by the band each went out on and
// by the callsign (call_harness.hpp).

#include <cstdint>
#include <optional>
#include <utility>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::session {

using namespace harness;

// The lower takes the higher's call while its own Connect is on the air: the answer follows that
// Connect inside the wait of the higher, whichever comes first, the report or the decode.
ULTRA_TEST(theLowerAnswersInTimeThoughItsConnectIsReportedLate) {
    for (const bool reported_late : {false, true})
        for (const SampleTime slack : {kReplySlack, kMaxAnswerLateness}) {
            CallSettings calling = settingsFor("W1AW", 3);
            calling.attempts = 1;
            calling.reply_slack = slack;
            CallSettings answering = settingsFor("VE2ABC", 4);
            answering.reply_slack = slack;
            Station higher{CallControl(calling), wire::hashCallsign(calling.me)};
            Station lower{CallControl(answering), wire::hashCallsign(answering.me)};
            CHECK(higher.control.call(callsignOf("VE2ABC")));
            const OnAir from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
            CHECK(lower.control.call(callsignOf("W1AW")));
            const std::optional<tx::TxJob> ours = lower.control.takeJob();
            CHECK(ours.has_value());
            if (!ours) return;
            const OnAir on_air =
                airOf(*ours, from_higher.end + 7200,
                      wire::callPairKey(lower.hash, higher.hash, lower.control.keys().callee));
            const Sent report{on_air.end, on_air.end + kDeafAfter};
            if (!reported_late) lower.control.sent(report);
            lower.control.heard(heardOf(from_higher));
            if (reported_late) lower.control.sent(report);
            CHECK(lower.control.state() == CallState::Answered);
            higher.control.heard(heardOf(on_air));
            const OnAir ack = lower.transmit(on_air.end, higher.hash).value_or(OnAir{});
            CHECK(ack.decoded && ack.start <= on_air.end + kReplyGuard + slack);
            higher.control.advance(ack.start);
            higher.control.heard(heardOf(ack));
            CHECK(higher.control.state() == CallState::Connected);
            CHECK(lower.control.state() == CallState::Connected);
        }
}

namespace {

Station dialler(const char* callsign, std::uint64_t seed, Band band) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.band = band;
    settings.attempts = 1;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

}  // namespace

// The peer called on its band before this station's own call on another: heard before ours goes out
// it is answered, by either hash; with ours on the air no answer could be in time, and ours goes
// on.
ULTRA_TEST(aCallCrossedOnAnotherBandIsAnsweredOnlyBeforeOursGoesOut) {
    for (const auto& [me, peer] : {std::pair{"VE2ABC", "W1AW"}, std::pair{"W1AW", "VE2ABC"}})
        for (const Band own : kBands)
            for (const bool taken : {false, true}) {
                const Band other = own == Band::Wide ? Band::Narrow : Band::Wide;
                Station caller = dialler(peer, 3, other);
                Station answerer = dialler(me, 4, own);
                CHECK(caller.control.call(callsignOf(me)));
                const OnAir request = caller.transmit(0, answerer.hash).value_or(OnAir{});
                CHECK(answerer.control.call(callsignOf(peer)));
                if (taken) CHECK(answerer.control.takeJob().has_value());
                answerer.control.heard(heardOf(request));
                CHECK(answerer.control.band() == (taken ? own : other));
                CHECK(answerer.control.state() ==
                      (taken ? CallState::Calling : CallState::Answered));
                CHECK(answerer.control.nextJob().has_value() == !taken);
                if (taken) continue;
                const OnAir ack = answerer.transmit(request.end, caller.hash).value_or(OnAir{});
                caller.control.heard(heardOf(ack));
                CHECK(caller.control.state() == CallState::Connected);
                CHECK(answerer.control.state() == CallState::Connected);
            }
}

// N15TJZU shares W1AW's address, not its callsign: its call does not cross a call to W1AW, which
// goes on and is answered.
ULTRA_TEST(anAddressTwinOfTheStationCalledDoesNotCrossTheCall) {
    for (const bool taken : {false, true}) {
        Station me = dialler("VE2ABC", 4, Band::Wide);
        Station twin = dialler("N15TJZU", 5, Band::Wide);
        Station called = dialler("W1AW", 6, Band::Wide);
        called.control.takeCalls(Answering::Automatic);
        CHECK(twin.hash == called.hash);
        CHECK(twin.control.call(callsignOf("VE2ABC")));
        const OnAir stray = twin.transmit(0, me.hash).value_or(OnAir{});
        CHECK(me.control.call(callsignOf("W1AW")));
        if (!taken) me.control.heard(heardOf(stray));
        const OnAir request = me.transmit(stray.end, called.hash).value_or(OnAir{});
        if (taken) me.control.heard(heardOf(stray));
        CHECK(me.control.state() == CallState::Calling && !me.control.takeSetup());
        CHECK(!me.control.nextJob());
        called.control.heard(heardOf(request));
        const OnAir ack = called.transmit(request.end, me.hash).value_or(OnAir{});
        me.control.heard(heardOf(ack));
        CHECK(me.control.state() == CallState::Connected);
    }
}

// Nor does the twin's call end one that is up, or repeat it: only the peer's own does.
ULTRA_TEST(anAddressTwinOfThePeerNeitherRenewsNorRepeatsItsCall) {
    for (const bool same_seq : {true, false})
        for (const bool twin : {true, false}) {
            Station a = dialler("W1AW", 1, Band::Wide);
            Station b = dialler("VE2ABC", 2, Band::Wide);
            b.control.takeCalls(Answering::Automatic);
            CHECK(a.control.call(callsignOf("VE2ABC")));
            const OnAir request = a.transmit(0, b.hash).value_or(OnAir{});
            b.control.heard(heardOf(request));
            const OnAir ack = b.transmit(request.end, a.hash).value_or(OnAir{});
            CHECK(b.control.state() == CallState::Connected && b.control.takeSetup());
            Station other = dialler(twin ? "N15TJZU" : "W1AW", 3, Band::Wide);
            CHECK(other.control.call(callsignOf("VE2ABC")));
            OnAir later = other.transmit(ack.end + 1'000'000, b.hash).value_or(OnAir{});
            later.frame.seq = request.frame.seq;
            if (!same_seq) ++later.frame.seq;
            const SampleTime last = b.control.lastPeerStart();
            b.control.heard(heardOf(later));
            CHECK(b.control.nextJob().has_value() == !twin);
            CHECK((b.control.lastPeerStart() == last) == twin);
            CHECK(b.control.callSeq() == (twin ? request.frame.seq : later.frame.seq));
            CHECK((b.control.state() == CallState::Connected) == (twin || same_seq));
            CHECK(b.control.peerCallsign() == callsignOf("W1AW"));
        }
}

}  // namespace ultra::session
