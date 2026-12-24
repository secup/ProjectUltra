// The band of a call (docs/design/session.md, The call's band): its caller's. A station calls on
// its own band and answers on the one the call came on, whole exchange and closing.

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <utility>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

using namespace harness;

namespace {

Station stationOn(Band band, const char* callsign, std::uint64_t seed, int short_attempts) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.band = band;
    settings.data_rung = kNoRung;
    settings.short_attempts = short_attempts;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// `caller` calls and `answerer` answers, long or short; the answer that connects them.
OnAir connect(Station& caller, Station& answerer, int short_attempts) {
    const OnAir request = short_attempts > 0 ? sendShortRequest(caller, answerer).request
                                             : caller.transmit(0, answerer.hash).value_or(OnAir{});
    answerer.control.heard(heardOf(request));
    OnAir answer = answerer.transmit(request.end, caller.hash).value_or(OnAir{});
    caller.control.heard(heardOf(answer));
    return answer;
}

}  // namespace

ULTRA_TEST(aStationAnswersOnTheBandItWasCalledOn) {
    using Bands = std::pair<Band, Band>;  // the caller's, the answerer's own
    for (const auto& [called, own] :
         {Bands{Band::Narrow, Band::Wide}, Bands{Band::Wide, Band::Narrow}})
        for (const int short_attempts : {0, 1}) {
            Station a = stationOn(called, "VE2ABC", 1, short_attempts);
            Station b = stationOn(own, "W1AW", 2, short_attempts);
            b.control.takeCalls(Answering::Automatic);
            CHECK(b.control.band() == own);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            const OnAir answer = connect(a, b, short_attempts);
            CHECK(answer.decoded && answer.band == called);
            CHECK(b.control.band() == called);
            CHECK(a.control.state() == CallState::Connected);
            const std::optional<DataSetup> setup = b.control.takeSetup();
            CHECK(setup && setup->band == called && carries(called, setup->first_rung));

            // Its closing goes there too, and its own next call on its own band.
            b.control.hangUp();
            const std::optional<OnAir> closing = b.transmit(answer.end, a.hash);
            CHECK(closing && closing->band == called);
            CHECK(b.control.call(callsignOf("VE2ABC"), 0));
            CHECK(b.control.band() == own);
            while (const auto job = b.control.takeJob())
                CHECK(job->band == own);
        }
}

// A Disconnect's reply comes on the band it went out on, though a call on another was queued behind
// it, before it was taken or while it was on the air.
ULTRA_TEST(aDisconnectWaitsForItsOwnBandsReplyBehindARedial) {
    for (const auto& [called, own] :
         {std::pair{Band::Narrow, Band::Wide}, std::pair{Band::Wide, Band::Narrow}})
        for (const bool taken_first : {false, true}) {
            Station a = stationOn(called, "VE2ABC", 1, 0);
            Station b = stationOn(own, "W1AW", 2, 0);
            b.control.takeCalls(Answering::Automatic);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            const OnAir answer = connect(a, b, 0);
            b.control.hangUp();
            const auto redial = [&] { CHECK(b.control.call(callsignOf("VE2ABC"), 0)); };
            if (!taken_first) redial();
            const std::optional<tx::TxJob> closing = b.control.takeJob();
            if (taken_first) redial();
            CHECK(closing && closing->band == called);
            const SampleTime end = answer.end + 1'000'000;
            b.control.sent(Sent{.frame_end = end, .hears_again = end + kDeafAfter});
            const SampleTime latest = link::replyWindow(end, kDeafAfter, kReplySlack).latest;
            CHECK(b.control.nextJobAt() ==
                  link::replyNotBefore(latest + CallControl::longFrameSamples(called),
                                       kMaxDeafAfter));
            const std::optional<tx::TxJob> connect_again = b.control.takeJob();
            CHECK(connect_again && connect_again->band == own);
        }
}

// After its Disconnect a station leaves the air to the peer's Ident. That peer's Connect takes the
// Ident's place and is answered in time; another station's waits for a retry, and opens nothing.
ULTRA_TEST(aCallHeardWhileThePeersIdentIsAwaitedIsAnsweredInTimeOrNotAtAll) {
    for (const auto& [callers, station] :
         {std::pair{Band::Wide, Band::Wide}, std::pair{Band::Narrow, Band::Wide},
          std::pair{Band::Wide, Band::Narrow}}) {
        const auto answers_to = [&, called = callers, own = station](const char* callsign,
                                                                     SampleTime past_hold) {
            Station a = stationOn(called, "VE2ABC", 1, 0);
            Station b = stationOn(own, "W1AW", 2, 0);
            Station c = stationOn(own, callsign, 3, 0);
            a.control.takeCalls(Answering::Automatic);
            b.control.takeCalls(Answering::Automatic);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            const OnAir answer = connect(a, b, 0);
            a.control.hangUp();
            const OnAir bye = a.transmit(answer.end, b.hash).value_or(OnAir{});
            const SampleTime latest = link::replyWindow(bye.end, kDeafAfter, kReplySlack).latest;
            const SampleTime hold =
                link::replyNotBefore(latest + CallControl::longFrameSamples(called), kMaxDeafAfter);
            CHECK(c.control.call(callsignOf("VE2ABC"), 0));
            const OnAir connect_heard = c.transmit(bye.end, a.hash).value_or(OnAir{});
            Heard heard = heardOf(connect_heard);
            // At the hold's edge its answer's first legal start is `past_hold` after the hold ends.
            const SampleTime due = link::replyNotBefore(heard.start + heard.samples, kDeafAfter);
            if (past_hold >= -1) heard.start += hold + past_hold - due;
            a.control.heard(heard);
            const SampleTime first = link::replyNotBefore(heard.start + heard.samples, kDeafAfter);
            const auto at = a.control.nextJobAt();
            CHECK(!at || *at == first);
            CHECK(at.has_value() == (a.control.state() == CallState::Answered));
            CHECK(at || (a.control.state() == CallState::Idle && !a.control.takeSetup()));
            return at.has_value();
        };
        constexpr SampleTime kAtOnce = -2;
        CHECK(answers_to("W1AW", kAtOnce));
        CHECK(!answers_to("K1ABC", kAtOnce));
        CHECK(!answers_to("N15TJZU", kAtOnce));  // W1AW's address, not its callsign
        CHECK(!answers_to("K1ABC", -1));
        CHECK(answers_to("K1ABC", 0));
    }
}

// What a station has committed to goes before any answer: a call it would delay opens nothing.
ULTRA_TEST(aCallHeardBehindACommittedTeardownIsNotTaken) {
    // A Disconnect queued, then on the air and not yet reported: the peer's new Connect waits.
    for (const bool taken : {false, true}) {
        Station a = stationOn(Band::Wide, "VE2ABC", 1, 0);
        Station b = stationOn(Band::Wide, "W1AW", 2, 0);
        Station again = stationOn(Band::Wide, "W1AW", 3, 0);
        a.control.takeCalls(Answering::Automatic);
        b.control.takeCalls(Answering::Automatic);
        CHECK(a.control.call(callsignOf("W1AW"), 0));
        const OnAir answer = connect(a, b, 0);
        a.control.hangUp();
        if (taken) CHECK(a.control.takeJob().has_value());
        CHECK(again.control.call(callsignOf("VE2ABC"), 0));
        const OnAir redial = again.transmit(answer.end, a.hash).value_or(OnAir{});
        a.control.heard(heardOf(redial));
        CHECK(a.control.state() == CallState::Idle && !a.control.takeSetup());
        const auto next = a.control.nextJob();
        CHECK(taken ? !next : next && next->kind == ControlJob::Disconnect);
    }
    // A callee that never heard frame 3 owes its Ident: a ConnectAck replaces it, a signature
    // cannot.
    for (const bool full : {false, true}) {
        Station b = stationOn(Band::Wide, "W1AW", 2, 1);
        b.control.takeCalls(Answering::Automatic);
        constexpr std::uint8_t kTwoSeconds = 12;  // the deaf-after class of 2,040 ms
        const wire::Signature call{wire::SignatureKind::Call, b.hash, kTwoSeconds, std::nullopt};
        const SampleTime length = tx::signatureSamples(Band::Wide, call.kind);
        b.control.heardSignature({call, Band::Wide, 0, length, wire::ControlCode::Bits224});
        const OnAir answered = b.transmit(length, wire::kNoStation).value_or(OnAir{});
        b.control.advance(answered.end + samplesFromMs(120'000));
        const SampleTime ident_at = b.control.nextJobAt().value_or(0);
        const auto owed = b.control.nextJob();
        CHECK(ident_at > 0 && owed && owed->kind == ControlJob::Ident);
        if (full) {
            Station a = stationOn(Band::Wide, "VE2ABC", 1, 0);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            b.control.heard(heardOf(a.transmit(ident_at, b.hash).value_or(OnAir{})));
        } else {
            b.control.heardSignature(
                {call, Band::Wide, ident_at - 1'000 - length, length, wire::ControlCode::Bits224});
        }
        const auto next = b.control.nextJob();
        CHECK(next && next->kind == (full ? ControlJob::ConnectAck : ControlJob::Ident));
        CHECK((b.control.state() == CallState::Idle) == !full);
        CHECK(b.control.takesSignatureCalls() == !full);
    }
}

}  // namespace ultra::session
