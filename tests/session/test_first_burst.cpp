// A first burst between CallControls (session.md, A first burst): the cap an answer names, the
// bursts a callee takes under it, and the frame 3 and
// the full Connect that follow an unanswered one.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <variant>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "session/call_types.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr RungCode kCap{4};
constexpr RungCode kFastCap{8};
constexpr std::uint16_t kBytes = 40;

Station burstStation(const char* callsign, std::uint64_t seed) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    settings.first_burst_cap = [](Band, double, SampleTime) { return std::optional(kCap); };
    settings.first_burst_rung = [](Band, const FirstBurstOffer& offer) {
        return std::optional(offer.cap);
    };
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// Both signatures heard: B's answer names the cap.
OnAir offer(Station& a, Station& b) {
    b.control.takeCalls(Answering::Automatic);
    CHECK(a.control.call(callsignOf("W1AW"), kBytes));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignatureAt(
        b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, wire::kDecliningCode), 20));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    a.control.advance(answer.start);
    const auto heard =
        signatureOf(answer, wire::SignatureKind::Answer, b.hash, wire::ControlCode::Bits336);
    CHECK(heard && heard->signature.first_burst_cap == kCap);
    CHECK(hearSignatureAt(a.control, heard, 20));
    return answer;
}

HeardFirstBurst burstAt(const Station& a, SampleTime start, RungCode rung = kCap) {
    return {.frame = {77, a.hash, wire::hashCallsign(callsignOf("W1AW")),
                      wire::CallBurst{1, rung, 100, kBytes}},
            .start = start,
            .burst_end = start + 100'000};
}

}  // namespace

ULTRA_TEST(aFirstBurstConnectsTheCalleeAtItsHeader) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    const OnAir answer = offer(a, b);
    const auto at_a = a.control.takeSetup();
    CHECK(at_a && at_a->by_burst && at_a->callsign_item && at_a->first_rung == kCap);
    CHECK(a.control.state() == CallState::Calling);
    b.control.heardFirstBurst(burstAt(a, answer.end + 10'000));
    const auto at_b = b.control.takeSetup();
    CHECK(at_b && at_b->by_burst && at_b->callsign_item && at_b->payload_bytes == kBytes);
    CHECK(at_b && at_b->seq == 77 && at_b->peer == a.hash && at_b->first_rung == kCap);
    CHECK(b.control.state() == CallState::Connected && !b.control.offeredBurst());
    a.control.dataAnswered();
    CHECK(a.control.state() == CallState::Connected);
}

// A header above the cap named, or one read after calls were switched off, makes no call.
ULTRA_TEST(aFirstBurstOutsideTheOfferMakesNoCall) {
    for (const bool refusing : {false, true}) {
        Station a = burstStation("VE2ABC", 1);
        Station b = burstStation("W1AW", 2);
        const OnAir answer = offer(a, b);
        CHECK(b.control.offeredBurst() == kCap);
        if (refusing) b.control.takeCalls(Answering::Off);
        CHECK(b.control.offeredBurst().has_value() != refusing);
        b.control.heardFirstBurst(burstAt(a, answer.end + 10'000, refusing ? kCap : RungCode{5}));
        CHECK(b.control.state() != CallState::Connected && !b.control.takeSetup());
    }
}

namespace {

// How long B, deaf for `deaf_after`, holds its offer when a lost burst at `rung` costs `retry`.
SampleTime offerHeld(const std::function<SampleTime(Band, RungCode, SampleTime)>& retry,
                     SampleTime deaf_after = samplesFromMs(170)) {
    CallSettings settings = settingsFor("W1AW", 2);
    settings.deaf_after = deaf_after;
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    settings.first_burst_cap = [](Band, double, SampleTime) { return std::optional(kFastCap); };
    settings.first_burst_retry = retry;
    Station a = burstStation("VE2ABC", 1);
    Station b{CallControl(settings), wire::hashCallsign(settings.me)};
    b.control.takeCalls(Answering::Automatic);
    CHECK(a.control.call(callsignOf("W1AW"), kBytes));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignatureAt(
        b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, wire::kDecliningCode), 20));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    CHECK(b.control.offeredBurst() == kFastCap);
    SampleTime at = answer.end;
    while (b.control.offeredBurst() && at < answer.end + samplesFromMs(120'000))
        b.control.advance(at += 480);
    return at - answer.end;
}

}  // namespace

// The caller picks its rung under the cap, and a slower one can take the longer ACK: B's offer
// outlasts the costliest retry it allows, not the cap's own.
ULTRA_TEST(anOfferOutlastsTheSlowestBurstItAllows) {
    const auto all = [](SampleTime cost) {
        return offerHeld([cost](Band, RungCode, SampleTime) { return cost; });
    };
    const SampleTime slow = all(480'000);
    CHECK(slow > all(240'000));
    CHECK(offerHeld([](Band, RungCode rung, SampleTime) {
              return rung == kOfdmRungCodes.front() ? SampleTime{480'000} : SampleTime{240'000};
          }) == slow);
}

// The caller waits by the class B's signature gave: two deaf-afters of one class hold the offer
// alike, though B prices a retry with its own finer value.
ULTRA_TEST(anOfferCountsTheDeafAfterItsSignatureGave) {
    const auto held = [](std::uint16_t deaf_ms) {
        const SampleTime deaf_after = samplesFromMs(deaf_ms);
        return offerHeld([deaf_after](Band, RungCode, SampleTime) { return 240'000 + deaf_after; },
                         deaf_after);
    };
    CHECK(wire::deafAfterClass(18) == wire::deafAfterClass(34));
    CHECK(held(180) == held(340));
    CHECK(held(170) < held(180));
}

namespace {

// A's first burst unanswered, `read` by B: frame 3 on the air, at the call's seq, no earlier than
// `free_at`, the turn still open.
OnAir askedAt(Station& a, Station& b, bool read, SampleTime& free_at) {
    const OnAir answer = offer(a, b);
    const DataSetup setup = a.control.takeSetup().value_or(DataSetup{});
    if (read) {
        HeardFirstBurst burst = burstAt(a, answer.end + 10'000);
        burst.frame.seq = setup.seq;
        std::get<wire::CallBurst>(burst.frame.body).payload_bytes = setup.payload_bytes;
        b.control.heardFirstBurst(burst);
        CHECK(b.control.takeSetup().has_value());
    }
    free_at = answer.end + 300'000;
    CHECK(a.control.asksAfterBurst(free_at) && a.control.askingAfterBurst());
    const OnAir ask = nextFrame(a, answer.end, b.hash).value_or(OnAir{});
    CHECK(ask.decoded && ask.start >= free_at && ask.frame.seq == setup.seq);
    CHECK(std::holds_alternative<wire::ShortConnect>(ask.frame.body));
    CHECK(!a.control.asksAfterBurst(free_at));
    return ask;
}

}  // namespace

// The callee in the call is asked for its ACK once: not by a copy, and not at another seq.
ULTRA_TEST(aCalleeInTheCallIsAskedForItsAckOnce) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    SampleTime free_at = 0;
    const OnAir ask = askedAt(a, b, true, free_at);
    OnAir other = ask;
    ++other.frame.seq;
    b.control.heard(heardOf(other));
    CHECK(!b.control.takeAckRequest());
    b.control.heard(heardOf(ask));
    CHECK(b.control.takeAckRequest() && !b.control.takeAckRequest());
    CHECK(b.control.state() == CallState::Connected && !b.transmit(ask.end, a.hash));
    OnAir copy = ask;
    copy.start += 480'000;
    copy.end += 480'000;
    b.control.heard(heardOf(copy));
    CHECK(!b.control.takeAckRequest());
    a.control.dataAnswered();
    CHECK(a.control.state() == CallState::Connected && !a.control.askingAfterBurst());
}

// A callee that missed the burst answers frame 3 with frame 4: the same call, its stream anew.
ULTRA_TEST(aCalleeThatMissedTheBurstAnswersFrame3) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    SampleTime free_at = 0;
    std::uint16_t seq = 0;
    const std::uint32_t before = [&] {
        const OnAir ask = askedAt(a, b, false, free_at);
        b.control.heard(heardOf(ask));
        CHECK(!b.control.takeAckRequest());
        seq = ask.frame.seq;
        const auto ack = b.transmit(ask.end, a.hash);
        CHECK(ack && ack->decoded &&
              std::holds_alternative<wire::ShortConnectAck>(ack->frame.body));
        const std::uint32_t generation = a.control.setupGeneration().value_or(0);
        if (ack) {
            a.control.advance(ack->start);
            a.control.heard(heardOf(*ack));
        }
        return generation;
    }();
    const auto setup = a.control.takeSetup();
    CHECK(setup && setup->seq == seq && !setup->by_burst && !setup->restarts);
    CHECK(setup && setup->generation != before && a.control.resumes(before));
    CHECK(a.control.state() == CallState::Connected);
}

// Neither answers: once the ACK window behind frame 3 has closed too, the full Connect at the same
// seq, whose stream starts over and still begins with the callsign.
ULTRA_TEST(anUnansweredFrame3GivesWayToAConnectAtItsSeq) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    SampleTime free_at = 0;
    const OnAir ask = askedAt(a, b, false, free_at);
    // Frame 4's wait runs out with the ACK's window still open: nothing keys.
    CHECK(!nextFrame(a, ask.end, b.hash));
    a.control.dataUnanswered(ask.end);
    const auto next = nextFrame(a, ask.end + samplesFromMs(60'000), b.hash);
    CHECK(next && next->decoded && next->frame.seq == ask.frame.seq);
    const auto* connect = next ? std::get_if<wire::Connect>(&next->frame.body) : nullptr;
    CHECK(connect != nullptr && connect->callsign_item);
    if (!next || !connect) return;
    b.control.heard(heardOf(*next));
    const auto ack = b.transmit(next->end, a.hash);
    CHECK(ack && ack->decoded && std::holds_alternative<wire::ConnectAck>(ack->frame.body));
    if (!ack) return;
    a.control.advance(ack->start);
    a.control.heard(heardOf(*ack));
    const auto again = a.control.takeSetup();
    CHECK(again && again->restarts && !again->by_burst && again->callsign_item);
}

// A callee that read more DATA since keys no old word again.
ULTRA_TEST(aCalleeItsCallerWentOnWithIsNotAsked) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    SampleTime free_at = 0;
    const OnAir ask = askedAt(a, b, true, free_at);
    b.control.callerWentOn();
    const SampleTime heard = b.control.lastPeerStart();
    b.control.heard(heardOf(ask));
    CHECK(!b.control.takeAckRequest() && b.control.lastPeerStart() == heard);
}

// Frame 3 answers once, of this call and stream and no older than what was heard since: the rule a
// closing call goes by too.
ULTRA_TEST(onlyTheCallsOwnFrame3AsksAndOnce) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    SampleTime free_at = 0;
    const Heard ask = heardOf(askedAt(a, b, true, free_at));
    const auto awaited = b.control.awaitedAsk();
    CHECK(awaited && awaited->isIn(ask));
    if (!awaited) return;
    Heard other = ask;
    ++std::get<wire::ShortConnect>(other.frame.body).payload_bytes;
    CHECK(!awaited->isIn(other));
    other = ask;
    ++other.frame.seq;
    CHECK(!awaited->isIn(other));
    other = ask;
    other.frame.from = b.hash;
    CHECK(!awaited->isIn(other));
    other = ask;
    other.start = b.control.lastPeerStart();
    CHECK(!awaited->isIn(other));
    b.control.heard(other);
    CHECK(!b.control.takeAckRequest() && b.control.awaitedAsk());
    b.control.heard(ask);
    CHECK(b.control.takeAckRequest() && !b.control.awaitedAsk());
}

// Calls switched off while frame 3 was on the air: no call from it, but one already up still
// answers its caller.
ULTRA_TEST(frame3MakesNoCallOnceCallsAreOff) {
    for (const bool read : {false, true}) {
        Station a = burstStation("VE2ABC", 1);
        Station b = burstStation("W1AW", 2);
        SampleTime free_at = 0;
        const OnAir ask = askedAt(a, b, read, free_at);
        b.control.takeCalls(Answering::Off);
        b.control.heard(heardOf(ask));
        CHECK(b.control.takeAckRequest() == read);
        CHECK(!b.control.nextJob() && !b.control.takeSetup());
    }
}

// The peer's own full Connect crosses frame 3: this station's comes back at a new seq, and what the
// first burst carried is not promised again.
ULTRA_TEST(aCrossedCallAfterAFirstBurstPromisesNoBytes) {
    Station a = burstStation("VE2DDD", 1);
    Station b = burstStation("W1AW", 2);
    CHECK(a.hash.value > b.hash.value);
    SampleTime free_at = 0;
    const OnAir ask = askedAt(a, b, false, free_at);
    Station redialled = stationOf("W1AW", 4);
    CHECK(redialled.control.call(callsignOf("VE2DDD"), 0x5678));
    const OnAir crossing = redialled.transmit(ask.end + kReplySlack / 2, a.hash).value_or(OnAir{});
    CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
    a.control.advance(crossing.start);
    a.control.heard(heardOf(crossing));
    CHECK(a.control.state() == CallState::Calling && !a.control.askingAfterBurst());
    const auto next = nextFrame(a, crossing.end, b.hash);
    CHECK(next && next->decoded && next->frame.seq != ask.frame.seq);
    const auto* connect = next ? std::get_if<wire::Connect>(&next->frame.body) : nullptr;
    CHECK(connect && connect->payload_bytes == 0 && !connect->callsign_item);
}

// The same crossing before the engine took the burst's setup: nothing went out, so the whole
// stream is announced again.
ULTRA_TEST(aCrossedCallBeforeTheBurstsSetupIsTakenKeepsItsStream) {
    Station a = burstStation("VE2DDD", 1);
    Station b = burstStation("W1AW", 2);
    const OnAir answer = offer(a, b);
    Station redialled = stationOf("W1AW", 4);
    CHECK(redialled.control.call(callsignOf("VE2DDD"), 0x5678));
    const OnAir crossing = redialled.transmit(answer.end, a.hash).value_or(OnAir{});
    CHECK(crossing.decoded);
    a.control.heard(heardOf(crossing));
    CHECK(!a.control.takeSetup());
    const auto next = nextFrame(a, crossing.end, b.hash);
    const auto* connect =
        next && next->decoded ? std::get_if<wire::Connect>(&next->frame.body) : nullptr;
    CHECK(connect && connect->payload_bytes == kBytes && !connect->callsign_item);
}

}  // namespace ultra::session
