// A first burst between CallControls (session.md, A first burst): the cap an answer names, the
// bursts a callee takes under it, and the full Connect that follows two unanswered.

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
    settings.first_burst_cap = [](double, SampleTime) { return std::optional(kCap); };
    settings.first_burst_rung = [](const FirstBurstOffer& offer) {
        return std::optional(offer.cap);
    };
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// Both signatures heard: B's answer names the cap.
OnAir offer(Station& a, Station& b) {
    b.control.takeCalls(true);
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
        if (refusing) b.control.takeCalls(false);
        CHECK(b.control.offeredBurst().has_value() != refusing);
        b.control.heardFirstBurst(burstAt(a, answer.end + 10'000, refusing ? kCap : RungCode{5}));
        CHECK(b.control.state() != CallState::Connected && !b.control.takeSetup());
    }
}

namespace {

// How long B, deaf for `deaf_after`, holds its offer when a lost burst at `rung` costs `retry`.
SampleTime offerHeld(const std::function<SampleTime(RungCode, SampleTime)>& retry,
                     SampleTime deaf_after = samplesFromMs(170)) {
    CallSettings settings = settingsFor("W1AW", 2);
    settings.deaf_after = deaf_after;
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    settings.first_burst_cap = [](double, SampleTime) { return std::optional(kFastCap); };
    settings.first_burst_retry = retry;
    Station a = burstStation("VE2ABC", 1);
    Station b{CallControl(settings), wire::hashCallsign(settings.me)};
    b.control.takeCalls(true);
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
        return offerHeld([cost](RungCode, SampleTime) { return cost; });
    };
    const SampleTime slow = all(480'000);
    CHECK(slow > all(240'000));
    CHECK(offerHeld([](RungCode rung, SampleTime) {
              return rung == kOfdmRungCodes.front() ? SampleTime{480'000} : SampleTime{240'000};
          }) == slow);
}

// The caller waits by the class B's signature gave: two deaf-afters of one class hold the offer
// alike, though B prices a retry with its own finer value.
ULTRA_TEST(anOfferCountsTheDeafAfterItsSignatureGave) {
    const auto held = [](std::uint16_t deaf_ms) {
        const SampleTime deaf_after = samplesFromMs(deaf_ms);
        return offerHeld([deaf_after](RungCode, SampleTime) { return 240'000 + deaf_after; },
                         deaf_after);
    };
    CHECK(wire::deafAfterClass(18) == wire::deafAfterClass(34));
    CHECK(held(180) == held(340));
    CHECK(held(170) < held(180));
}

// Two unanswered: the full Connect at the same seq, whose stream still begins with the callsign.
ULTRA_TEST(twoUnansweredFirstBurstsGiveWayToAConnectAtTheirSeq) {
    Station a = burstStation("VE2ABC", 1);
    Station b = burstStation("W1AW", 2);
    const OnAir answer = offer(a, b);
    const auto setup = a.control.takeSetup();
    CHECK(setup.has_value());
    if (!setup) return;
    a.control.dataUnanswered(answer.end + 1'000'000);
    CHECK(a.control.setupGeneration() == setup->generation);
    const SampleTime free_at = answer.end + 2'000'000;
    a.control.dataUnanswered(free_at);
    CHECK(a.control.setupGeneration() != setup->generation);
    const auto next = nextFrame(a, answer.end, b.hash);
    CHECK(next && next->decoded && next->start >= free_at && next->frame.seq == setup->seq);
    const auto* connect = next ? std::get_if<wire::Connect>(&next->frame.body) : nullptr;
    CHECK(connect != nullptr && connect->callsign_item);
    if (!next || !connect) return;
    // The callee answers it, and the caller's stream starts over.
    b.control.heard(heardOf(*next));
    const auto ack = b.transmit(next->end, a.hash);
    CHECK(ack && ack->decoded && std::holds_alternative<wire::ConnectAck>(ack->frame.body));
    if (!ack) return;
    a.control.advance(ack->start);
    a.control.heard(heardOf(*ack));
    const auto again = a.control.takeSetup();
    CHECK(!setup->restarts);
    CHECK(again && again->restarts && !again->by_burst && again->callsign_item);
}

}  // namespace ultra::session
