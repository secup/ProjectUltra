// A short caller with content identifies at stream offset zero (session.md, Identification).

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/callsign_item.hpp"
#include "session/call_control.hpp"
#include "wire/data_frame.hpp"

namespace ultra::session {

using namespace harness;

namespace {

// W1AW calls VE2ABC. Stop with the answerer about to key frame 4.
OnAir requestAtAnswerer(Station& a, Station& b, std::size_t bytes) {
    b.control.takeCalls(Answering::Automatic);
    CHECK(a.control.call(callsignOf("VE2ABC"), bytes));
    const OnAir request = sendShortRequest(a, b).request;
    const auto* brief = std::get_if<wire::ShortConnect>(&request.frame.body);
    CHECK(brief && brief->payload_bytes == wire::announcedPayloadBytes(bytes + 18));
    b.control.heard(heardOf(request));
    return request;
}

}  // namespace

ULTRA_TEST(aShortPayloadUsesTheItemOnEveryRungAndStillIdentifiesAtClose) {
    for (const Rung& rung : kRungs) {
        auto a = shortStation("W1AW", 1, rung.code);
        auto b = shortStation("VE2ABC", 2);
        const auto request = requestAtAnswerer(a, b, 108);
        const OnAir ack = b.transmit(request.end, a.hash).value_or(OnAir{});
        a.control.heard(heardOf(ack));
        const auto caller = a.control.takeSetup();
        const auto answerer = b.control.takeSetup();
        CHECK(caller && caller->callsign_item && caller->first_rung == rung.code);
        CHECK(answerer && answerer->callsign_item && answerer->first_rung == rung.code);
        CHECK(caller && answerer && caller->payload_bytes == 126 && answerer->payload_bytes == 126);
        CHECK(caller && !a.control.identifyCaller(caller->generation, callsignOf("VE2ABC")));
        CHECK(!a.control.nextJob());
        a.control.dataUnanswered(0);
        CHECK(!a.control.nextJob());
        a.control.hangUp();
        const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
        CHECK(std::holds_alternative<wire::Disconnect>(bye.frame.body));
        CHECK(bye.idents_behind.size() == 1);
    }
}

// The engine can receive DATA after taking the answer but before its key-down reports.
ULTRA_TEST(aCallsignItemProvesOnlyTheLiveCallerAndOnlyOnce) {
    auto a = shortStation("W1AW", 1);
    auto b = shortStation("VE2ABC", 2);
    const auto request = requestAtAnswerer(a, b, 108);
    CHECK(!b.control.setupGeneration());
    CHECK(b.control.takeJob());
    const auto setup = b.control.takeSetup();
    CHECK(setup && setup->callsign_item && b.control.state() == CallState::Answered);
    if (!setup) return;
    const auto generation = setup->generation;
    const auto caller = callsignOf("W1AW");
    CHECK(!b.control.identifyCaller(generation + 1, caller));
    CHECK(!b.control.identifyCaller(generation, callsignOf("K1JT")));
    CHECK(!b.control.peerIdentified() && b.control.identifications() == 0);
    CHECK(b.control.identifyCaller(generation, caller));
    b.control.sent(Sent{request.end + kReplySlack, request.end + kReplySlack + kDeafAfter});
    CHECK(b.control.state() == CallState::Connected);
    CHECK(b.control.identifyCaller(generation, caller));
    CHECK(!b.control.identifyCaller(generation, callsignOf("N15TJZU")));
    CHECK(b.control.peerIdentified() && b.control.identifications() == 1);
    b.control.hangUp();
    CHECK(!b.control.identifyCaller(generation, caller));
}

ULTRA_TEST(aPublicIdentCanConstrainTheCallsignItemButCannotReleaseData) {
    auto a = shortStation("W1AW", 1);
    auto b = shortStation("VE2ABC", 2);
    const auto request = requestAtAnswerer(a, b, 108);
    const OnAir ack = b.transmit(request.end, a.hash).value_or(OnAir{});
    const auto setup = b.control.takeSetup();
    CHECK(setup && setup->callsign_item);
    if (!setup) return;
    const auto caller = callsignOf("W1AW");
    const auto twin = callsignOf("N15TJZU");
    CHECK(wire::hashCallsign(twin) == a.hash && twin != caller);
    const wire::ControlFrame ident{setup->seq, a.hash, b.hash,
                                   wire::Ident{caller, callsignOf("VE2ABC")}};
    b.control.heard(Heard{ident, setup->band, ack.end + kDeafAfter,
                          CallControl::longFrameSamples(setup->band)});
    CHECK(!b.control.identifyCaller(setup->generation, twin));
    CHECK(!b.control.peerIdentified() && b.control.identifications() == 0);
    CHECK(b.control.identifyCaller(setup->generation, caller));
    CHECK(b.control.peerIdentified() && b.control.identifications() == 1);
}

ULTRA_TEST(theExactSizeDeterminesShortEligibilityEvenWhenTheCountSaturates) {
    constexpr std::size_t kMaxShort = wire::kStreamLimit - link::kCallsignItemBytes;
    constexpr std::array<std::size_t, 4> kSizes{65516, 65517, 65536, kMaxShort};
    for (const auto bytes : kSizes) {
        auto a = shortStation("W1AW", 1);
        auto b = shortStation("VE2ABC", 2);
        const auto request = requestAtAnswerer(a, b, bytes);
        const OnAir ack = b.transmit(request.end, a.hash).value_or(OnAir{});
        a.control.heard(heardOf(ack));
        const auto caller = a.control.takeSetup();
        const auto answerer = b.control.takeSetup();
        CHECK(caller && caller->callsign_item && answerer && answerer->callsign_item);
        const auto announced = wire::announcedPayloadBytes(bytes + link::kCallsignItemBytes);
        CHECK(caller && caller->payload_bytes == announced);
        CHECK(answerer && answerer->payload_bytes == announced);
    }
    constexpr std::size_t kMaxLong = wire::kStreamLimit;
    for (const auto bytes : {kMaxShort + 1, kMaxLong}) {
        auto a = shortStation("W1AW", 1);
        const auto peer = callsignOf("VE2ABC");
        CHECK(a.control.call(peer, bytes));
        const auto first = a.transmit(0, wire::hashCallsign(peer)).value_or(OnAir{});
        const auto* full = std::get_if<wire::Connect>(&first.frame.body);
        CHECK(first.decoded && full && full->payload_bytes == 65535);
        auto b = shortStation("VE2ABC", 2);
        b.control.takeCalls(Answering::Automatic);
        b.control.heard(heardOf(first));
        const auto ack = b.transmit(first.end, a.hash).value_or(OnAir{});
        a.control.heard(heardOf(ack));
        const auto caller = a.control.takeSetup();
        const auto answerer = b.control.takeSetup();
        CHECK(caller && !caller->callsign_item && caller->payload_bytes == 65535);
        CHECK(answerer && !answerer->callsign_item && answerer->payload_bytes == 65535);
    }
}

ULTRA_TEST(anOversizeStreamIsRefusedBeforeAnyOffer) {
    constexpr std::size_t kLimit = wire::kStreamLimit;
    for (const auto bytes : {kLimit + 1, std::numeric_limits<std::size_t>::max()}) {
        auto a = shortStation("W1AW", 1);
        CHECK(!a.control.call(callsignOf("VE2ABC"), bytes));
        CHECK(a.control.state() == CallState::Idle && !a.control.nextJob());
        CHECK(eventsOf(a.control) == std::vector{CallEventKind::CallFailed});
    }
}

}  // namespace ultra::session
