// The keys of the calls a listener hears: candidates beside each other, and what proves one.

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "check.hpp"
#include "monitor/key_ring.hpp"
#include "monitor/key_search.hpp"
#include "monitor/listened_air.hpp"
#include "monitor/names.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

namespace {

constexpr std::uint16_t kSeq = 7;

wire::Callsign caller() {
    return test_air::callsignOf(0);
}

wire::Callsign callee() {
    return test_air::callsignOf(1);
}

std::uint32_t keyBetween(const wire::Callsign& from, const wire::Callsign& to) {
    return wire::callPairKey(wire::hashCallsign(from), wire::hashCallsign(to),
                             wire::callsignKey(callee()));
}

wire::ControlFrame request(std::uint16_t bytes, std::uint16_t seq = kSeq) {
    return {.seq = seq,
            .from = wire::hashCallsign(caller()),
            .to = wire::hashCallsign(callee()),
            .body = wire::CallBurst{
                .frames = 1, .rung = RungCode{6}, .deaf_after_ms = 100, .payload_bytes = bytes}};
}

wire::ControlFrame ident(const wire::Callsign& station, const wire::Callsign& peer) {
    return {.seq = kSeq,
            .from = wire::hashCallsign(station),
            .to = wire::hashCallsign(peer),
            .body = wire::Ident{.station = station, .peer = peer}};
}

}  // namespace

// A wrong candidate waits beside the right one a retry shows, and goes when DATA proves the other.
ULTRA_TEST(theFirstDataUnderACandidateChoosesIt) {
    const std::uint32_t right = keyBetween(caller(), callee());
    KeyRing ring;
    CHECK(ring.learn(request(90), right ^ 5U));
    CHECK(ring.learn(request(60), right));
    CHECK(!ring.learn(request(60), right));
    CHECK(ring.all().size() == 2);
    const std::optional<PathKey> opened = ring.ofData(wire::dataKey(right, kSeq));
    CHECK(opened && !opened->proven);
    if (!opened) return;
    ring.prove(*opened);
    CHECK(ring.all().size() == 1);
    CHECK(ring.all().front().proven && ring.all().front().pair == right);
    CHECK(ring.all().front().opening.value_or(Opening{}).payload_bytes == 60);
    // No candidate stands beside a proven key; another call's does.
    CHECK(!ring.learn(request(60), right ^ 9U));
    CHECK(ring.learn(request(60, kSeq + 1), right));
    CHECK(ring.all().size() == 2);
}

// An Ident from either end gives both directions, and leaves open which end called.
ULTRA_TEST(anIdentGivesEveryKeyOfItsCall) {
    for (const bool by_caller : {true, false}) {
        KeyRing ring;
        const wire::ControlFrame heard =
            by_caller ? ident(caller(), callee()) : ident(callee(), caller());
        CHECK(ring.learn(heard, wire::publicKey()));
        const std::optional<PathKey> data =
            ring.ofData(wire::dataKey(keyBetween(caller(), callee()), kSeq));
        CHECK(data && data->from_caller && !data->proven);
        const std::vector<PathKey> answers =
            ring.ofPath(wire::hashCallsign(callee()), wire::hashCallsign(caller()));
        bool answerable = false;
        for (const PathKey& key : answers)
            answerable |= key.pair == keyBetween(callee(), caller());
        CHECK(answerable);
    }
}

// The answer to a full call carries the callee's callsign: both keys, proven, over what a Connect
// read wrongly had shown.
ULTRA_TEST(aConnectAckProvesBothDirections) {
    KeyRing ring;
    ring.learn(request(60), 1234);
    CHECK(ring.learn({.seq = kSeq,
                      .from = wire::hashCallsign(callee()),
                      .to = wire::hashCallsign(caller()),
                      .body = wire::ConnectAck{.answerer = callee(),
                                               .rung = kNoRung,
                                               .codewords = 0,
                                               .selection_snr_db = 0.0F,
                                               .channel = {},
                                               .deaf_after_ms = 0}},
                     keyBetween(callee(), caller())));
    CHECK(ring.all().size() == 2);
    for (const PathKey& key : ring.all())
        CHECK(key.proven && key.pair == keyBetween(key.from_caller ? caller() : callee(),
                                                   key.from_caller ? callee() : caller()));
}

// An Ident's keys do not say who called; the next call's request, sealed with one of them, does.
ULTRA_TEST(aRequestUnderAnIdentsKeyIsProven) {
    KeyRing ring;
    ring.learn(ident(caller(), callee()), wire::publicKey());
    const wire::ControlFrame next = request(60, kSeq + 1);
    const std::optional<PathKey> held = ring.ofControl(next, keyBetween(caller(), callee()));
    CHECK(held && held->proven && held->call.seq == kSeq + 1);
    ring.learn(next, keyBetween(caller(), callee()));
    const std::optional<PathKey> data =
        ring.ofData(wire::dataKey(keyBetween(caller(), callee()), kSeq + 1));
    CHECK(data && data->proven && data->opening.has_value());
}

// A key the search found is only one of several that fit: it proves no request.
ULTRA_TEST(aRequestUnderASearchedKeyIsNotProven) {
    KeyRing ring;
    const CallId call{wire::hashCallsign(caller()), wire::hashCallsign(callee()), kSeq};
    ring.addBoth(call, wire::callsignKey(callee()), false);
    const auto held = ring.ofControl(request(60, kSeq + 1), keyBetween(caller(), callee()));
    CHECK(held && !held->proven);
}

// The ring is bounded, and a call being read keeps its key however many others are heard.
ULTRA_TEST(aFullRingKeepsTheProvenKey) {
    const std::uint32_t right = keyBetween(caller(), callee());
    KeyRing ring;
    ring.learn(request(60), right);
    if (const std::optional<PathKey> key = ring.ofData(wire::dataKey(right, kSeq)))
        ring.prove(*key);
    for (std::uint16_t other = 0; other < 3 * KeyRing::kMaxKeys; ++other)
        ring.learn(request(60, static_cast<std::uint16_t>(kSeq + 1 + other)), 1000U + other);
    CHECK(ring.all().size() == KeyRing::kMaxKeys);
    CHECK(ring.ofData(wire::dataKey(right, kSeq)).has_value());
}

// A remembered callee opens a call from any frame sealed for it, whoever sent it and in whatever
// turn, and nothing else does.
ULTRA_TEST(aRememberedCalleeOpensAnyFrameOfItsCall) {
    const wire::ControlFrame grant{.seq = kSeq,
                                   .from = wire::hashCallsign(callee()),
                                   .to = wire::hashCallsign(caller()),
                                   .body = wire::TurnOver{.word = wire::TurnWord::Grant,
                                                          .turn = 4,
                                                          .attempt = 1,
                                                          .rung = RungCode{6},
                                                          .deaf_after_ms = 100}};
    KeyRing ring;
    ring.names().add(callee());
    CHECK(!ring.ofControl(grant, keyBetween(callee(), caller()) ^ 1U));
    CHECK(ring.learn(grant, keyBetween(callee(), caller())));
    const std::uint32_t pair = keyBetween(caller(), callee());
    for (const std::uint16_t turn : std::array<std::uint16_t, 3>{4, 5, 7}) {
        const std::optional<PathKey> data =
            ring.ofData(wire::dataKey(wire::turnPairKey(pair, turn), kSeq));
        CHECK(data && data->proven && data->from_caller && data->turn == turn);
    }
    CHECK(!ring.ofData(wire::dataKey(wire::turnPairKey(pair, 3), kSeq)));
    CHECK(!ring.ofData(wire::dataKey(wire::turnPairKey(pair, 8), kSeq)));
    CHECK(ring.ofEarlierData(wire::dataKey(pair, kSeq)).has_value());
}

// A TurnOver read wrongly shows a key and a turn that are none of the call's: the right candidate
// still opens its DATA. And what is looked through for a late key is bounded, whatever turn is
// said.
ULTRA_TEST(aWrongTurnMovesNoOtherCandidate) {
    const std::uint32_t right = keyBetween(caller(), callee());
    KeyRing ring;
    ring.learn(request(60), right);
    wire::ControlFrame wrong = request(0);
    wrong.body = wire::TurnOver{.word = wire::TurnWord::Grant,
                                .turn = 300,
                                .attempt = 1,
                                .rung = RungCode{6},
                                .deaf_after_ms = 100};
    ring.learn(wrong, right ^ 5U);
    CHECK(ring.ofData(wire::dataKey(right, kSeq)).has_value());
    const auto earlier = [&](unsigned turn) {
        const auto of = static_cast<std::uint16_t>(turn);
        return ring.ofEarlierData(wire::dataKey(wire::turnPairKey(right ^ 5U, of), kSeq));
    };
    CHECK(earlier(300) && earlier(300 - 256) && !earlier(300 - 257));
}

// The search from one direction's key finds the callee's, and the seq table a call's seq once two
// blocks fit it.
ULTRA_TEST(whatTheOpeningWouldHaveShownIsFound) {
    const std::uint32_t key = wire::callsignKey(callee());
    const std::uint32_t answer = keyBetween(callee(), caller());
    const std::vector<std::uint32_t> found = wire::calleeKeysOf(
        wire::hashCallsign(callee()), wire::hashCallsign(caller()), answer, key - 1000ULL, 2000);
    CHECK(std::ranges::find(found, key) != found.end());

    Names names;
    names.add(callee());
    SeqSearch seqs;
    seqs.listen(wire::hashCallsign(caller()), wire::hashCallsign(callee()),
                names.of(wire::hashCallsign(callee())));
    const std::uint32_t data = wire::dataKey(keyBetween(caller(), callee()), kSeq);
    CHECK(!seqs.fit(data));
    const std::optional<FoundCall> call = seqs.fit(data);
    CHECK(call && call->call.seq == kSeq && call->callee_key == key);
}

}  // namespace ultra::monitor
