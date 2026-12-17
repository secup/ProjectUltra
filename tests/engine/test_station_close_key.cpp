// A Close counts only under its call's ACK key (docs/design/link.md, Close; Codex on 144d6ee4 and
// b691c307): the sender's ACK window checks the key's CRC before the word reaches the transfer, so
// a Close sealed for another call is noise. B hangs up after A's first burst; while A hears B's
// first Close, the test plays A a Close rendered here instead, at the same instant, under a key of
// its choosing. Under the call's key it ends A's transfer at once (the injection is heard); under
// another call's key A retries, and only B's own next Close ends it.

#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = samplesFromMs(1000);
constexpr std::uint64_t kSeedA = 43;
constexpr std::uint64_t kSeedB = 44;
// B's output latency: non-zero, so an origin that counted it twice would miss (Codex on ba5be347).
constexpr SampleTime kOutputLatencyB = 960;
constexpr std::uint64_t kGolden = 0x9E3779B97F4A7C15ULL;  // session's seq stream (call_control)

// The seq of A's first call: session draws it from its stream, seeded from the station's seed
// and its callsign's hash. A wrong derivation fails the positive arm, never passes silently.
std::uint16_t firstCallSeq(const wire::StationHash& me) {
    std::uint64_t rng = kSeedA ^ (std::uint64_t{me.value} * kGolden);
    std::uint16_t seq = 0;
    do {
        seq = static_cast<std::uint16_t>(splitmix64Next(rng));
    } while (seq == 0);
    return seq;
}

StationSettings settingsB() {
    StationSettings settings = settingsFor("W1AW", kSeedB);
    settings.keying.output_latency = kOutputLatencyB;
    return settings;
}

// One period, A hearing `inject` (by air time) where it would hear B, while it is deaf to B.
void stepHearing(Station& a, Station& b, Air& air, const std::vector<float>& inject) {
    a.capture(b, air.at, air.noise_a, kQuiet);
    for (std::size_t i = 0; i < a.heard.size(); ++i) {
        const SampleTime t = air.at + static_cast<SampleTime>(i) - a.keying.input_latency;
        if (t >= 0 && static_cast<std::size_t>(t) < inject.size())
            a.heard[i] += static_cast<float>(kPathGain) * inject[static_cast<std::size_t>(t)];
    }
    b.capture(a, air.at, air.noise_b, kQuiet);
    a.transmit(air.at, a.core.period(a.heard, a.played));
    b.transmit(air.at, b.core.period(b.heard, b.played));
    air.at += static_cast<SampleTime>(kPeriod);
    a.poll();
    b.poll();
}

// The call up to B's hang-up, right after A heard B's first answer; returns the hang-up's time.
SampleTime runToHangUp(Station& a, Station& b, Air& air) {
    CHECK(a.core.sendFile(fileOf(1500, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1);
    CHECK(b.core.hangUp());
    return air.at;
}

// Where B's first Close after the hang-up starts its rendered audio on the air: a reference pass
// with the same seeds, its FrameSent's end (on the air: Playout adds the output latency) less the
// rendered length (Codex on 2bbb91b5: the first audible sample sits inside peak control's lead,
// not at its start).
SampleTime firstCloseOrigin() {
    Station a(settingsFor("VE2ABC", kSeedA));
    Station b(settingsB());
    Air air{0, 99, 100};
    const SampleTime hung = runToHangUp(a, b, air);
    const int sent = b.sent;
    while (b.sent == sent && air.at < hung + 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(b.sent > sent);
    if (b.sent == sent) return 0;
    return b.sent_at.back() - tx::ackShapeFor(kNoRung).rendered_samples;
}

struct Outcome {
    bool closed_at_once = false;  // PeerClosed before A keyed again
    bool closed_later = false;    // exactly one PeerClosed by the end
};

// The call's callee is W1AW: its ACKs are sealed to its callsign (wire::callPairKey).
std::uint32_t w1awKey() {
    return wire::callsignKey(callsignOf("W1AW"));
}

// Runs the call to B's first Close, which A hears as a Close sealed under `key_override` (the
// call's own key when none) rendered from `origin`, then on until A's transfer ends.
Outcome closeHeardUnder(SampleTime origin, std::optional<std::uint32_t> key_override) {
    Station a(settingsFor("VE2ABC", kSeedA));
    Station b(settingsB());
    Air air{0, 99, 100};
    const SampleTime hung = runToHangUp(a, b, air);
    const wire::StationHash ha = wire::hashCallsign(callsignOf("VE2ABC"));
    const wire::StationHash hb = wire::hashCallsign(callsignOf("W1AW"));
    const std::uint32_t key =
        key_override.value_or(wire::ackKey(wire::callPairKey(hb, ha, w1awKey()), firstCallSeq(ha)));
    const wire::AckWord close{wire::AckType::Close, 0, 0, kNoRung, wire::DriveAdvice::Hold, 0};
    const std::vector<float> audio = tx::renderAck(Band::Wide, close, key, tx::ackShapeFor(kNoRung),
                                                   settingsFor("W1AW", kSeedB).peak);
    std::vector<float> inject(static_cast<std::size_t>(origin), 0.0F);
    inject.insert(inject.end(), audio.begin(), audio.end());
    // A hears only the injection until B's first Close has passed A's input.
    a.deaf_to_peer = true;
    const int sent_b = b.sent;
    const auto end = static_cast<SampleTime>(inject.size());
    while ((b.sent == sent_b || air.at - a.keying.input_latency < end) &&
           air.at < hung + 120 * kSecond)
        stepHearing(a, b, air, inject);
    // That Close is B's, where the reference pass put it: its sync matches the injection's.
    CHECK(b.sent == sent_b + 1 && b.sent_at.back() == end);
    const int sent = a.sent;
    Outcome outcome;
    a.deaf_to_peer = false;
    while (air.at < hung + 200 * kSecond && a.sent == sent &&
           !a.saw(StationEventKind::Disconnected))
        step(a, b, air, kQuiet);
    outcome.closed_at_once = a.saw(StationEventKind::TransferFailed) && a.sent == sent;
    while (air.at < hung + 200 * kSecond && !a.saw(StationEventKind::TransferFailed))
        step(a, b, air, kQuiet);
    outcome.closed_later = a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed};
    return outcome;
}

}  // namespace

ULTRA_TEST(aCloseUnderTheCallsKeyEndsTheTransfer) {
    // The positive arm: the injection is heard, and under the call's key it is B's Close.
    const Outcome outcome = closeHeardUnder(firstCloseOrigin(), std::nullopt);
    CHECK(outcome.closed_at_once && outcome.closed_later);
}

ULTRA_TEST(aCloseUnderAnotherCallsKeyIsNoise) {
    // Another call between the same stations (seq + 1): A's transfer goes on, its next burst is
    // answered by B's own Close, which alone ends it.
    const wire::StationHash ha = wire::hashCallsign(callsignOf("VE2ABC"));
    const wire::StationHash hb = wire::hashCallsign(callsignOf("W1AW"));
    const auto other_seq = static_cast<std::uint16_t>(firstCallSeq(ha) + 1);
    const Outcome outcome = closeHeardUnder(
        firstCloseOrigin(), wire::ackKey(wire::callPairKey(hb, ha, w1awKey()), other_seq));
    CHECK(!outcome.closed_at_once && outcome.closed_later);
}

}  // namespace ultra::engine
