// A Close counts only under its call's ACK key (docs/design/link.md, Close; Codex on 144d6ee4 and
// b691c307): the sender's ACK window checks the key's CRC before the word reaches the transfer, so
// a Close sealed for another call is noise. B hangs up after A's first burst; while A hears B's
// first Close, the test plays A a Close rendered here instead, at the same instant, under a key of
// its choosing. Under the call's key it ends A's transfer at once (the injection is heard); under
// another call's key A retries, and only B's own next Close ends it.

#include <cstdint>
#include <optional>
#include <vector>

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

constexpr SampleTime kSecond = 48000;
constexpr std::uint64_t kSeedA = 43;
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

// B's first transmission begun at or after `from`: its first audible sample, if any.
std::optional<SampleTime> firstSoundAfter(const Station& b, SampleTime from) {
    for (const auto& span : transmissions(b))
        if (span.first >= from) return span.first;
    return std::nullopt;
}

struct Outcome {
    bool closed_at_once = false;  // PeerClosed before A keyed again
    bool closed_later = false;    // exactly one PeerClosed by the end
};

// Runs the call to B's first Close, which A hears as a Close sealed under `key_override` (the
// call's own key when none), then on until A's transfer ends.
Outcome closeHeardUnder(std::optional<std::uint32_t> key_override) {
    Station a(settingsFor("VE2ABC", kSeedA));
    Station b(settingsFor("W1AW", 44));
    Air air{0, 99, 100};
    CHECK(a.core.sendFile(fileOf(1500, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1);
    const SampleTime hung = air.at;
    CHECK(b.core.hangUp());
    const wire::StationHash ha = wire::hashCallsign(callsignOf("VE2ABC"));
    const wire::StationHash hb = wire::hashCallsign(callsignOf("W1AW"));
    const std::uint32_t key =
        key_override.value_or(wire::ackKey(wire::pairKey(hb, ha), firstCallSeq(ha)));
    const wire::AckWord close{wire::AckType::Close, 0, 0, kNoRung, wire::DriveAdvice::Hold, 0};
    const std::vector<float> audio = tx::renderAck(close, key, settingsFor("W1AW", 44).peak);
    // A hears only the injection until B's first Close is over.
    a.deaf_to_peer = true;
    std::vector<float> inject;
    std::optional<SampleTime> start;
    while (air.at < hung + 120 * kSecond) {
        if (!start) {
            start = firstSoundAfter(b, hung);
            if (start) {
                const SampleTime from = *start - static_cast<SampleTime>(tx::kAckLeadSamples);
                inject.assign(static_cast<std::size_t>(from), 0.0F);
                inject.insert(inject.end(), audio.begin(), audio.end());
            }
        }
        stepHearing(a, b, air, inject);
        if (start && !b.core.transmitting() && air.at > *start + tx::renderedAckSamples()) break;
    }
    CHECK(start.has_value());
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
    const Outcome outcome = closeHeardUnder(std::nullopt);
    CHECK(outcome.closed_at_once && outcome.closed_later);
}

ULTRA_TEST(aCloseUnderAnotherCallsKeyIsNoise) {
    // Another call between the same stations (seq + 1): A's transfer goes on, its next burst is
    // answered by B's own Close, which alone ends it.
    const wire::StationHash ha = wire::hashCallsign(callsignOf("VE2ABC"));
    const wire::StationHash hb = wire::hashCallsign(callsignOf("W1AW"));
    const auto other_seq = static_cast<std::uint16_t>(firstCallSeq(ha) + 1);
    const Outcome outcome = closeHeardUnder(wire::ackKey(wire::pairKey(hb, ha), other_seq));
    CHECK(!outcome.closed_at_once && outcome.closed_later);
}

}  // namespace ultra::engine
