// Every DATA burst of a call behind the chirp its receiver named (session.md, Short chirps): the
// answerer names each next burst's anchor on its ACK, the sender keys Short only after that ACK
// applied, and every burst after a missed or unusable answer goes Full. Over the air, with the
// call trace: each key-down's chirp against the verdict on the answer before it.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "sync/chirp.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

constexpr std::size_t kTraceCapacity = 4096;

std::vector<CallTrace> drain(Station& station) {
    std::vector<CallTrace> all;
    std::vector<CallTrace> buffer(256);
    while (const std::size_t n = station.core.takeTraces(buffer))
        all.insert(all.end(), buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
    return all;
}

std::vector<CallTrace> ofKind(const std::vector<CallTrace>& records, TraceKind kind) {
    std::vector<CallTrace> out;
    std::copy_if(records.begin(), records.end(), std::back_inserter(out),
                 [kind](const CallTrace& r) { return r.kind == kind; });
    return out;
}

// What a call did: the sender's key-downs and verdicts, the answerer's ACKs.
struct Traced {
    std::vector<CallTrace> keyed;     // A's DataKeyDown, by turn
    std::vector<CallTrace> verdicts;  // A's AckDisposition, by turn
    std::vector<CallTrace> acks;      // B's AckSent
    bool received = false;
};

// A call from VE2ABC to W1AW carrying `bytes` at noise `level`. `cut` is called each step with
// both stations and the records so far, to cut a path for a while.
template <typename Cut>
Traced callOf(StationSettings caller, StationSettings callee, std::size_t bytes, double level,
              Cut cut) {
    caller.trace_capacity = kTraceCapacity;
    callee.trace_capacity = kTraceCapacity;
    Station a{caller};
    Station b{callee};
    CHECK(a.core.sendFile(fileOf(bytes, 7)));
    Air air{0, 11, 22, level};
    CHECK(a.core.call(callee.callsign));
    std::vector<CallTrace> at_a;
    std::vector<CallTrace> at_b;
    const SampleTime limit = samplesFromMs(600'000);
    while (air.at < limit && !b.saw(StationEventKind::FileReceived)) {
        step(a, b, air, level);
        const std::vector<CallTrace> more_a = drain(a);
        const std::vector<CallTrace> more_b = drain(b);
        at_a.insert(at_a.end(), more_a.begin(), more_a.end());
        at_b.insert(at_b.end(), more_b.begin(), more_b.end());
        cut(a, b, at_a, at_b);
    }
    return {.keyed = ofKind(at_a, TraceKind::DataKeyDown),
            .verdicts = ofKind(at_a, TraceKind::AckDisposition),
            .acks = ofKind(at_b, TraceKind::AckSent),
            .received = b.saw(StationEventKind::FileReceived)};
}

std::size_t shortBursts(const Traced& call) {
    return static_cast<std::size_t>(std::ranges::count_if(
        call.keyed, [](const CallTrace& r) { return r.chirp == sync::ChirpLength::Short; }));
}

// The one rule: a burst after the first goes Short iff the answer to the burst before it applied
// and named it Short. Returns the bursts after a missed or unusable answer.
std::size_t checkRule(const Traced& call) {
    std::size_t after_unheard = 0;
    for (const CallTrace& burst : call.keyed) {
        if (burst.turn <= 1) continue;
        const auto before = std::ranges::find_if(
            call.verdicts, [&](const CallTrace& v) { return v.turn == burst.turn - 1; });
        CHECK(before != call.verdicts.end());
        if (before == call.verdicts.end()) continue;
        const bool applied = before->disposition == TraceDisposition::Applied;
        const bool named = applied && before->word_set && before->word.next_short;
        CHECK((burst.chirp == sync::ChirpLength::Short) == named);
        if (!applied) {
            ++after_unheard;
            CHECK(burst.chirp == sync::ChirpLength::Full);
        }
    }
    return after_unheard;
}

void noCut(Station&, Station&, const std::vector<CallTrace>&, const std::vector<CallTrace>&) {}

// A station that holds the call's first rung, the measured spread rung 1
// (rate::kShortChirpLosses): no receiver commands, so no climb to an unmeasured rung.
StationSettings heldAtRung1(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.receiver_commands = false;
    return settings;
}

}  // namespace

// A clean call on a measured rung at a quiet path: the answerer names Short on its ACKs and the
// later bursts go Short, each found by its receiver at the prior it named it at (the file
// arrives). A climbing call names Short only at the measured rungs (rung 2, then Full above).
ULTRA_TEST(aCleanCallKeysItsLaterBurstsShort) {
    const Traced climbing =
        callOf(settingsFor("VE2ABC", 1), settingsFor("W1AW", 2), 3000, kQuiet, noCut);
    CHECK(climbing.received);
    checkRule(climbing);
    for (const CallTrace& burst : climbing.keyed)
        CHECK(burst.chirp == sync::ChirpLength::Full || burst.rung.value <= 2);
    const Traced call =
        callOf(heldAtRung1("VE2ABC", 1), heldAtRung1("W1AW", 2), 600, kQuiet, noCut);
    CHECK(call.received);
    CHECK(call.keyed.size() >= 3);
    CHECK(shortBursts(call) >= 2);
    checkRule(call);
}

// The sender misses an ACK that named Short: the next burst goes Full (a resend after the window
// it could not read), and once an answer applies again the bursts go Short again.
ULTRA_TEST(aBurstAfterAMissedAckGoesFull) {
    // Deaf from the second burst's key-down through the end of the ACK that answers it.
    std::optional<std::size_t> acks_at_cut;
    const auto deafen = [&acks_at_cut](Station& a, Station&, const std::vector<CallTrace>& at_a,
                                       const std::vector<CallTrace>& at_b) {
        const std::size_t acks = ofKind(at_b, TraceKind::AckSent).size();
        if (!acks_at_cut && ofKind(at_a, TraceKind::DataKeyDown).size() == 2) acks_at_cut = acks;
        a.deaf_to_peer = acks_at_cut && acks <= *acks_at_cut;
    };
    const Traced call =
        callOf(heldAtRung1("VE2ABC", 1), heldAtRung1("W1AW", 2), 600, kQuiet, deafen);
    CHECK(call.received);
    CHECK(checkRule(call) >= 1);
    CHECK(shortBursts(call) >= 2);
}

// The answerer misses the second burst (named Short): no ACK, the sender's window times out and
// its resend goes Full. Deaf from the first burst's end (its report) to the second's verdict.
ULTRA_TEST(anRtoResendGoesFull) {
    const auto deafen = [](Station&, Station& b, const std::vector<CallTrace>& at_a,
                           const std::vector<CallTrace>&) {
        const std::size_t verdicts = ofKind(at_a, TraceKind::AckDisposition).size();
        b.deaf_to_peer = !ofKind(at_a, TraceKind::DataKeyDown).empty() && verdicts < 2;
    };
    const Traced call =
        callOf(heldAtRung1("VE2ABC", 1), heldAtRung1("W1AW", 2), 600, kQuiet, deafen);
    CHECK(call.received);
    CHECK(checkRule(call) >= 1);
}

// No measured row for an OFDM rung's frame: every burst goes Full on a quiet path.
ULTRA_TEST(anUnmeasuredRungKeepsTheFullChirp) {
    const Traced call = callOf(ofdmSettingsFor("VE2ABC", 1, RungCode{5}),
                               ofdmSettingsFor("W1AW", 2, RungCode{5}), 8000, kQuiet, noCut);
    CHECK(call.received);
    CHECK(call.keyed.size() >= 2);
    CHECK(shortBursts(call) == 0);
    for (const CallTrace& ack : call.acks)
        CHECK(!ack.word.next_short);
}

}  // namespace ultra::engine
