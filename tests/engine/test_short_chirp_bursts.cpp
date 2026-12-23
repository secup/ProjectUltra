// Every DATA burst of a call behind the chirp its receiver named (session.md, Short chirps): the
// answerer names each next burst's anchor on its ACK, the sender keys Short only after that ACK
// applied, and every burst after a missed or unusable answer goes Full. Over the air, with the
// call trace: each key-down's chirp against the verdict on the answer before it.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "session/chirp_naming.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

constexpr std::size_t kTraceCapacity = 4096;
constexpr RungCode kDqpsk{3};
// Past a Full anchor's chirp (57,600 samples) with a second's margin for the lead-in and the
// keying: inside a burst's frames.
constexpr SampleTime kFullAnchorGuard = 57'600 + 48'000;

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
    bool finished = false;  // one FileSent at A and one FileReceived at B, before the time limit
    // B's DATA frames that decoded joined across a naming (joinedAcrossANaming).
    std::size_t joined_across_naming = 0;
    std::ptrdiff_t lost_descriptors = 0;  // B's
};

bool isDataFrame(const StationEvent& heard) {
    return rx::isDataCode(heard.code) && (heard.frame_kind == rx::RxEventKind::FrameDecoded ||
                                          heard.frame_kind == rx::RxEventKind::FrameFailed);
}

// The bursts B heard: each one's chirp start (stream) and its members' places (each one's end),
// in slot order: rx reports one event per place, decoded or not.
std::map<SampleTime, std::vector<SampleTime>> placesOf(const Station& b) {
    std::map<SampleTime, std::vector<SampleTime>> places;
    for (const StationEvent& heard : b.frames_heard)
        if (isDataFrame(heard)) places[heard.evidence.start].push_back(heard.evidence.end);
    for (auto& [start, ends] : places) {
        std::ranges::sort(ends);
        ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
    }
    return places;
}

// B's DATA frames decoded as a joined pair (rx reports a joined decode's CFO span unknown) behind
// a Short chirp, at the first slot of that burst that carried their seq, a seq A sent in an
// earlier burst: the other copy can only be one held from before the ACK that named this burst.
// A's burst is the one keyed where B heard the chirp (one air clock; seconds apart).
std::size_t joinedAcrossANaming(const Station& b, const std::vector<CallTrace>& at_a) {
    const std::vector<CallTrace> keyed = ofKind(at_a, TraceKind::DataKeyDown);
    const std::vector<CallTrace> members = ofKind(at_a, TraceKind::Member);
    const auto places = placesOf(b);
    const SampleTime tolerance = samplesFromMs(500);
    std::size_t joined = 0;
    for (const StationEvent& heard : b.frames_heard) {
        if (!isDataFrame(heard) || heard.frame_kind != rx::RxEventKind::FrameDecoded ||
            heard.evidence.chirp_length != sync::ChirpLength::Short ||
            !std::isnan(heard.evidence.cfo_span_hz))
            continue;
        const SampleTime air = heard.evidence.start - b.keying.input_latency;
        const auto burst = std::ranges::find_if(
            keyed, [&](const CallTrace& k) { return std::abs(k.chirp_at - air) <= tolerance; });
        const std::vector<SampleTime>& ends = places.at(heard.evidence.start);
        const auto slot = static_cast<std::uint16_t>(
            std::ranges::lower_bound(ends, heard.evidence.end) - ends.begin());
        if (burst == keyed.end()) continue;
        const auto in_turn = [&](std::uint32_t turn, std::uint16_t at) {
            return std::ranges::find_if(
                members, [&](const CallTrace& m) { return m.turn == turn && m.slot == at; });
        };
        const auto member = in_turn(burst->turn, slot);
        if (member == members.end()) continue;
        const bool earlier_slot = std::ranges::any_of(members, [&](const CallTrace& m) {
            return m.turn == burst->turn && m.slot < slot && m.seq == member->seq;
        });
        const bool earlier_turn = std::ranges::any_of(members, [&](const CallTrace& m) {
            return m.turn < burst->turn && m.seq == member->seq;
        });
        if (!earlier_slot && earlier_turn) ++joined;
    }
    return joined;
}

// Whether A has been on the air through the `guard` samples before B's next capture and through
// that capture: inside a key-down past its first `guard` samples (sampled every 480).
bool deepInKeyDown(const Station& a, const Station& b, SampleTime at, SampleTime guard) {
    const SampleTime t = at - b.keying.input_latency;
    for (SampleTime u = t - guard; u < t + static_cast<SampleTime>(kPeriod); u += 480)
        if (a.airAt(u) == 0.0F) return false;
    return true;
}

// The path from A to B: its noise, and when set B's noise inside each of A's key-downs past a Full
// anchor (chirp, gap and lead-in), its frames heard weaker than its chirp.
struct Path {
    double level;
    std::optional<double> members_level = std::nullopt;
};

// One step at `air.level`, B hearing A's frames at `members_level` when set (deepInKeyDown).
void stepWithMembersAt(Station& a, Station& b, Air& air, std::optional<double> members_level) {
    const bool dip = members_level && deepInKeyDown(a, b, air.at, kFullAnchorGuard);
    a.capture(b, air.at, air.noise_a, air.level);
    b.capture(a, air.at, air.noise_b, dip ? *members_level : air.level);
    playCaptured(a, b, air);
}

void drainInto(Station& station, std::vector<CallTrace>& records) {
    const std::vector<CallTrace> more = drain(station);
    records.insert(records.end(), more.begin(), more.end());
}

// A call from VE2ABC to W1AW carrying `bytes` over `path`. `cut` is called each step with
// both stations and the records so far, to cut a path for a while.
template <typename Cut>
Traced callOf(StationSettings caller, StationSettings callee, std::size_t bytes, Path path,
              Cut cut) {
    caller.trace_capacity = kTraceCapacity;
    callee.trace_capacity = kTraceCapacity;
    Station a{caller};
    Station b{callee};
    CHECK(a.core.sendFile(fileOf(bytes, 7)));
    Air air{0, 11, 22, path.level};
    CHECK(a.core.call(callee.callsign));
    std::vector<CallTrace> at_a;
    std::vector<CallTrace> at_b;
    const SampleTime limit = samplesFromMs(600'000);
    while (air.at < limit &&
           !(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived))) {
        stepWithMembersAt(a, b, air, path.members_level);
        drainInto(a, at_a);
        drainInto(b, at_b);
        cut(a, b, at_a, at_b);
    }
    return {.keyed = ofKind(at_a, TraceKind::DataKeyDown),
            .verdicts = ofKind(at_a, TraceKind::AckDisposition),
            .acks = ofKind(at_b, TraceKind::AckSent),
            .received = b.saw(StationEventKind::FileReceived),
            .finished = a.count(StationEventKind::FileSent) == 1 &&
                        b.count(StationEventKind::FileReceived) == 1,
            .joined_across_naming = joinedAcrossANaming(b, at_a),
            .lost_descriptors = std::ranges::count(b.frames_heard, rx::RxEventKind::DescriptorLost,
                                                   &StationEvent::frame_kind)};
}

// A rung rate measured the short chirp ahead of: Short on a strong reading at a narrow prior when
// a retry costs almost nothing (a one-second turn), so only a missing row names Full.
bool measuredRung(RungCode rung) {
    return session::dataChirpFor(Band::Wide, rung, {.channel_snr_db = 40.0, .prior_bound_hz = 1.0},
                                 samplesFromMs(1'000)) == sync::ChirpLength::Short;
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

// A station that holds `rung`, one with a short-chirp row (rate::ShortChirpLoss): no receiver
// commands, so no climb to a rung without one.
StationSettings heldAt(const char* callsign, std::uint64_t seed, RungCode rung) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.data_rung = rung;
    settings.receiver_commands = false;
    return settings;
}

}  // namespace

// A clean call on a measured rung at a quiet path: the answerer names Short on its ACKs and the
// later bursts go Short, each found by its receiver at the prior it named it at (the file
// arrives). A climbing call names Short only at the rungs rate measured (Full above them).
ULTRA_TEST(aCleanCallKeysItsLaterBurstsShort) {
    const Traced climbing =
        callOf(settingsFor("VE2ABC", 1), settingsFor("W1AW", 2), 3000, {kQuiet}, noCut);
    CHECK(climbing.received);
    checkRule(climbing);
    for (const CallTrace& burst : climbing.keyed)
        CHECK(burst.chirp == sync::ChirpLength::Full || measuredRung(burst.rung));
    const Traced call =
        callOf(heldAt("VE2ABC", 1, kDqpsk), heldAt("W1AW", 2, kDqpsk), 3000, {kQuiet}, noCut);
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
        callOf(heldAt("VE2ABC", 1, kDqpsk), heldAt("W1AW", 2, kDqpsk), 3000, {kQuiet}, deafen);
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
        callOf(heldAt("VE2ABC", 1, kDqpsk), heldAt("W1AW", 2, kDqpsk), 3000, {kQuiet}, deafen);
    CHECK(call.received);
    CHECK(checkRule(call) >= 1);
}

// A DQPSK call whose chirps B hears at +12 dB and whose frames at -4 dB (kNoisy is -12 dB): each
// burst's chirp reading names the next one Short, while members fail and leave their soft copies.
// A resend behind a Short chirp joins the copy held from before the ACK that named it (rx's
// nameShortChirp opens no epoch; a new expectation would), at its first slot in that burst, and
// the file arrives.
ULTRA_TEST(aResendAfterANamingJoinsItsFirstCopy) {
    const double chirps = kNoisy * std::pow(10.0, -24.0 / 20.0);
    const double members = kNoisy * std::pow(10.0, -8.0 / 20.0);
    const Traced call = callOf(heldAt("VE2ABC", 1, kDqpsk), heldAt("W1AW", 2, kDqpsk), 3000,
                               {chirps, members}, noCut);
    CHECK(call.received);
    checkRule(call);
    CHECK(shortBursts(call) >= 1);
    CHECK(call.joined_across_naming >= 1);
}

// A held spread call (rungs 1 and 2) on a quiet path names its later bursts Short. Each is named
// from a frame read behind a chirp (a Full one's span is its 4.8 Hz phantom bound) grown by the
// drift of at least one turn, so the prior it is named at lies past the 5.3 Hz spread was first
// measured at and below the short chirp's own bound, where rate's row now holds.
ULTRA_TEST(aHeldSpreadCallNamesItsLaterBurstsShort) {
    for (const RungCode spread : {RungCode{1}, RungCode{2}}) {
        const Traced call =
            callOf(heldAt("VE2ABC", 1, spread), heldAt("W1AW", 2, spread), 600, {kQuiet}, noCut);
        CHECK(call.received);
        checkRule(call);
        const std::size_t later =
            static_cast<std::size_t>(std::ranges::count_if(call.keyed, [](const CallTrace& burst) {
                return burst.turn > 1 && burst.chirp == sync::ChirpLength::Short;
            }));
        CHECK(later >= 2);
    }
}

// An OFDM call on a quiet path names its later bursts Short; one whose chirps read 2 dB, below
// OFDM's 3 dB row, keeps every burst Full.
ULTRA_TEST(anOfdmCallGoesShortOnlyFromAThreeDbReading) {
    constexpr RungCode kOfdm{4};
    const auto call = [&](double level) {
        return callOf(heldAt("VE2ABC", 1, kOfdm), heldAt("W1AW", 2, kOfdm), 4000, {level}, noCut);
    };
    const Traced quiet = call(kQuiet);
    CHECK(quiet.received && quiet.keyed.size() >= 2);
    checkRule(quiet);
    CHECK(shortBursts(quiet) >= 1);
    const Traced below = call(kNoisy * std::pow(10.0, -14.0 / 20.0));  // kNoisy is -12 dB
    CHECK(below.received && below.keyed.size() >= 2);
    CHECK(shortBursts(below) == 0);
    for (const CallTrace& ack : below.acks)
        CHECK(!ack.word.next_short);
}

// B loses the descriptor of a five-slot tail behind a Short anchor and reads all W places: its
// answer comes the missing slots late, inside A's window, and applies. With that answer lost too,
// A's window times out once and the resend goes Full.
ULTRA_TEST(aShortTailWithoutItsDescriptorIsAnsweredLateOrResentFull) {
    constexpr RungCode kOfdm{5};
    const std::size_t window = dataWindow(Band::Wide, kOfdm);
    const std::size_t bytes =
        (window + 2) *
            wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kOfdm))) -
        link::kFileHeaderBytes;
    const SampleTime anchor = static_cast<SampleTime>(
        sync::anchorSamples(sync::chirpOf(Band::Wide, sync::ChirpLength::Short)));
    const auto descriptor =
        static_cast<SampleTime>(phy::frameSamples(tx::ofdmDescriptorShape(phy::kWideOfdm).shape));
    for (const bool answer_lost : {false, true}) {
        std::size_t scanned = 0;  // A's air, up to the tail's first sample
        const auto cut = [&](Station& a, Station& b, const std::vector<CallTrace>& at_a,
                             const std::vector<CallTrace>&) {
            a.noise_floor = kNoClimbNoise;
            const std::size_t keyed = ofKind(at_a, TraceKind::DataKeyDown).size();
            const bool open = ofKind(at_a, TraceKind::AckDisposition).size() < 2;
            a.deaf_to_peer = answer_lost && keyed == 2 && open;
            if (keyed == 0) scanned = a.air.size();
            if (keyed != 1) return;
            while (scanned < a.air.size() && a.air[scanned] == 0.0F)
                ++scanned;
            const SampleTime from = static_cast<SampleTime>(scanned) + anchor;
            const SampleTime next = b.core.now() - b.keying.input_latency;
            b.deaf_to_peer = scanned < a.air.size() && next >= from && next < from + descriptor;
        };
        const Traced call =
            callOf(heldAt("VE2ABC", 1, kOfdm), heldAt("W1AW", 2, kOfdm), bytes, {kQuiet}, cut);
        const std::size_t turns = answer_lost ? 3 : 2;
        CHECK(call.finished && checkRule(call) == turns - 2);
        CHECK(call.keyed.size() == turns && call.verdicts.size() == turns && call.acks.size() >= 2);
        if (call.keyed.size() != turns || call.verdicts.size() != turns || call.acks.size() < 2)
            continue;
        CHECK(call.keyed[1].chirp == sync::ChirpLength::Short && call.keyed[1].count == 5);
        CHECK(call.lost_descriptors == 1);
        for (std::size_t k = 0; k < turns; ++k)
            CHECK(call.verdicts[k].disposition ==
                  (answer_lost && k == 1 ? TraceDisposition::Missed : TraceDisposition::Applied));
        // B's answer to the tail starts after the W places it read, not after the five sent.
        const SampleTime late = call.keyed[1].at + dataBurstSamples(Band::Wide, kOfdm, window) -
                                dataBurstSamples(Band::Wide, kOfdm, 5);
        const SampleTime start =
            call.acks[1].at - tx::ackShapeFor(Band::Wide, kOfdm).rendered_samples;
        CHECK(start >= late && start <= late + session::kMaxDeafAfter + wire::kMaxAnswerLateness);
    }
}

}  // namespace ultra::engine
