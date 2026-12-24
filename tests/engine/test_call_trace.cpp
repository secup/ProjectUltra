// The call trace (docs/design/engine.md, The call trace): what a whole OFDM call did, as the two
// stations record it, against what the call is known to have done.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "session/call_control.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
constexpr double kLevel = 0.014;
// Full setup advances CallControl's exchange when dialling and again on ConnectAck.
constexpr std::uint32_t kFirstCall = 2;

StationSettings traced(const char* callsign, std::uint64_t seed, std::size_t capacity) {
    StationSettings settings = ofdmSettingsFor(callsign, seed, kRung);
    settings.trace_capacity = capacity;
    return settings;
}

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

// The bytes the intervals cover, each counted once; and whether any byte was covered twice.
struct Coverage {
    std::size_t bytes = 0;
    bool overlap = false;
    bool from_zero = false;
};
Coverage coverageOf(const std::vector<CallTrace>& intervals) {
    std::map<std::uint32_t, std::uint32_t> held;  // start -> end
    Coverage out;
    for (const CallTrace& r : intervals) {
        for (const auto& [start, end] : held)
            out.overlap = out.overlap || (r.offset < end && start < r.offset + r.length);
        held[r.offset] = std::max(held[r.offset], r.offset + r.length);
    }
    std::uint32_t reach = 0;
    out.from_zero = !held.empty() && held.begin()->first == 0;
    for (const auto& [start, end] : held) {
        if (start > reach) break;
        reach = std::max(reach, end);
    }
    out.bytes = reach;
    return out;
}

// 20 frames' worth (the stream's header rides in the first): 13 + 7, two bursts at rung 5, the
// second a tail (link.md, The tail): its 7 frames and copies of them, 7 to 13 slots.
std::vector<std::uint8_t> twoBurstFile() {
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
    return fileOf(payload * 20 - link::kFileHeaderBytes, 5);
}

// A's records of a clean two-burst call: each key-down with its slots (the second burst's padding
// repeats marked), one Applied verdict per turn, and the acknowledged intervals the whole stream
// exactly once. Returns the key-downs and the verdicts.
std::pair<std::vector<CallTrace>, std::vector<CallTrace>> checkSender(
    const std::vector<CallTrace>& at_a, std::size_t stream) {
    const std::vector<CallTrace> keyed = ofKind(at_a, TraceKind::DataKeyDown);
    const std::vector<CallTrace> members = ofKind(at_a, TraceKind::Member);
    const std::vector<CallTrace> verdicts = ofKind(at_a, TraceKind::AckDisposition);
    const std::size_t window = dataWindow(Band::Wide, kRung);
    CHECK(keyed.size() == 2 && verdicts.size() == 2);
    if (keyed.size() != 2 || verdicts.size() != 2) return {};
    const std::size_t tail = keyed[1].count;
    CHECK(keyed[0].count == window && tail >= 7 && tail <= window);
    CHECK(members.size() == window + tail);
    if (members.size() != window + tail) return {};
    for (std::size_t k = 0; k < 2; ++k) {
        CHECK(keyed[k].turn == k + 1 && keyed[k].rung == kRung && keyed[k].epoch == 0);
        CHECK(keyed[k].flag && keyed[k].call != 0);
        CHECK(verdicts[k].turn == keyed[k].turn && verdicts[k].at > keyed[k].at);
        // A key-down's chirp: its frames' end less the chirp-to-end of its own slots (the anchor
        // follows the band filter's precursor, never the key-down's first sample).
        CHECK(keyed[k].chirp_at ==
              keyed[k].at - chirpToEndSamples(Band::Wide, kRung, keyed[k].count, keyed[k].chirp));
        CHECK(verdicts[k].disposition == TraceDisposition::Applied && verdicts[k].word_set);
    }
    // Burst 1: seqs 0..12, no repeat. Burst 2: seqs 13..19, then 13.. again as repeats.
    for (std::size_t i = 0; i < members.size(); ++i) {
        const bool second = i >= window;
        const std::size_t slot = second ? i - window : i;
        const std::size_t seq = second ? window + slot % 7 : slot;
        CHECK(members[i].turn == (second ? 2U : 1U) && members[i].slot == slot);
        CHECK(members[i].seq == seq && members[i].flag == (second && slot >= 7));
    }
    const Coverage acked = coverageOf(ofKind(at_a, TraceKind::Acknowledged));
    CHECK(acked.from_zero && !acked.overlap && acked.bytes == stream);
    return {keyed, verdicts};
}

// B's records of it: each burst settled whole at the rung its descriptor named, each ACK sent the
// word A judged, each chirp on A's air clock, and the delivered intervals the stream exactly once.
// Every member read, in slot order, and decoded. The first read of each (epoch, seq) is the frame
// ARQ accepted from it, in the same order; a later read of it (the second burst's padding repeats)
// is accepted nowhere.
void checkReads(const std::vector<CallTrace>& at_b) {
    const std::vector<CallTrace> reads = ofKind(at_b, TraceKind::MemberRead);
    const std::size_t window = dataWindow(Band::Wide, kRung);
    CHECK(reads.size() > window && reads.size() <= 2 * window);  // the second burst a tail
    std::vector<std::pair<std::uint8_t, std::uint32_t>> first;
    for (std::size_t i = 0; i < reads.size(); ++i) {
        const bool second = i >= window;
        CHECK(reads[i].rx_burst == (second ? 2U : 1U) &&
              reads[i].slot == (second ? i - window : i));
        CHECK(reads[i].read == TraceRead::Decoded);
        const std::pair<std::uint8_t, std::uint32_t> frame{reads[i].epoch, reads[i].seq};
        if (std::find(first.begin(), first.end(), frame) == first.end()) first.push_back(frame);
    }
    std::vector<std::pair<std::uint8_t, std::uint32_t>> accepted;
    for (const CallTrace& record : ofKind(at_b, TraceKind::Accepted))
        accepted.emplace_back(record.epoch, record.seq);
    CHECK(first == accepted);
}

// One span per key-down the station sent, in order, ending where its FrameSent did; DATA spans
// are the DataKeyDowns and ACK spans the AckSents, at the same ends. Inline every key-down is
// handed over at its decision, so none reads a late key.
void checkSpans(const Station& station, const std::vector<CallTrace>& records) {
    const std::vector<CallTrace> spans = ofKind(records, TraceKind::KeyedSpan);
    CHECK(spans.size() == station.sent_at.size());
    if (spans.size() != station.sent_at.size()) return;
    for (std::size_t i = 0; i < spans.size(); ++i)
        CHECK(spans[i].at == station.sent_at[i] && spans[i].begin < spans[i].at &&
              spans[i].key != TraceKey::None && spans[i].scheduled == spans[i].begin);
    const auto ends_of = [&](TraceKey key) {
        std::vector<SampleTime> ends;
        for (const CallTrace& span : spans)
            if (span.key == key) ends.push_back(span.at);
        return ends;
    };
    const auto at_of = [](const std::vector<CallTrace>& of) {
        std::vector<SampleTime> ends;
        ends.reserve(of.size());
        for (const CallTrace& record : of)
            ends.push_back(record.at);
        return ends;
    };
    CHECK(ends_of(TraceKey::Data) == at_of(ofKind(records, TraceKind::DataKeyDown)));
    CHECK(ends_of(TraceKey::Ack) == at_of(ofKind(records, TraceKind::AckSent)));
    CHECK(!ends_of(TraceKey::Control).empty());
}

void checkReceiver(const Station& b, const std::vector<CallTrace>& at_b,
                   const std::vector<CallTrace>& keyed, const std::vector<CallTrace>& verdicts,
                   std::size_t stream) {
    const std::vector<CallTrace> settled = ofKind(at_b, TraceKind::Settled);
    const std::vector<CallTrace> acks = ofKind(at_b, TraceKind::AckSent);
    const bool sizes =
        settled.size() == 2 && acks.size() == 2 && keyed.size() == 2 && verdicts.size() == 2;
    CHECK(sizes);
    if (!sizes) return;
    for (std::size_t k = 0; k < 2; ++k) {
        CHECK(settled[k].rx_burst == k + 1 && acks[k].rx_burst == k + 1);
        CHECK(settled[k].read_rung == kRung && settled[k].rung == kRung && settled[k].epoch == 0);
        CHECK(settled[k].count == keyed[k].count && settled[k].failed == 0);
        CHECK(acks[k].word_set && acks[k].word == verdicts[k].word);
        std::printf("burst %zu: A's chirp at %lld, B's at %lld\n", k + 1,
                    static_cast<long long>(keyed[k].chirp_at),
                    static_cast<long long>(settled[k].chirp_at));
        CHECK(std::llabs(settled[k].chirp_at - keyed[k].chirp_at) <= 48);
        // Settled is timed with the member that closed the burst (when B decided it), after the
        // burst left A's air; its ACK leaves later still.
        CHECK(settled[k].at > keyed[k].at && acks[k].at > settled[k].at);
        CHECK(std::any_of(b.frames_heard.begin(), b.frames_heard.end(),
                          [&](const StationEvent& e) { return e.at == settled[k].at; }));
    }
    // The last delivery completes the file: FileReceived's time.
    const std::vector<CallTrace> delivered = ofKind(at_b, TraceKind::Covered);
    CHECK(!delivered.empty() && delivered.back().at == b.timeOf(StationEventKind::FileReceived));
    const Coverage covered = coverageOf(ofKind(at_b, TraceKind::Covered));
    CHECK(covered.from_zero && !covered.overlap && covered.bytes == stream);
    // Every member accepted once, each before the ACK of its burst left B's air.
    const std::vector<CallTrace> accepted = ofKind(at_b, TraceKind::Accepted);
    const Coverage held = coverageOf(accepted);
    CHECK(held.from_zero && !held.overlap && held.bytes == stream);
    for (const CallTrace& record : accepted)
        CHECK(record.rx_burst >= 1 && record.rx_burst <= 2 && record.epoch == 0 &&
              record.at < acks[record.rx_burst - 1].at);
    checkReads(at_b);
}

// The air audit reads the burst immediately after its span, followed by its slots in order.
void checkRetiredBurst(const Station& a, const std::vector<CallTrace>& records) {
    const auto span = std::ranges::find(records, TraceKey::Data, &CallTrace::key);
    const auto index = static_cast<std::size_t>(span - records.begin());
    const std::size_t slots = dataWindow(Band::Wide, kRung);
    CHECK(ofKind(records, TraceKind::DataKeyDown).size() == 1);
    CHECK(ofKind(records, TraceKind::Member).size() == slots);
    CHECK(index + 1 + slots < records.size() && a.sent_at.size() > 1);
    if (index + 1 + slots >= records.size() || a.sent_at.size() <= 1) return;
    CHECK(span->kind == TraceKind::KeyedSpan && span->call == kFirstCall &&
          span->at == a.sent_at[1]);
    const SampleTime ended = a.timeOf(StationEventKind::Disconnected);
    CHECK(span->begin < ended && ended < span->at);
    CHECK(span->at - span->begin == dataBurstSamples(Band::Wide, kRung, slots));
    const CallTrace& burst = records[index + 1];
    CHECK(burst.kind == TraceKind::DataKeyDown && burst.call == span->call && burst.turn == 1);
    CHECK(burst.at == span->at && burst.rung == kRung && burst.epoch == 0 && burst.count == slots);
    CHECK(burst.flag && burst.anchor == TraceAnchor::Kept);
    CHECK(burst.chirp_at == burst.at - chirpToEndSamples(Band::Wide, kRung, slots));
    CHECK(a.rungs_sent[1] == burst.rung && a.data_frames_sent[1] == slots);
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
    for (std::size_t i = 0; i < slots; ++i) {
        const CallTrace& member = records[index + 2 + i];
        CHECK(member.kind == TraceKind::Member && member.call == burst.call);
        CHECK(member.turn == burst.turn && member.at == burst.at);
        CHECK(member.slot == i && member.seq == i && !member.flag);
        CHECK(member.offset == i * payload && member.length == payload);
    }
}

}  // namespace

// A clean two-burst call, both ends traced, is what the call did (checkSender, checkReceiver).
ULTRA_TEST(aCleanCallsTraceIsWhatTheCallDid) {
    Station a(traced("VE2ABC", 1, 4096));
    a.noise_floor = kNoClimbNoise;
    Station b(traced("W1AW", 2, 4096));
    const std::vector<std::uint8_t> file = twoBurstFile();
    const std::size_t stream = file.size() + link::kFileHeaderBytes;
    CHECK(a.core.sendFile(file) && a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, kLevel) > 0.0);
    CHECK(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived));
    const std::vector<CallTrace> at_a = drain(a);
    const std::vector<CallTrace> at_b = drain(b);
    CHECK(!a.core.traceOverflowed() && !b.core.traceOverflowed());
    const auto [keyed, verdicts] = checkSender(at_a, stream);
    checkReceiver(b, at_b, keyed, verdicts, stream);
    checkSpans(a, at_a);
    checkSpans(b, at_b);
}

ULTRA_TEST(aHangUpDuringDataKeepsTheBurstInItsOriginalCallsTrace) {
    const auto redial = [](Station& a, Station& b) {
        Air air{0, 11, 22, kLevel};
        CHECK(a.core.sendFile(twoBurstFile()) && a.core.call(callsignOf("W1AW")));
        const SampleTime start = firstBurstStart(a, b, air);
        CHECK(start > 0 && a.sent == 1);
        if (start <= 0 || a.sent != 1) return;
        // Retire the sender before Playout reports the DATA, then redial in the same control step.
        const auto next = callsignOf("K1ABC");
        const auto peer = wire::hashCallsign(next);
        CHECK(a.core.hangUp() && a.core.call(next));
        CHECK(runUntil(a, b, air, 120.0, [&] {
                  return !a.controls_sent.empty() && a.controls_sent.back().peer == peer;
              }) > 0.0);
        CHECK(!a.controls_sent.empty() &&
              a.controls_sent.back().control == session::ControlJob::Connect);
        CHECK(a.count(StationEventKind::Calling) == 2 &&
              a.count(StationEventKind::Disconnected) == 1);
        CHECK(a.connected.size() == 1 && !a.saw(StationEventKind::CallFailed));
        CHECK((a.failed_why == std::vector{TransferEnd::HungUp}));
        CHECK(!a.saw(StationEventKind::FileSent));
        CHECK(!a.saw(StationEventKind::AckHeard) && !b.saw(StationEventKind::FileReceived));
    };
    Station a(traced("VE2ABC", 1, 4096));
    Station b(traced("W1AW", 2, 4096));
    Station plain_a(traced("VE2ABC", 1, 0));
    a.noise_floor = plain_a.noise_floor = kNoClimbNoise;
    Station plain_b(traced("W1AW", 2, 0));
    redial(a, b);
    redial(plain_a, plain_b);
    CHECK(a.air == plain_a.air && b.air == plain_b.air);
    CHECK(a.events == plain_a.events && b.events == plain_b.events);
    const auto sender = drain(a);
    CHECK(!a.core.traceOverflowed() && !b.core.traceOverflowed());
    CHECK(ofKind(drain(b), TraceKind::Accepted).size() == dataWindow(Band::Wide, kRung));
    checkSpans(a, sender);
    checkRetiredBurst(a, sender);
    const auto verdicts = ofKind(sender, TraceKind::AckDisposition);
    CHECK(verdicts.size() == 1);
    if (verdicts.size() == 1) {
        CHECK(verdicts[0].call == kFirstCall && verdicts[0].turn == 1 && !verdicts[0].word_set);
        CHECK(verdicts[0].disposition == TraceDisposition::Cancelled);
    }
    CHECK(ofKind(sender, TraceKind::Acknowledged).empty());
    CHECK(ofKind(sender, TraceKind::Recut).empty());
}

// The same hang-up after the report cancels an already open window exactly once.
ULTRA_TEST(aHangUpWhileWaitingForAnAckTracesOneCancellation) {
    Station a(traced("VE2ABC", 1, 4096));
    Station b(traced("W1AW", 2, 4096));
    Air air{0, 11, 22, kLevel};
    CHECK(a.core.sendFile(twoBurstFile()) && a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 120.0, [&] { return a.sent_at.size() >= 2; }) > 0.0);
    const auto before = drain(a);
    CHECK(ofKind(before, TraceKind::DataKeyDown).size() == 1);
    CHECK(ofKind(before, TraceKind::AckDisposition).empty());
    CHECK(a.core.hangUp());
    step(a, b, air, kLevel);
    a.core.finishTrace();
    const auto after = drain(a);
    const auto decisions = ofKind(after, TraceKind::AckDisposition);
    CHECK(decisions.size() == 1);
    if (decisions.size() != 1) return;
    CHECK(decisions[0].call == kFirstCall && decisions[0].turn == 1);
    CHECK(decisions[0].disposition == TraceDisposition::Cancelled && !decisions[0].word_set);
    CHECK(ofKind(after, TraceKind::Acknowledged).empty());
    CHECK(ofKind(after, TraceKind::Recut).empty());
}

// The trace is an observer: the same call with it off puts the same samples on the air, and a
// trace too small for it latches overflow without changing the call.
ULTRA_TEST(theTraceChangesNothingOnTheAir) {
    const std::vector<std::uint8_t> file = twoBurstFile();
    Station a_on(traced("VE2ABC", 1, 4096));
    Station b_on(traced("W1AW", 2, 4096));
    Station a_off(traced("VE2ABC", 1, 0));
    Station b_off(traced("W1AW", 2, 4));
    for (Station* a : {&a_on, &a_off})
        CHECK(a->core.sendFile(file) && a->core.call(callsignOf("W1AW")));
    CHECK(run(a_on, b_on, 300.0, kLevel) > 0.0);
    CHECK(run(a_off, b_off, 300.0, kLevel) > 0.0);
    CHECK(a_on.air == a_off.air && b_on.air == b_off.air);
    CHECK(a_on.events == a_off.events && b_on.events == b_off.events);
    std::vector<CallTrace> none(8);
    CHECK(a_off.core.takeTraces(none) == 0 && !a_off.core.traceOverflowed());
    CHECK(b_off.core.traceOverflowed());
}

// A forced end with a window open: finishTrace gives it its Pending verdict, takeTraces still
// drains it, and nothing is recorded after.
ULTRA_TEST(finishingTheTraceClosesAnOpenWindowAsPending) {
    Station a(traced("VE2ABC", 1, 4096));
    Station b(traced("W1AW", 2, 4096));
    CHECK(a.core.sendFile(twoBurstFile()) && a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kLevel};
    std::vector<CallTrace> at_a;
    // Until A's first burst has left the air (its window is then open until the ACK decides).
    while (ofKind(at_a, TraceKind::DataKeyDown).empty() && air.at < samplesFromMs(120'000)) {
        step(a, b, air, kLevel);
        const std::vector<CallTrace> more = drain(a);
        at_a.insert(at_a.end(), more.begin(), more.end());
    }
    CHECK(ofKind(at_a, TraceKind::DataKeyDown).size() == 1);
    CHECK(ofKind(at_a, TraceKind::AckDisposition).empty());
    a.core.finishTrace();
    const std::vector<CallTrace> last = drain(a);
    CHECK(last.size() == 1);
    if (last.size() != 1) return;
    CHECK(last[0].kind == TraceKind::AckDisposition && last[0].turn == 1);
    CHECK(last[0].disposition == TraceDisposition::Pending && !last[0].word_set);
    for (int p = 0; p < 2000; ++p)
        step(a, b, air, kLevel);
    CHECK(drain(a).empty());
}

}  // namespace ultra::engine
