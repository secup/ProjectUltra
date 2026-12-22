// A burst the stream stopped, read by the real receiver (tx.md, Streaming is on, item 9): the
// members wholly on the air before the stop decode, the member the stop cut and every one after it
// are lost as a channel loses them (never decoded, never refused), nothing is accepted that A did
// not send in those slots, B's ACK names exactly the members after the stop as holes, and A's
// next burst starts at the first of them.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <set>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "wire/ack_word.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
constexpr std::size_t kFileBytes = 9000;  // three windows at kRung

std::vector<CallTrace> drain(Station& station) {
    std::vector<CallTrace> all;
    std::vector<CallTrace> buffer(256);
    while (const std::size_t n = station.core.takeTraces(buffer))
        all.insert(all.end(), buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
    return all;
}

// The records of `kind` of the call's burst `n` at either end (A's turn, B's rx_burst: both count
// from one).
std::vector<CallTrace> burstOf(const std::vector<CallTrace>& records, TraceKind kind,
                               std::uint32_t n) {
    std::vector<CallTrace> out;
    std::copy_if(
        records.begin(), records.end(), std::back_inserter(out), [kind, n](const CallTrace& r) {
            return r.kind == kind && (kind == TraceKind::Member ? r.turn == n : r.rx_burst == n);
        });
    return out;
}

// The stall's place: member 5 of 13 is the first the stream cannot deliver in time, so the
// members wholly on the air before it are four (tx.md, Streaming is on, item 9).
constexpr std::size_t kPrefix = 4;

// One read per place the descriptor announced, in slot order: the first four decoded, the rest
// lost; no member is refused.
void checkReads(const std::vector<CallTrace>& reads, std::size_t window) {
    CHECK(reads.size() == window);
    for (std::size_t i = 0; i < reads.size(); ++i) {
        CHECK(reads[i].slot == i && reads[i].read != TraceRead::Refused);
        CHECK((reads[i].read == TraceRead::Decoded) == (i < kPrefix));
    }
}

// What B accepted is A's seqs in those slots (`sent`, A's first burst), each once. The first
// epoch's seqs are contiguous from 0, so B's answer `ack` is cumulative: next expected the first
// lost slot's seq, mask empty (bit 0, the next expected itself, is never set: the sender refuses
// such a word). A's next burst (`resent`) resends from the cut: its first member is the first lost
// one's piece.
void checkAnswer(const std::vector<CallTrace>& sent, const std::vector<CallTrace>& accepted,
                 const CallTrace& ack, const std::vector<CallTrace>& resent) {
    std::set<std::uint32_t> held;
    for (const CallTrace& r : accepted)
        CHECK(held.insert(r.seq).second);
    std::set<std::uint32_t> expected;
    for (const CallTrace& m : sent)
        if (m.slot < kPrefix) expected.insert(m.seq);
    CHECK(held == expected);
    CHECK(ack.word_set && ack.word.type == wire::AckType::Ack && ack.word.move_epoch == 0);
    CHECK(ack.word.group == (sent[kPrefix].seq & 63U) && ack.word.frame_mask == 0);
    CHECK(!resent.empty());
    if (resent.empty()) return;
    CHECK(resent.front().slot == 0 && resent.front().offset == sent[kPrefix].offset);
}

}  // namespace

// A member deep in A's first burst stalls for ten seconds (as in
// aStallPastTheAnswerEnvelopeIsReportedAndForgotten): the stream stops part-way.
ULTRA_TEST(aStoppedBurstsCutMembersAreLostCleanlyAndNamedAsHoles) {
    StationSettings sending = ofdmSettingsFor("VE2ABC", 41, kRung);
    sending.render_costs = {.frame = 0,
                            .stall = RenderStall{.burst = 0, .frame = 5, .cost = 480'000}};
    sending.trace_capacity = 4096;
    StationSettings answering = ofdmSettingsFor("W1AW", 43, kRung);
    answering.trace_capacity = 4096;
    Station a(sending);
    a.noise_floor = kNoClimbNoise;
    Station b(answering);
    const std::vector<std::uint8_t> file = fileOf(kFileBytes, 42);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kQuiet};
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);

    const std::vector<CallTrace> at_a = drain(a);
    const std::vector<CallTrace> at_b = drain(b);
    const std::vector<CallTrace> sent = burstOf(at_a, TraceKind::Member, 1);
    const std::vector<CallTrace> acks = burstOf(at_b, TraceKind::AckSent, 1);
    const std::size_t window = dataWindow(Band::Wide, kRung);
    CHECK(sent.size() == window && !acks.empty());
    if (sent.size() != window || acks.empty()) return;

    checkReads(burstOf(at_b, TraceKind::MemberRead, 1), window);
    checkAnswer(sent, burstOf(at_b, TraceKind::Accepted, 1), acks.front(),
                burstOf(at_a, TraceKind::Member, 2));
}

}  // namespace ultra::engine
