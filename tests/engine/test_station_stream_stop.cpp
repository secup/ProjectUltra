// A burst the stream stopped, read by the real receiver (tx.md, Streaming is on, item 9): the
// members wholly on the air before the stop decode, the member the stop cut and every one after it
// are lost as a channel loses them (never decoded, never refused), nothing is accepted that A did
// not send in those slots, and B's ACK names exactly the members after the stop as holes.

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

// The records of `kind` of the call's first burst at either end (A's turn 1, B's rx_burst 1: both
// count from one).
std::vector<CallTrace> firstBurst(const std::vector<CallTrace>& records, TraceKind kind) {
    std::vector<CallTrace> out;
    std::copy_if(
        records.begin(), records.end(), std::back_inserter(out), [kind](const CallTrace& r) {
            return r.kind == kind && (kind == TraceKind::Member ? r.turn == 1 : r.rx_burst == 1);
        });
    return out;
}

// Whether `word` claims B holds wire seq `seq`: behind its next expected (cumulative), or a set bit
// of its mask ahead of it (wire::AckWord).
bool claims(const wire::AckWord& word, std::uint32_t seq) {
    const std::uint32_t ahead = (seq - word.group) & 63U;
    if (ahead == 0) return false;
    if (ahead < 16) return ((word.frame_mask >> ahead) & 1U) != 0;
    return true;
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
    const std::vector<CallTrace> sent = firstBurst(at_a, TraceKind::Member);
    const std::vector<CallTrace> reads = firstBurst(at_b, TraceKind::MemberRead);
    const std::vector<CallTrace> accepted = firstBurst(at_b, TraceKind::Accepted);
    const std::vector<CallTrace> acks = firstBurst(at_b, TraceKind::AckSent);
    const std::size_t window = dataWindow(Band::Wide, kRung);
    CHECK(sent.size() == window && !acks.empty() && acks.front().word_set);

    // The slots B decoded are the burst's first k, 0 < k < W; no member is refused.
    std::size_t decoded = 0;
    for (const CallTrace& r : reads) {
        CHECK(r.read != TraceRead::Refused);
        if (r.read == TraceRead::Decoded) CHECK(r.slot == decoded++);
    }
    CHECK(decoded > 0 && decoded < window);

    // What B accepted is A's seqs in those slots, each once; the ACK claims exactly them.
    std::set<std::uint32_t> held;
    for (const CallTrace& r : accepted)
        CHECK(held.insert(r.seq).second);
    std::set<std::uint32_t> expected;
    for (const CallTrace& m : sent)
        if (m.slot < decoded) expected.insert(m.seq);
    CHECK(held == expected);
    for (const CallTrace& m : sent)
        CHECK(claims(acks.front().word, m.seq) == (m.slot < decoded));
}

}  // namespace ultra::engine
