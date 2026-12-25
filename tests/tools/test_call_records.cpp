#include <algorithm>
#include <cmath>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/rx_event.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

ULTRA_TEST(thePickAndTheFirstTransmissionAreIndependentCallerObservations) {
    using Kind = engine::StationEventKind;
    engine::StationEvent events[4]{};
    events[0].kind = Kind::FrameSent;  // the Connect, no DATA
    events[1].kind = Kind::Connected;
    events[1].data_rung = RungCode{5};
    events[2].kind = Kind::FrameSent;
    events[2].data_frames = 2;
    events[2].data_rung = RungCode{4};  // even a disagreement must survive
    events[3] = events[2];
    events[3].data_rung = RungCode{3};
    const auto lost = callStart(kNoRung, std::span(events).first(1), {});
    CHECK(lost.picked_rung == kNoRung && lost.first_sent_rung == kNoRung);
    const auto waiting = callStart(kNoRung, std::span(events).first(2), {});
    CHECK(waiting.picked_rung == RungCode{5} && waiting.first_sent_rung == kNoRung);
    const auto picked = callStart(kNoRung, events, {});
    CHECK(picked.picked_rung == RungCode{5} && picked.first_sent_rung == RungCode{4});
    const auto fixed = callStart(RungCode{4}, events, {});
    CHECK(fixed.picked_rung == kNoRung && fixed.first_sent_rung == RungCode{4});
}

// calls.csv's later_short_bursts: the caller's DATA key-downs behind the short chirp, after its
// first (named by the handshake), from its call trace; no other record counts.
ULTRA_TEST(laterShortBurstsCountsTheShortKeyDownsAfterTheFirst) {
    using engine::TraceKind;
    using sync::ChirpLength;
    const auto row = [](TraceKind kind, ChirpLength chirp) {
        engine::CallTrace trace{};
        trace.kind = kind;
        trace.chirp = chirp;
        return trace;
    };
    const std::vector<engine::CallTrace> trace{
        row(TraceKind::DataKeyDown, ChirpLength::Short),     // the first: not counted
        row(TraceKind::AckDisposition, ChirpLength::Short),  // not a key-down
        row(TraceKind::DataKeyDown, ChirpLength::Full),
        row(TraceKind::DataKeyDown, ChirpLength::Short),
        row(TraceKind::DataKeyDown, ChirpLength::Short)};
    CHECK(callStart(kNoRung, {}, trace).later_short_bursts == 2);
    CHECK(callStart(kNoRung, {}, std::span(trace).first(1)).later_short_bursts == 0);
    CHECK(callStart(kNoRung, {}, {}).later_short_bursts == 0);
}

ULTRA_TEST(theTraceKeepsLostTurnsAndUniqueByteTimes) {
    constexpr std::size_t kHeader = link::kFileHeaderBytes;
    const Record records[]{{1, 'A', Observation::DataSent, {8}, 0},
                           {2, 'B', Observation::Descriptor, {8}, 0},
                           {3, 'B', Observation::AckSent, {6}, 0},
                           {4, 'A', Observation::Missed},
                           {5, 'A', Observation::DataSent, {8}, 0},
                           {6, 'B', Observation::LostDescriptor},
                           {7, 'A', Observation::Answered},
                           {7, 'A', Observation::Covered, {}, -1, 0, kHeader + 3},
                           {8, 'A', Observation::Recut, {6}, 1},
                           {9, 'A', Observation::DataSent, {6}, 1},
                           {10, 'B', Observation::AckSent, {}, 1},
                           {11, 'A', Observation::Covered, {}, -1, kHeader, 5},
                           {12, 'A', Observation::Covered, {}, -1, kHeader, 5}};
    std::ostringstream out;
    CHECK(writeRecords(out, records, rawStream(5)));
    CHECK(rungHistogram(records) == "6=1 8=2");
    CHECK(out.str() ==
          "sample,station,event,rung,epoch,file_begin,file_end\n"
          "1,A,data_sent,8,0,,\n2,B,descriptor,8,0,,\n3,B,ack_sent,6,0,,\n"
          "4,A,ack_missed,,,,\n5,A,data_sent,8,0,,\n6,B,descriptor_lost,,,,\n"
          "7,A,ack_answered,,,,\n7,A,covered,,,0,3\n8,A,recut,6,1,,\n"
          "9,A,data_sent,6,1,,\n10,B,ack_sent,0,1,,\n11,A,covered,,,3,5\n");
    std::ostringstream short_file;
    CHECK(!writeRecords(short_file, records, rawStream(4)));
}

ULTRA_TEST(theTraceCountsDataKeyDownsAndKeepsTheTwoRungsIndependent) {
    using Kind = engine::StationEventKind;
    engine::StationEvent event{};
    event.kind = Kind::Connected;
    event.data_rung = RungCode{4};
    const auto setup = observe(event, 'A');
    event.kind = Kind::FrameSent;
    event.at = 1;
    event.data_rung = kNoRung;
    const auto control = observe(event, 'A');
    event.at = 2;
    event.data_frames = 3;
    event.data_rung = RungCode{5};
    const auto burst = observe(event, 'A');
    event.kind = Kind::FrameHeard;
    event.data_frames = 0;
    event.at = 3;
    event.frame_kind = rx::RxEventKind::DescriptorDecoded;
    event.data_rung = RungCode{6};
    const auto descriptor = observe(event, 'B');
    event.at = 4;
    event.frame_kind = rx::RxEventKind::DescriptorLost;
    event.data_rung = kNoRung;
    const Record records[]{setup, control, burst, descriptor, observe(event, 'B')};
    CHECK(rungHistogram(records) == "5=1");
    std::ostringstream out;
    CHECK(writeRecords(out, records, rawStream(5)));
    CHECK(out.str() ==
          "sample,station,event,rung,epoch,file_begin,file_end\n"
          "0,A,connected,,,,\n1,A,sent,,,,\n2,A,data_sent,5,,,\n"
          "3,B,descriptor,6,,,\n4,B,descriptor_lost,,,,\n");

    // One burst of unknown rate invalidates the whole count, even after a known one.
    event.kind = Kind::FrameSent;
    event.data_frames = 1;
    const Record incomplete[]{burst, observe(event, 'A')};
    CHECK(rungHistogram(incomplete).empty());
}

ULTRA_TEST(theStationVerdictDoesNotInventAMissingRung) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::AckHeard;
    event.frame_kind = rx::RxEventKind::FrameFailed;
    CHECK(observe(event, 'A').kind == Observation::Late);
    event.evidence.start = 90;
    CHECK(observe(event, 'A').kind == Observation::Missed);
    event.frame_kind = rx::RxEventKind::FrameDecoded;
    CHECK(observe(event, 'A').kind == Observation::Rejected);
    event.ack_answered = true;
    CHECK(observe(event, 'A').kind == Observation::Answered);
    event.kind = engine::StationEventKind::FrameHeard;
    event.frame_kind = rx::RxEventKind::DescriptorLost;
    const auto lost = observe(event, 'B');
    CHECK(lost.kind == Observation::LostDescriptor && lost.epoch == -1 && lost.rung == kNoRung);
    const Record frames[]{lost, {90, 'A', Observation::Sent}};
    CHECK(rungHistogram(frames).empty());
}

// S5a's provisional policy (data_geometry.hpp): one the station accepts, its cost one member's
// airtime (a full burst's airtime divided by its window) on every OFDM rung and in every direction.
ULTRA_TEST(theProvisionalPolicyIsOneMembersCostAndTheStationTakesIt) {
    for (const Band band : kBands) {
        const rate::OfdmRatePolicy policy = engine::ofdmRatePolicy(band);
        engine::StationSettings settings = stationSettings("N0CALL", {}, 1);
        settings.band = band;
        settings.ofdm_rate = policy;
        CHECK(engine::validStationSettings(settings));
        for (const RungCode rung : kOfdmRungCodes) {
            const double member_s = secondsFromSamples(engine::fullBurstSamples(band, rung)) /
                                    static_cast<double>(engine::dataWindow(band, rung));
            CHECK(std::abs(member_s - policy.cost.up_s) < 1e-9);
        }
        CHECK(policy.cost.down_s == policy.cost.up_s && policy.cost.retry_up_s == policy.cost.up_s);
        const auto [least, most] = band == Band::Wide ? std::pair{1.0, 2.0} : std::pair{8.0, 9.0};
        CHECK(policy.cost.up_s > least && policy.cost.up_s < most && policy.horizon_s == 60.0);
        CHECK(std::ranges::all_of(policy.bound, [](double b) { return b == 0.0; }));
    }
}

namespace {

// Stream bytes [offset, offset + length) delivered while burst `burst` was received.
void cover(std::vector<engine::CallTrace>& trace, std::uint32_t burst, std::uint32_t offset,
           std::uint32_t length) {
    engine::CallTrace covered{};
    covered.kind = engine::TraceKind::Covered;
    covered.rx_burst = burst;
    covered.offset = offset;
    covered.length = length;
    trace.push_back(covered);
}

// Burst `burst`, settled at sample 100 * burst at `rung` (its descriptor's), else at `read` (the
// rung its members were read at).
void settle(std::vector<engine::CallTrace>& trace, std::uint32_t burst, std::uint8_t rung,
            std::uint8_t read = 0) {
    engine::CallTrace settled{};
    settled.kind = engine::TraceKind::Settled;
    settled.at = SampleTime{100} * burst;
    settled.rx_burst = burst;
    settled.rung = rung == 0 ? kNoRung : RungCode{rung};
    settled.read_rung = read == 0 ? kNoRung : RungCode{read};
    trace.push_back(settled);
}

struct Burst {
    std::uint8_t rung;
    std::uint32_t bytes;  // new file bytes, delivered in stream order after the header
};

std::vector<engine::CallTrace> traceOf(std::span<const Burst> bursts) {
    std::vector<engine::CallTrace> trace;
    std::uint32_t next = 0;
    for (std::uint32_t b = 0; b < bursts.size(); ++b) {
        const std::uint32_t header =
            next == 0 ? static_cast<std::uint32_t>(link::kFileHeaderBytes) : 0;
        if (bursts[b].bytes > 0) {
            cover(trace, b, next, header + bursts[b].bytes);
            next += header + bursts[b].bytes;
        }
        settle(trace, b, bursts[b].rung);
    }
    return trace;
}

}  // namespace

// Rung 4 serves 1 byte a sample. 4 4 | 5 (0.5) | 4 | 5 (0) | 4 4 | 6 (3) | 5: two climbs to 5 serve
// less than the 4s they left and drop (the second a repeat); the climb to 6 serves more, so its
// drop is no failed climb.
ULTRA_TEST(aClimbFailsWhenItServesLessThanTheRungItLeft) {
    const Burst bursts[]{{4, 100}, {4, 100}, {5, 50},  {4, 100}, {5, 0},
                         {4, 100}, {4, 100}, {6, 300}, {5, 100}};
    const auto climbs = climbsOf(traceOf(bursts), rawStream(950));
    CHECK(climbs.has_value());
    if (!climbs) return;
    CHECK(climbs->climbs == 3 && climbs->judged == 3 && climbs->failed == 2 &&
          climbs->repeated == 1 && climbs->drops == 3);
    // Short of 1 byte a sample: 0.5 over the first 5's 100 samples, 1 over the second's.
    CHECK(climbs->failed_cost == 150.0 && climbs->repeat_cost == 100.0);
    CHECK(climbs->path == "4x2 5x1 4x1 5x1 4x2 6x1 5x1");
}

ULTRA_TEST(aClimbExcludesTheCallsignAndCompressedItemHeader) {
    const std::vector<std::uint8_t> file(1024, 'x');
    for (const auto setup : {DataSetup::Full, DataSetup::Short}) {
        const auto stream = encodedLayout(file, setup);
        const auto body = static_cast<std::uint32_t>(stream.header_bytes + stream.callsignBytes());
        CHECK(stream.header_bytes > link::kFileHeaderBytes && stream.bytes() >= body + 5);
        std::vector<engine::CallTrace> trace;
        cover(trace, 0, 0, body + 4);
        settle(trace, 0, 4);
        cover(trace, 1, body + 2, 3);  // Two old bytes and one new byte.
        settle(trace, 1, 5);
        settle(trace, 2, 4);
        const auto result = climbsOf(trace, stream);
        CHECK(result && result->failed == 1 && result->failed_cost == 3);
    }
}

// A run serves file bytes, not stream bytes: the header is no file byte, and a range a re-cut
// repeats is new only past what was delivered.
ULTRA_TEST(aRunServesNewFileBytesOnly) {
    // 4: [0,108) is 100 file bytes; 5: [108,212) 104 new; 4: [212,312). 104 > 100: paid.
    std::vector<engine::CallTrace> header;
    cover(header, 0, 0, 108);
    settle(header, 0, 4);
    cover(header, 1, 108, 104);
    settle(header, 1, 5);
    cover(header, 2, 212, 100);
    settle(header, 2, 4);
    const auto paid = climbsOf(header, rawStream(400));
    CHECK(paid && paid->climbs == 1 && paid->failed == 0);
    // 4: [0,108); 5 after a re-cut: [0,128), 20 new; 4: [128,228). 20 < 100: failed.
    std::vector<engine::CallTrace> repeat;
    cover(repeat, 0, 0, 108);
    settle(repeat, 0, 4);
    cover(repeat, 1, 0, 128);
    settle(repeat, 1, 5);
    cover(repeat, 2, 128, 100);
    settle(repeat, 2, 4);
    const auto failed = climbsOf(repeat, rawStream(400));
    CHECK(failed && failed->climbs == 1 && failed->failed == 1);
    // A range past the file's stream is a fault.
    std::vector<engine::CallTrace> past;
    cover(past, 0, 0, 500);
    CHECK(!climbsOf(past, rawStream(400)));
}

// A lost descriptor's burst counts at the rung its members were read at; one read at no rung is
// left out, and a climb the call ends on has not failed.
ULTRA_TEST(aBurstOfNoKnownRungIsLeftOut) {
    std::vector<engine::CallTrace> trace;
    cover(trace, 0, 0, 108);
    settle(trace, 0, 4);
    settle(trace, 1, 0, 5);
    settle(trace, 2, 0);
    settle(trace, 3, 5);
    const auto climbs = climbsOf(trace, rawStream(100));
    CHECK(climbs && climbs->climbs == 1 && climbs->judged == 0 && climbs->failed == 0 &&
          climbs->repeated == 0 && climbs->drops == 0 && climbs->path == "4x1 5x2");
    const auto none = climbsOf({}, rawStream(100));
    CHECK(none && none->path.empty());
}

ULTRA_TEST(bothArmsAcceptTheSameFixedRobustStart) {
    for (const auto rung : kRobustRungCodes) {
        for (const bool commands : {false, true}) {
            Plan plan;
            const Options options{{"arm", commands ? "commands" : "hold"},
                                  {"rung", std::to_string(rung.value)},
                                  {"snr-db", "10"},
                                  {"out", "unused"}};
            CHECK(!configureCalls(plan, options));
            CHECK(!configureCells(plan, options));
            CHECK(!callCellsRefusal(plan.cells));
            CHECK(plan.cells.size() == 1);
            if (plan.cells.size() != 1) continue;
            const auto& cell = plan.cells.front();
            CHECK(cell.first_rung == rung && cell.wishes.empty());
            CHECK(cell.receiver_commands == commands);
            CHECK(cell.ofdm_rate.has_value() == commands);
            engine::StationEvent events[2]{};
            events[0].kind = engine::StationEventKind::Connected;
            events[0].data_rung = rung;
            const auto waiting = callStart(cell.first_rung, std::span(events).first(1), {});
            CHECK(waiting.picked_rung == kNoRung && waiting.first_sent_rung == kNoRung);
            events[1].kind = engine::StationEventKind::FrameSent;
            events[1].data_frames = 1;
            events[1].data_rung = rung;
            const auto sent = callStart(cell.first_rung, events, {});
            CHECK(sent.picked_rung == kNoRung && sent.first_sent_rung == rung);
        }
    }
}

// --rung auto leaves the first rung to the answerer's connect pick (kNoRung, as for a station left
// to it); 0 names no rung and is refused.
ULTRA_TEST(autoLeavesTheFirstRungToTheAnswerersPick) {
    Plan picked;
    CHECK(!configureCalls(picked, {{"arm", "commands"}, {"rung", "auto"}, {"out", "unused"}}));
    CHECK(picked.cell.first_rung == kNoRung);
    Plan zero;
    CHECK(
        configureCalls(zero, {{"arm", "commands"}, {"rung", "0"}, {"out", "unused"}}).has_value());
}

}  // namespace ultra::sweep
