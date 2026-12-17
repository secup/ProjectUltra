#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/rx_event.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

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
    CHECK(writeRecords(out, records, 5));
    CHECK(rungHistogram(records) == "6=1 8=2");
    CHECK(out.str() ==
          "sample,station,event,rung,epoch,file_begin,file_end\n"
          "1,A,data_sent,8,0,,\n2,B,descriptor,8,0,,\n3,B,ack_sent,6,0,,\n"
          "4,A,ack_missed,,,,\n5,A,data_sent,8,0,,\n6,B,descriptor_lost,,,,\n"
          "7,A,ack_answered,,,,\n7,A,covered,,,0,3\n8,A,recut,6,1,,\n"
          "9,A,data_sent,6,1,,\n10,B,ack_sent,0,1,,\n11,A,covered,,,3,5\n");
    std::ostringstream short_file;
    CHECK(!writeRecords(short_file, records, 4));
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
    CHECK(writeRecords(out, records, 5));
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

// S5a's provisional policy (calls.hpp): one the station accepts, its cost one member's airtime
// on every wideband rung, and the same for every direction.
ULTRA_TEST(theProvisionalPolicyIsOneMembersCostAndTheStationTakesIt) {
    const rate::OfdmRatePolicy policy = provisionalOfdmPolicy();
    engine::StationSettings settings = stationSettings("N0CALL", {}, 1);
    settings.ofdm_rate = policy;
    CHECK(engine::validStationSettings(settings));
    for (const RungCode rung : phy::kOfdmDataRungs) {
        const double member_s = secondsFromSamples(engine::fullBurstSamples(rung)) /
                                static_cast<double>(engine::dataWindow(rung));
        CHECK(std::abs(member_s - policy.cost.up_s) < 1e-9);
    }
    CHECK(policy.cost.down_s == policy.cost.up_s && policy.cost.retry_up_s == policy.cost.up_s);
    CHECK(policy.cost.up_s > 1.0 && policy.cost.up_s < 2.0 && policy.horizon_s == 60.0);
    CHECK(std::ranges::all_of(policy.bound, [](double b) { return b == 0.0; }));
}

namespace {

// Burst `burst`, settled at sample 100 * burst at `rung` (its descriptor's), else at `read` (the
// rung its members were read at), after delivering `bytes` of the file.
void settle(std::vector<engine::CallTrace>& trace, std::uint32_t burst, std::uint8_t rung,
            std::uint32_t bytes, std::uint8_t read = 0) {
    engine::CallTrace covered{};
    covered.kind = engine::TraceKind::Covered;
    covered.rx_burst = burst;
    covered.length = bytes;
    trace.push_back(covered);
    engine::CallTrace settled{};
    settled.kind = engine::TraceKind::Settled;
    settled.at = SampleTime{100} * burst;
    settled.rx_burst = burst;
    settled.rung = rung == 0 ? kNoRung : RungCode{rung};
    settled.read_rung = read == 0 ? kNoRung : RungCode{read};
    trace.push_back(settled);
}

}  // namespace

// Rung 4 serves 1 byte a sample. 4 4 | 5 (0.5) | 4 | 5 (0) | 4 4 | 6 (3) | 5: two climbs to 5 serve
// less than the 4s they left and drop (the second a repeat); the climb to 6 serves more, so its
// drop is no failed climb.
ULTRA_TEST(aClimbFailsWhenItServesLessThanTheRungItLeft) {
    std::vector<engine::CallTrace> trace;
    const std::array<std::pair<std::uint8_t, std::uint32_t>, 9> bursts{
        {{4, 100}, {4, 100}, {5, 50}, {4, 100}, {5, 0}, {4, 100}, {4, 100}, {6, 300}, {5, 100}}};
    for (std::uint32_t b = 0; b < bursts.size(); ++b)
        settle(trace, b, bursts.at(b).first, bursts.at(b).second);
    const Climbs climbs = climbsOf(trace);
    CHECK(climbs.climbs == 3 && climbs.failed == 2 && climbs.repeated == 1 && climbs.drops == 3);
    CHECK(climbs.path == "4x2 5x1 4x1 5x1 4x2 6x1 5x1");
}

// A lost descriptor's burst counts at the rung its members were read at; one read at no rung is
// left out, and a climb the call ends on has not failed.
ULTRA_TEST(aBurstOfNoKnownRungIsLeftOut) {
    std::vector<engine::CallTrace> trace;
    settle(trace, 0, 4, 100);
    settle(trace, 1, 0, 0, 5);
    settle(trace, 2, 0, 0);
    settle(trace, 3, 5, 0);
    const Climbs climbs = climbsOf(trace);
    CHECK(climbs.climbs == 1 && climbs.failed == 0 && climbs.repeated == 0 && climbs.drops == 0);
    CHECK(climbs.path == "4x1 5x2");
    CHECK(climbsOf({}).path.empty());
}

}  // namespace ultra::sweep
