#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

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

}  // namespace ultra::sweep
