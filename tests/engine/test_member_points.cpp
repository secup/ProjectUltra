// The constellation a frontend takes (docs/design/engine.md, The constellation): what one member
// gives, and that a call is the same call whether or not anyone looks.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/member_points.hpp"
#include "engine/station_pair.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

struct Call {
    Station a;
    Station b;

    Call(RungCode rung, std::size_t bytes, bool looks)
        : a(ofdmSettingsFor("VE2ABC", 1, rung)), b(ofdmSettingsFor("W1AW", 2, rung)) {
        a.looks = looks;
        b.looks = looks;
        CHECK(a.core.sendFile(fileOf(bytes, 5)));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 300.0, 0.03) > 0.0);
        CHECK(b.saw(StationEventKind::FileReceived));
    }
};

bool sameReading(const StationEvent& x, const StationEvent& y) {
    const auto same = [](double p, double q) { return p == q || (std::isnan(p) && std::isnan(q)); };
    return x.at == y.at && x.frame_kind == y.frame_kind && x.modulation == y.modulation &&
           x.evidence.start == y.evidence.start && x.evidence.end == y.evidence.end &&
           same(x.evidence.cfo_hz, y.evidence.cfo_hz) &&
           same(x.evidence.carrier_snr_db, y.evidence.carrier_snr_db) &&
           same(x.evidence.bit_information, y.evidence.bit_information) &&
           same(x.evidence.data_evidence.hard_evm_db, y.evidence.data_evidence.hard_evm_db);
}

void checkSameStation(const Station& x, const Station& y) {
    CHECK(x.air == y.air);
    CHECK(x.events == y.events && x.times == y.times);
    CHECK(std::ranges::equal(x.frames_heard, y.frames_heard, sameReading));
}

}  // namespace

ULTRA_TEST(aCallIsTheSameWhetherOrNotAnyoneLooks) {
    const Call seen(RungCode{8}, 3000, true);
    const Call unseen(RungCode{8}, 3000, false);
    checkSameStation(seen.a, unseen.a);
    checkSameStation(seen.b, unseen.b);
    CHECK(unseen.b.constellations.empty());
    CHECK(seen.a.constellations.empty());  // A heard only control frames and ACK tones

    // One for each DATA member B read, with that member's own measurements.
    std::vector<StationEvent> members;
    for (const StationEvent& event : seen.b.frames_heard)
        if (event.evidence.data_evidence.carriers > 0 && event.data_rung == kNoRung &&
            event.frame_kind != rx::RxEventKind::DescriptorDecoded)
            members.push_back(event);
    CHECK(!members.empty());
    CHECK(members.size() == seen.b.constellations.size());
    for (std::size_t i = 0; i < std::min(members.size(), seen.b.constellations.size()); ++i) {
        const MemberPoints& points = seen.b.constellations[i];
        const rx::FrameEvidence& evidence = members[i].evidence;
        CHECK(points.end == evidence.end && points.modulation == members[i].modulation);
        CHECK(points.decoded == (members[i].frame_kind == rx::RxEventKind::FrameDecoded));
        CHECK(points.band == Band::Wide && points.samples > 0);
        CHECK(points.rung == rx::rungOfShape(members[i].modulation, members[i].code));
        CHECK(points.evm_db == -evidence.data_evidence.hard_evm_db);
        CHECK(points.count == phy::kOfdmMemberCells);
    }
}

ULTRA_TEST(robustFramesLeaveNoConstellation) {
    const Call call(RungCode{3}, 100, true);  // over before its receiver raises the speed
    CHECK(call.b.decoded > 0);
    CHECK(call.a.constellations.empty() && call.b.constellations.empty());
}

ULTRA_TEST(aMembersPointsAreItsCellsWithoutTheErasedOnes) {
    const RungCode rung{9};
    const rx::RobustShape shape = rx::dataShapeOf(*rungOfCode(rung));
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameFailed;
    event.modulation = shape.modulation;
    event.code = shape.code;
    event.evidence.band = Band::Narrow;
    event.evidence.end = 777;
    MemberPoints points;
    points.rung = RungCode{5};
    CHECK(!takePoints(event, points) && points.rung == RungCode{5});  // not read: nothing taken
    event.cells = {{.z = {2.0F, -4.0F}, .g = 4.0F}, {}, {.z = {-1.0F, 1.0F}, .g = 2.0F}};
    CHECK(takePoints(event, points) && event.cells.empty());
    CHECK(points.rung == rung && points.band == Band::Narrow && !points.decoded);
    CHECK(points.end == 777 && points.count == 2 && points.points().size() == 2);
    CHECK(points.cells[0].i == 0.5F && points.cells[0].q == -1.0F &&
          points.cells[0].noise == 0.25F);
    CHECK(points.cells[1].i == -0.5F && points.cells[1].q == 0.5F && points.cells[1].noise == 0.5F);
}

}  // namespace ultra::engine
