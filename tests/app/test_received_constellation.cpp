#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>

#include "app/received_constellation.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "made_member.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

engine::StationEvent robustFrame(SampleTime end) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::FrameHeard;
    event.frame_kind = rx::RxEventKind::FrameDecoded;
    event.modulation = Modulation::Spread;
    event.evidence.end = end;
    return event;
}

}  // namespace

ULTRA_TEST(everyModulationsIdealPointsLieInItsSquare) {
    for (const RungCode code : kOfdmRungCodes) {
        const Modulation modulation = rungOfCode(code)->modulation;
        ReceivedConstellation view;
        view.add(memberOf(modulation, -35.0, kMember), kMember);
        CHECK(view.latest() != nullptr && view.latest()->modulation == modulation);
        CHECK(view.ideal().points.size() == phy::constellationOf(modulation).points.size());
        double outermost = 0.0;
        for (const dsp::Complex point : view.ideal().points)
            outermost = std::max(
                {outermost, std::abs(double{point.real()}), std::abs(double{point.imag()})});
        CHECK(outermost < 0.95 * view.reach() && outermost > 0.3 * view.reach());
    }
}

// Four members one after the other, then none: each comes up and fades with no jump, the newer the
// brighter, and those that cannot be seen any more are let go.
ULTRA_TEST(membersComeUpAndFadeWithTheirAge) {
    ReceivedConstellation view;
    constexpr SampleTime kLook = samplesFromMs(40);
    SampleTime now = 0;
    std::map<std::uint64_t, double> before;
    const auto look = [&] {
        now += kLook;
        view.advance(now);
        double older = 0.0;
        for (const ReceivedConstellation::Member& member : view.members()) {
            const double strength = view.strength(member);
            CHECK(std::abs(strength - before[member.number]) < 0.2);
            CHECK(view.risen(member) ? strength > older : strength <= 1.0);
            CHECK_NEAR(view.ageSeconds(member), secondsFromSamples(now - member.received.end),
                       1e-9);
            before[member.number] = older = strength;
        }
    };
    for (int member = 1; member <= 4; ++member) {
        while (now < member * kMember)
            look();
        view.add(memberOf(Modulation::Qam16, -25.0, member * kMember), now);
        CHECK(view.members().size() == static_cast<std::size_t>(member));
    }
    while (now < 5 * kMember)
        look();
    CHECK(view.strength(view.members().back()) > 0.5);
    CHECK(view.latest() != nullptr && view.latest()->end == 4 * kMember);
    while (2 * now < 27 * kMember)
        look();
    CHECK(view.members().size() == 2);  // e in two lengths: none is left after 5.5 e's
    while (now < 16 * kMember)
        look();
    CHECK(view.latest() == nullptr && before.size() == 4);
}

ULTRA_TEST(anotherModulationStartsAfresh) {
    ReceivedConstellation view;
    view.add(memberOf(Modulation::Qpsk, -25.0, kMember), kMember);
    view.add(memberOf(Modulation::Psk8, -25.0, 2 * kMember), 2 * kMember);
    CHECK(view.members().size() == 1 && view.latest()->modulation == Modulation::Psk8);
    CHECK(view.ideal().points.size() == 8);
}

ULTRA_TEST(aRobustFrameEndsTheConstellation) {
    ReceivedConstellation view;
    view.heard(robustFrame(kMember / 2));
    view.add(memberOf(Modulation::Psk8, -25.0, kMember), kMember);
    view.heard(robustFrame(kMember / 2));  // reported late, but older
    CHECK(view.latest() != nullptr);
    view.heard(robustFrame(3 * kMember));
    view.advance(3 * kMember);
    CHECK(view.latest() == nullptr);
    view.add(memberOf(Modulation::Psk8, -25.0, 2 * kMember), 3 * kMember);
    CHECK(view.latest() == nullptr);  // a member read late, from before the robust frame
}

// A whole call: the answering station shows each speed's constellation while the file comes, its
// error near the air's noise, and none once the call has ended on its robust frames.
ULTRA_TEST(aCallShowsTheConstellationItsFileComesOn) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendFile("W1AW", "big.bin", incompressible(12'000), error));
    CHECK(on.a.call("W1AW", error));
    std::set<Modulation> shown;
    double evm_db = 0.0;
    const auto look = [&] {
        const engine::MemberPoints* points = on.b.constellation().latest();
        if (points == nullptr) return;
        shown.insert(points->modulation);
        evm_db = points->evm_db;
    };
    const bool received = on.runUntil(300.0, [&] {
        look();
        return on.b.log().entries().size() == 1;
    });
    std::printf("shown on %zu modulations, the last at an EVM of %.1f dB\n", shown.size(), evm_db);
    CHECK(received && !shown.empty() && !shown.contains(Modulation::Spread));
    CHECK(evm_db < -12.0 && evm_db > -30.0);
    CHECK(on.runUntilIdle(300.0));
    const bool none =
        on.a.constellation().latest() == nullptr && on.b.constellation().latest() == nullptr;
    CHECK(none);
}

}  // namespace ultra::app
