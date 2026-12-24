#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

#include "app/received_constellation.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "sim/random.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

constexpr std::size_t kSide = ReceivedConstellation::kSide;
constexpr SampleTime kMember = 60'000;
constexpr SampleTime kRisen = samplesFromMs(300);

// A member of `modulation` that ended at `end`, its ideal points in turn under noise `noise_db`
// from their power.
engine::MemberPoints memberOf(Modulation modulation, double noise_db, SampleTime end) {
    const phy::Constellation ideal = phy::constellationOf(modulation);
    engine::MemberPoints member;
    member.modulation = modulation;
    member.decoded = true;
    member.end = end;
    member.samples = kMember;
    member.count = member.cells.size();
    sim::Random random(5);
    const double power = powerRatioFromDb(noise_db);
    for (std::size_t i = 0; i < member.count; ++i) {
        const dsp::Complex point = ideal.points[i % ideal.points.size()] +
                                   dsp::Complex(std::sqrt(power) * random.complexGaussian());
        member.cells[i] = {
            .i = point.real(), .q = point.imag(), .noise = static_cast<float>(power)};
    }
    return member;
}

double sumOf(const ReceivedConstellation& view) {
    double sum = 0.0;
    for (const float value : view.density())
        sum += static_cast<double>(value);
    return sum;
}

float peakOf(const ReceivedConstellation& view) {
    return *std::ranges::max_element(view.density());
}

engine::StationEvent robustFrame(SampleTime end) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::FrameHeard;
    event.frame_kind = rx::RxEventKind::FrameDecoded;
    event.modulation = Modulation::Spread;
    event.evidence.end = end;
    return event;
}

// The largest step between two cells side by side.
float roughness(const ReceivedConstellation& view) {
    const std::span<const float> cells = view.density();
    float step = 0.0F;
    for (std::size_t i = 0; i + kSide < cells.size(); ++i) {
        step = std::max(step, std::abs(cells[i + kSide] - cells[i]));
        if (i % kSide + 1 < kSide) step = std::max(step, std::abs(cells[i + 1] - cells[i]));
    }
    return step;
}

}  // namespace

ULTRA_TEST(everyModulationsDensityStandsOnItsIdealPoints) {
    for (const RungCode code : kOfdmRungCodes) {
        const Modulation modulation = rungOfCode(code)->modulation;
        ReceivedConstellation view;
        view.add(memberOf(modulation, -35.0, kMember), kMember);
        view.advance(kMember + kRisen);
        CHECK(view.latest() != nullptr && view.latest()->modulation == modulation);
        const std::span<const float> cells = view.density();
        CHECK(cells.size() == kSide * kSide);
        double near = 0.0;
        for (const dsp::Complex point : view.ideal().points) {
            const auto cell_of = [&](double value) {
                return static_cast<std::size_t>((value / view.reach() + 1.0) * 0.5 *
                                                static_cast<double>(kSide));
            };
            const std::size_t column = cell_of(double{point.real()});
            const std::size_t row = cell_of(-double{point.imag()});
            CHECK(row >= 8 && column >= 8 && row + 8 < kSide && column + 8 < kSide);
            for (std::size_t r = row - 8; r <= row + 8; ++r)
                for (std::size_t c = column - 8; c <= column + 8; ++c)
                    near += static_cast<double>(cells[r * kSide + c]);
        }
        CHECK(near > 0.99 * sumOf(view));
        // The sharpest dot still spans several cells: linear filtering has no edge to show.
        CHECK(roughness(view) < 0.5F && peakOf(view) > 0.5F && peakOf(view) <= 1.0F);
    }
}

ULTRA_TEST(aNoisierMembersDensityIsWiderAndStillSmooth) {
    double last = 0.0;
    for (const double noise_db : {-30.0, -20.0, -12.0}) {
        ReceivedConstellation view;
        view.add(memberOf(Modulation::Qpsk, noise_db, kMember), kMember);
        view.advance(kMember + kRisen);
        CHECK(sumOf(view) > 1.5 * last);
        CHECK(roughness(view) < 0.5F);
        last = sumOf(view);
    }
}

ULTRA_TEST(membersFlowIntoOneAnotherAndThenFade) {
    ReceivedConstellation view;
    constexpr SampleTime kLook = samplesFromMs(40);
    SampleTime now = 0;
    float before = 0.0F;
    float step = 0.0F;
    const auto look = [&] {
        now += kLook;
        view.advance(now);
        step = std::max(step, std::abs(peakOf(view) - before));
        before = peakOf(view);
    };
    for (int member = 1; member <= 4; ++member) {
        while (now < member * kMember)
            look();
        view.add(memberOf(Modulation::Qam16, -25.0, member * kMember), now);
    }
    while (now < 5 * kMember)
        look();
    CHECK(peakOf(view) > 0.5F);
    CHECK(step < 0.25F);  // a quarter of a second up, never at once
    const engine::MemberPoints* last = view.latest();
    CHECK(last != nullptr && last->end == 4 * kMember && last->points().size() == last->count);
    while (now < 20 * kMember)
        look();
    CHECK(step < 0.25F);
    CHECK(view.latest() == nullptr && peakOf(view) == 0.0F);
}

ULTRA_TEST(aRobustFrameEndsTheConstellation) {
    ReceivedConstellation view;
    view.heard(robustFrame(kMember / 2));
    view.add(memberOf(Modulation::Psk8, -25.0, kMember), kMember);
    view.heard(robustFrame(kMember / 2));  // reported late, but older
    CHECK(view.latest() != nullptr);
    view.heard(robustFrame(3 * kMember));
    view.advance(3 * kMember);
    CHECK(view.latest() == nullptr && peakOf(view) == 0.0F);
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
