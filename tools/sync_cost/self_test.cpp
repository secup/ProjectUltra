#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>
#include <utility>

#include "sync_cost/noise.hpp"
#include "sync_cost/report.hpp"
#include "sync_cost/statistics.hpp"
#include "sync_cost/trial.hpp"
#include "wire/info_block.hpp"

namespace ultra::synccost {

namespace {

void check(bool passed, const char* message) {
    if (!passed) throw std::runtime_error(message);
}

// Every seed's success curve moves exactly one dB. Resampling independently across
// arms or SNRs breaks that identity. Odd counts exclude a flat half-success block.
void pairedShift() {
    std::vector<Point> sweep;
    for (int level = 0; level <= 4; ++level) {
        Point point{static_cast<double>(level), {}};
        for (int seed = 1; seed <= 3; ++seed)
            point.seeds.push_back({level > seed, level >= seed});
        sweep.push_back(std::move(point));
    }
    const Estimate shifted = estimate(sweep);
    check(shifted.acquired_fer && std::abs(shifted.low_fer_snr.low - 2.7) < 1e-12 &&
              std::abs(shifted.acquired_fer->high - 13.0 / 30.0) < 1e-12,
          "the handed 10% point is evaluated on both fitted curves");
    check(shifted.acquired.low == 2.5 && shifted.handed.high == 1.5 && shifted.shift.low == 1.0 &&
              shifted.shift.high == 1.0 && shifted.upper95 == 1.0 && shifted.unbracketed == 0,
          "one dB paired shift");
    for (Point& point : sweep)
        for (Pair& pair : point.seeds)
            pair.handed = pair.acquired;
    const Estimate same = estimate(sweep);
    check(same.shift.low == 0.0 && same.shift.high == 0.0 && same.upper95 == 0.0,
          "identical histories have zero shift");
}

// Two of three seeds decode at the upper endpoint. A bootstrap sample has at most
// one success there with probability (1 + 6) / 27, well over the upper 5% tail.
void censoredTail() {
    std::vector<Point> sweep{{0.0, std::vector<Pair>(3)},
                             {2.0, {{true, true}, {true, true}, {false, true}}}};
    const Estimate tail = estimate(sweep);
    check(tail.shift.high == 0.5 && tail.unbracketed > kResamples / 20 &&
              std::isinf(tail.upper95) && tail.upper95 > 0.0,
          "a censored upper tail prevents a pass");
    for (Pair& pair : sweep.back().seeds)
        std::swap(pair.acquired, pair.handed);
    const Estimate reversed = estimate(sweep);
    check(reversed.shift.low == -0.5 && reversed.unbracketed == tail.unbracketed &&
              reversed.upper95 == 0.0,
          "a censored lower tail retains its finite upper bound");
}

void plateau() {
    const std::vector<Point> sweep{
        {0.0, std::vector<Pair>(4)},
        {1.0, {{true, false}, {true, false}, {true, false}, {false, false}}},
        {2.0, {{true, true}, {false, true}, {false, true}, {false, true}}},
        {3.0, std::vector<Pair>(4, {true, true})}};
    const Estimate flat = estimate(sweep);
    check(flat.acquired.low == 1.0 && flat.acquired.high == 2.0 && flat.shift.low == -0.5 &&
              flat.shift.high == 0.5,
          "pooling a reversal retains the whole plateau");
    const Estimate single = estimate(std::span(sweep).first(1));
    check(std::isinf(single.shift.low) && single.shift.low < 0.0 && std::isinf(single.upper95) &&
              single.unbracketed == kResamples,
          "one SNR cannot establish a crossing");
}

void eventClasses() {
    const Lock placed{{}, sync::ChirpOrder::UpDown};
    const Truth truth{placed, {}, 96.0, 28804.0, 4.0};
    std::vector<Lock> locks(5, placed);
    locks[0].order = sync::ChirpOrder::DownUp;
    locks[1].origin.first = -truth.spacing - truth.cp - 8.0;
    locks[1].origin.chirp_cfo_hz = -33.0;
    locks[2].origin.first = truth.spacing + truth.cp - 8.0;
    locks[2].origin.chirp_cfo_hz = 43.0;
    locks[3].origin.first = locks[2].origin.first + 1.0;
    locks[3].origin.chirp_cfo_hz = 38.0;
    Events counts;
    counts.add(extras(truth, locks));
    check(counts.total() == 4 && counts.companions == 3 && counts.other == 1 &&
              counts.wrong_order_in_cp == 1 && counts.reversed == 1 && counts.early == 1 &&
              counts.late == 1 && counts.offset == 2,
          "count both spacing boundaries on the receive clock, tag only companions");
    const Events only = extras(truth, std::span(locks).first(1));
    check(only.wrong_order_in_cp == 1 && only.total() == 0,
          "a lone reversed detection inside the CP is associated");
    counts.add(extras(truth, std::span(locks).subspan(1, 3)));
    check(counts.total() == 7 && counts.companions == 5 && counts.other == 2 &&
              counts.reversed == 1 && counts.early == 2 && counts.late == 2 && counts.offset == 4,
          "without an associated event every detection is extra");
}

// The 200 paired step responses split equally on each threshold. A coarse grid
// can miss both steps completely and yield a spurious zero bootstrap width.
Estimate steps(std::initializer_list<double> levels, double acquired, double handed) {
    std::vector<Point> sweep;
    for (const double db : levels) {
        Point point{db, {}};
        for (int seed = 0; seed < 200; ++seed) {
            const auto decoded = [&](double x) { return db > x || (db == x && seed < 100); };
            point.seeds.push_back({decoded(acquired), decoded(handed)});
        }
        sweep.push_back(std::move(point));
    }
    return estimate(sweep);
}

// Identical observations at 20, 25 and 30 dB can hide a 1.9 dB plateau.
// The same first hundred seeds decode at 25 dB in both arms.
void hiddenPlateau() {
    const auto coarse = steps({20, 25, 30}, 25, 25);
    check(coarse.shift.high == 0.0 && coarse.upper95 == 0.0 && coarse.acquired_grid.low == 20 &&
              coarse.acquired_grid.high == 30 && verdict(coarse, "good", 200) == Verdict::Refine,
          "an exact half-success observation still needs strict neighbours");
    std::vector<Point> sweep;
    for (const double db : {20.0, 24.9, 25.0, 25.1, 26.9, 27.0, 30.0}) {
        Point point{db, {}};
        for (int seed = 0; seed < 200; ++seed) {
            const bool early = seed < 100 && db >= 25.0;
            point.seeds.push_back({early || db >= 27.0, early || db >= 25.1});
        }
        sweep.push_back(std::move(point));
    }
    const auto expanded = estimate(sweep);
    check(expanded.acquired.low == 25 && expanded.acquired.high == 26.9 &&
              expanded.acquired_grid.low == 24.9 && expanded.acquired_grid.high == 27 &&
              expanded.handed_grid.low == 24.9 && expanded.handed_grid.high == 25.1 &&
              verdict(expanded, "good", 200) == Verdict::Refine,
          "the revealed plateau straddles the budget");
    const auto edge = steps({25, 26}, 25, 25);
    check(std::isinf(edge.handed_grid.low) && edge.handed_grid.low < 0.0 &&
              verdict(edge, "good", 200) == Verdict::Refine,
          "an endpoint hit has an open bracket");
}

void gridResolution() {
    const auto coarse = steps({20, 30}, 26, 23);
    check(coarse.upper95 == 0.0 && coarse.budget_bounds.low == -10.0 &&
              coarse.budget_bounds.high == 10.0 && verdict(coarse, "good", 200) == Verdict::Refine,
          "saturation cannot certify a zero shift");
    const auto one = steps({20, 22.9, 23, 23.1, 30}, 26, 23);
    check(one.handed_grid.low == 22.9 && one.handed_grid.high == 23.1 &&
              one.acquired_grid.low == 23.1 && one.acquired_grid.high == 30 &&
              verdict(one, "moderate", 200) == Verdict::Refine,
          "one resolved arm is insufficient");
    const auto separated = steps({22.875, 23, 23.125, 25.875, 26, 26.125}, 26, 23);
    check(separated.shift.low == 3.0 && separated.shift.high == 3.0 &&
              separated.budget_bounds.low == separated.lower95 - 0.25 &&
              separated.budget_bounds.high == separated.upper95 + 0.25 &&
              verdict(separated, "good", 200) == Verdict::Fail,
          "retain strict neighbours without doubling a three dB shift");
    const auto same = steps({22.9, 23, 23.1}, 23, 23);
    check(std::abs(same.budget_bounds.low - same.lower95 + 0.2) < 1e-12 &&
              std::abs(same.budget_bounds.high - same.upper95 - 0.2) < 1e-12 &&
              same.upper95 == 0.0 && verdict(same, "moderate", 200) == Verdict::Pass &&
              verdict(same, "good", 199) == Verdict::ReportOnly &&
              verdict(same, "awgn", 200) == Verdict::ReportOnly,
          "identical resolved arms pass only under the specified conditions");
    check(verdict(same, "poor", 199) == Verdict::ReportOnly &&
              verdict(same, "poor", 200) == Verdict::Pass &&
              verdict(separated, "poor", 200) == Verdict::Fail &&
              verdict(coarse, "poor", 200) == Verdict::Refine,
          "the design-delay channel uses the same sample count and shift budget");
    const auto fine = steps({22.95, 23.05}, 23, 23);
    check(std::abs(fine.budget_bounds.high - fine.upper95 - 0.1) < 1e-12 &&
              verdict(fine, "good", 200) == Verdict::Pass,
          "two half-step uncertainties add one grid spacing");
}

void windowPolicy() {
    for (const double ratio : {1.0, 1.0002}) {
        for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
            const auto origin = originOf(g, 0.0, ratio, 7.3);
            if (!origin.advance) throw std::logic_error("both arms must specify the FFT advance");
            const phy::OfdmGridRead grid{.first = origin.first,
                                         .stride = origin.stride,
                                         .cfo_hz = origin.chirp_cfo_hz,
                                         .backoff = *origin.advance};
            const double expected = g == phy::kWideOfdm ? 104.0 : 144.0;
            check(phy::OfdmFrontEnd(g).windowStart(grid, 0) == expected,
                  "the acquired and handed clocks share the first FFT sample");
        }
    }
}

void scoring() {
    const auto key = checkKey();
    std::vector<std::uint8_t> content(wire::kHeadBytes);
    std::vector<std::uint8_t> sent(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, sent);
    const auto& g = phy::kWideOfdm;
    const Lock correct{{}, sync::ChirpOrder::UpDown};
    const Truth truth{correct, sent, static_cast<double>(g.cp_samples), 28800.0, 0.0};
    std::vector<Lock> locks{correct};
    check(score(truth, {}, {}).result == Result::Miss, "no lock");
    locks[0].origin.first += truth.cp;
    check(score(truth, locks, {}).result == Result::DecodeFailure, "at CP");
    locks[0].origin.first += 1.0;
    locks.push_back(correct);
    check(score(truth, locks, {}).result == Result::WrongLock && extras(truth, locks).total() == 1,
          "the strongest lock wins even outside the CP, with an extra event");
    locks[0] = correct;
    locks[0].order = sync::ChirpOrder::DownUp;
    check(score(truth, locks, {}).result == Result::WrongLock, "wrong order on refusal");
    rx::OfdmDecision decision;
    decision.accepted = 0;
    decision.info = sent;
    decision.decode = rx::OfdmDecode::Alternate;
    decision.fec_attempts = 2;
    const Arm right = score(truth, locks, decision);
    check(right.result == Result::Success && right.wrong_order && right.alternate &&
              right.attempts == 2,
          "correct block with wrong order and retry");
    content.front() ^= 1;
    wire::sealInfoBlock(content, key, decision.info);
    check(wire::infoBlockAccepts(decision.info, &key) && decision.info != sent &&
              score(truth, locks, decision).result == Result::WrongAccept,
          "valid CRC on another block is one failed transmission");
}

// End to end with the card and chirp slopes in both directions. One clean frame should
// survive the cold stride. Reusing the runner must leave the measured outcome unchanged.
void cleanCapture(const phy::OfdmGeometry& g, sync::ChirpOrder order, double ppm) {
    const Setup setup{.rung = *rungOfCode({5}),
                      .geometry = g,
                      .fading = std::nullopt,
                      .control = {.clip_ratio = 1.0, .iterations = 0, .unit_data_gain = true},
                      .order = order,
                      .dial_hz = 7.3,
                      .clock_ppm = ppm};
    Runner runner(setup);
    const Trial first = runner.run(1, 40.0);
    const Trial second = runner.run(1, 40.0);
    for (const Trial& trial : {first, second}) {
        check(trial.acquired.result == Result::Success && !trial.acquired.wrong_order,
              "clean chirp acquisition");
        check(trial.handed.result == Result::Success && !trial.handed.wrong_order,
              "clean reference decode");
        check(std::isfinite(trial.es_n0_db) && trial.es_n0_db == first.es_n0_db,
              "repeatable data energy");
        check(trial.acquired.attempts == first.acquired.attempts &&
                  trial.handed.attempts == first.handed.attempts && trial.events == first.events,
              "repeatable attempts and extra events");
    }
}

}  // namespace

int selfTest() {
    checkCounts();
    pairedShift();
    censoredTail();
    plateau();
    gridResolution();
    hiddenPlateau();
    windowPolicy();
    scoring();
    eventClasses();
    checkExposure();
    cleanCapture(phy::kWideOfdm, sync::ChirpOrder::UpDown, 200.0);
    cleanCapture(phy::kNarrowOfdm, sync::ChirpOrder::DownUp, -25.0);
    std::puts("self-test passed");
    return 0;
}

}  // namespace ultra::synccost
