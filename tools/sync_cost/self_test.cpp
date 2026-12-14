#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "sync_cost/trial.hpp"
#include "wire/info_block.hpp"

namespace ultra::synccost {

namespace {

void check(bool passed, const char* message) {
    if (!passed) throw std::runtime_error(message);
}

void scoring() {
    const auto key = checkKey();
    std::vector<std::uint8_t> content(wire::kHeadBytes);
    std::vector<std::uint8_t> sent(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, sent);
    const auto& g = phy::kWideOfdm;
    const Lock correct{{}, sync::ChirpOrder::UpDown};
    const Truth truth{correct, sent, static_cast<double>(g.cp_samples)};
    std::vector<Lock> locks{correct};
    check(score(truth, {}, {}).result == Result::Miss, "no lock");
    locks[0].origin.first += truth.cp;
    check(score(truth, locks, {}).result == Result::DecodeFailure, "at CP");
    locks[0].origin.first += 1.0;
    locks.push_back(correct);
    check(score(truth, locks, {}).result == Result::WrongLock && extras(truth, locks) == 1,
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
                  trial.handed.attempts == first.handed.attempts &&
                  trial.false_events == first.false_events,
              "repeatable attempts and extra events");
    }
}

}  // namespace

int selfTest() {
    scoring();
    cleanCapture(phy::kWideOfdm, sync::ChirpOrder::UpDown, 200.0);
    cleanCapture(phy::kNarrowOfdm, sync::ChirpOrder::DownUp, -25.0);
    std::puts("self-test passed");
    return 0;
}

}  // namespace ultra::synccost

int main() {
    try {
        return ultra::synccost::selfTest();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "sync_cost trial failed: %s\n", error.what());
        return 1;
    } catch (...) {
        std::fputs("sync_cost trial failed: unknown exception\n", stderr);
        return 1;
    }
}
