#include "ack_probe/self_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ack_probe/options.hpp"
#include "ack_probe/study.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "fec/codec.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"

namespace ultra::ackprobe {

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cout << "FAILED: " << what << "\n";
}

// The message of what `run` throws; empty when it returns.
template <typename Run>
std::string thrown(Run run) {
    try {
        run();
    } catch (const std::exception& e) {
        return e.what();
    }
    return {};
}

// A worker that cannot start after one has, and a trial that throws, are reported after the
// started workers join; one job or two give the same results in trial order; workers that cannot
// be stored are reported before any starts.
void runnerChecks() {
    const Plan plan{.trials = 6, .seed = 10, .jobs = 2};
    int starts = 0;
    const Spawn second_fails = [&starts](std::function<void()> work) {
        if (++starts == 2) throw std::runtime_error("no second worker");
        return std::thread(std::move(work));
    };
    const auto square = [](std::uint64_t seed) { return seed * seed; };
    check(thrown([&] { runTrials(plan, square, second_fails); }) == "no second worker",
          "a worker that cannot start is reported");
    check(thrown([&] {
              runTrials(plan, [](std::uint64_t seed) {
                  if (seed == 13) throw std::runtime_error("trial 13");
                  return seed;
              });
          }) == "trial 13",
          "a trial's exception is reported");
    Plan one = plan;
    one.jobs = 1;
    check(runTrials(one, square) == runTrials(plan, square), "one job or two agree in order");
    Plan unbounded = plan;
    unbounded.jobs = std::numeric_limits<std::uint64_t>::max();  // no vector holds the workers
    int launches = 0;
    const Spawn counting = [&launches](std::function<void()> work) {
        ++launches;
        return std::thread(std::move(work));
    };
    check(!thrown([&] { runTrials(unbounded, square, counting); }).empty() && launches == 0,
          "workers that cannot be stored are reported before any starts");
}

// A 7-byte block whose content is `content` and which wire's check accepts under `seed`.
std::vector<std::uint8_t> sealed(std::array<std::uint8_t, 4> content, std::uint32_t seed) {
    std::vector<std::uint8_t> block(content.begin(), content.end());
    const std::uint32_t crc = wire::crc24(block) ^ seed;
    block.push_back(static_cast<std::uint8_t>(crc >> 16));
    block.push_back(static_cast<std::uint8_t>(crc >> 8));
    block.push_back(static_cast<std::uint8_t>(crc));
    return block;
}

// The estimator's seed is wire's own check: a block wire seals under a key gives that key's seed,
// wire accepts it under exactly that seed, and it opens to the word sealed. Both chirp requests:
// the next burst's chirp rides in the mask's bit 0 (wire v3), which a held mask never sets.
void wireChecks() {
    std::uint64_t state = 11;
    bool all = true;
    for (const bool next_short : {false, true}) {
        const wire::AckWord word{.type = wire::AckType::Ack,
                                 .group = 5,
                                 .frame_mask = 0x0006,
                                 .rung = kNoRung,
                                 .drive = wire::DriveAdvice::Hold,
                                 .move_epoch = 1,
                                 .next_short = next_short};
        for (int trial = 0; trial < 100; ++trial) {
            const auto key = static_cast<std::uint32_t>(splitmix64Next(state));
            const std::array<std::uint8_t, wire::kAckBlockBytes> block = wire::sealAck(word, key);
            const std::uint32_t seed = acceptingSeed(block);
            const std::uint32_t other = seed ^ (1U << (trial % 24));
            const std::optional<wire::AckWord> opened = wire::openAck(block);
            all = all && seed == (key & 0xFFFFFFU) && wire::ackAccepts(block, &seed) &&
                  !wire::ackAccepts(block, &other) && opened == word;
        }
    }
    check(all,
          "the seed of a block wire sealed is its key's, wire accepts it under that alone, and it "
          "opens to the word sealed");
}

// Distinct seeds counted against every key of an 8-bit space.
void seedChecks() {
    const std::vector<std::vector<std::uint8_t>> blocks{
        sealed({1, 2, 3, 4}, 0xABCDEF), sealed({5, 6, 7, 8}, 0xABCDEF),
        sealed({1, 2, 3, 4}, 0xABCDEF), sealed({9, 9, 9, 9}, 0x123456)};
    check(distinctSeeds(blocks, 24) == 2, "two seeds among four blocks, one repeated");
    std::uint64_t state = 7;
    std::uint64_t by_keys = 0;
    std::uint64_t by_seeds = 0;
    for (int window = 0; window < 200; ++window) {
        std::vector<std::vector<std::uint8_t>> offered(splitmix64Next(state) % 17);
        for (std::vector<std::uint8_t>& block : offered)
            for (int b = 0; b < 7; ++b)
                block.push_back(static_cast<std::uint8_t>(splitmix64Next(state) >> 56));
        for (std::uint32_t key = 0; key < 256; ++key)
            for (const std::vector<std::uint8_t>& block : offered)
                if ((acceptingSeed(block) & 0xFFU) == key) {
                    ++by_keys;
                    break;
                }
        by_seeds += distinctSeeds(offered, 8);
    }
    check(by_keys == by_seeds, "D seeds accept under exactly D of the 2^8 keys");
}

// A window with no event, or two, voids the study; windows with no block are counted as such.
void studyChecks() {
    const std::vector<std::uint8_t> block = sealed({1, 2, 3, 4}, 5);
    check(!thrown([] { studyNoise(std::vector<NoiseTrial>{{.events = 0}}); }).empty(),
          "a window with no event voids the study");
    check(!thrown([] { studyNoise(std::vector<NoiseTrial>{{.events = 2}}); }).empty(),
          "a window with two events voids the study");
    const NoiseStudy empty = studyNoise(std::vector<NoiseTrial>(3, NoiseTrial{.events = 1}));
    check(empty.windows == 3 && empty.with_candidates == 0,
          "windows with no block measure nothing");
    const std::vector<NoiseTrial> partial{
        {.events = 1}, {.events = 1, .offered = {block, block}}, {.events = 1}};
    const NoiseStudy some = studyNoise(partial);
    check(some.windows == 3 && some.with_candidates == 1 && some.candidates == 2 && some.most == 2,
          "a partial study counts its windows and blocks");
    check(some.checks.back().bits == 24 &&
              some.checks.back().per_window == std::ldexp(1.0, -24) / 3.0,
          "one seed in one of three windows: 2^-24 / 3 per window");
}

}  // namespace

// --ack: tx's full ACK unless the study's short shape is asked for; nothing else parses.
void ackChecks() {
    const auto ack = [](std::vector<std::string> args) -> std::optional<fec::CodeSpec> {
        const std::optional<Plan> plan = planOf(args);
        return plan ? std::optional(plan->channel.ack) : std::nullopt;
    };
    check(ack({"fer", "--snr-db", "0"}) == tx::ackShapeFor(Band::Wide, kNoRung).code,
          "the full ACK by default");
    check(ack({"fer", "--snr-db", "0", "--ack", "short"}) == tx::shortAckShape(Band::Wide).code,
          "--ack short: tx's study shape");
    check(ack({"noise", "--ack", "full"}) == tx::ackShapeFor(Band::Wide, kNoRung).code,
          "--ack full");
    check(!ack({"fer", "--snr-db", "0", "--ack", "half"}), "--ack takes full or short");
}

int selfTest() {
    runnerChecks();
    ackChecks();
    wireChecks();
    seedChecks();
    studyChecks();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures == 0 ? 0 : 1;
}

}  // namespace ultra::ackprobe
