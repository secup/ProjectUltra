// ack_probe: the tone ACK measured through the modem's own receiver (docs/design/tools.md).
//
//   ack_probe fer --snr-db -13[,-12,...] [--fading awgn|good|moderate|poor] [--dial-hz 37]
//                 [--cfo-error-hz 0] [--window-s 1.5] [--trials 400] [--seed 1] [--jobs 1]
//                 [--require-all 0|1]
//   ack_probe noise [--trials 20000] [same channel options] [--seed 1] [--jobs 1]
//   ack_probe self-test
//
// fer: one markdown row per SNR: ACKs decoded of trials at uniform starts in the window (trial t
// is seed + t), the FER's 95 % Wilson interval, and the decoded ACKs' worst start error.
// --require-all 1 exits 3 when any trial failed. noise: the channel's noise alone over the
// window, every candidate block the decode offered: a window whose blocks pass wire's check under
// D distinct seeds is accepted under exactly D of the 2^b keys, so the mean D / 2^b is a window's
// false acceptance averaged over the keys (b = 6, 8, 10 bits of the seed, and wire's 24). A window
// with other than one event voids the study (exit 1); one whose windows offered no block measured
// nothing (exit 3). self-test: the runner's and the study's own checks. A malformed command line
// exits 2.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <span>
#include <string>
#include <vector>

#include "ack_probe/options.hpp"
#include "ack_probe/self_test.hpp"
#include "ack_probe/study.hpp"
#include "ack_probe/trial.hpp"

namespace ultra::ackprobe {

namespace {

// The 95 % Wilson score interval of k successes in n.
std::pair<double, double> wilson(std::uint64_t k, std::uint64_t n) {
    constexpr double kZ = 1.959964;
    const double nn = static_cast<double>(n);
    const double p = static_cast<double>(k) / nn;
    const double centre = (p + kZ * kZ / (2.0 * nn)) / (1.0 + kZ * kZ / nn);
    const double half =
        kZ * std::sqrt(p * (1.0 - p) / nn + kZ * kZ / (4.0 * nn * nn)) / (1.0 + kZ * kZ / nn);
    return {std::max(0.0, centre - half), std::min(1.0, centre + half)};
}

struct Tally {
    std::uint64_t decoded = 0;
    SampleTime worst = 0;  // the decoded ACKs' largest start error, samples
};

Tally tally(const std::vector<AckTrial>& trials) {
    Tally out;
    for (const AckTrial& trial : trials) {
        if (!trial.decoded) continue;
        ++out.decoded;
        out.worst =
            std::max(out.worst, trial.start_error < 0 ? -trial.start_error : trial.start_error);
    }
    return out;
}

void printRow(const Plan& plan, const Channel& channel, const Tally& row) {
    const std::uint64_t failed = plan.trials - row.decoded;
    const auto [low, high] = wilson(failed, plan.trials);
    const double rate = static_cast<double>(failed) / static_cast<double>(plan.trials);
    std::cout << std::fixed << std::setprecision(1) << "| " << channel.snr_db << " | "
              << plan.fading_name << " | " << channel.dial_hz << " | " << std::setprecision(2)
              << channel.cfo_error_hz << " | " << channel.window_s << " | " << row.decoded << "/"
              << plan.trials << " | " << std::setprecision(1) << 100.0 * rate << " (" << 100.0 * low
              << "-" << 100.0 * high << ") | " << row.worst << " |\n"
              << std::flush;
}

int fer(const Plan& plan) {
    std::cout << "| SNR dB | channel | dial Hz | CFO err Hz | window s | decoded | FER % (95 %) "
                 "| worst start err |\n| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |\n";
    bool all = true;
    for (const double snr : plan.snrs) {
        Channel channel = plan.channel;
        channel.snr_db = snr;
        const Tally row = tally(
            runTrials(plan, [&channel](std::uint64_t seed) { return ackTrial(channel, seed); }));
        printRow(plan, channel, row);
        all = all && row.decoded == plan.trials;
    }
    return plan.require_all && !all ? 3 : 0;
}

// A window's false acceptance averaged over the keys, per check width, and the mean distinct
// seeds a window's blocks pass under (the rate times 2^b).
void printChecks(const NoiseStudy& study) {
    std::cout << "windows " << study.windows << ", with a candidate block " << study.with_candidates
              << "\n\n| check bits | false accepts per window (key-averaged) | standard error | "
                 "distinct seeds per window |\n| ---: | ---: | ---: | ---: |\n";
    for (const NoiseStudy::Check& check : study.checks)
        std::cout << "| " << check.bits << " | " << std::scientific << std::setprecision(3)
                  << check.per_window << " | " << check.standard_error << " | " << std::fixed
                  << std::setprecision(2) << std::ldexp(check.per_window, check.bits) << " |\n";
}

// A block of at most 8 bytes as one number, first byte highest: two blocks of one size are equal
// exactly when their numbers are. (Sorting the byte vectors themselves inlines a memcmp that gcc
// 13 at -O2 flags as an overread, -Wstringop-overread, a known false positive.)
std::uint64_t packed(std::span<const std::uint8_t> block) {
    assert(block.size() <= sizeof(std::uint64_t));
    std::uint64_t value = 0;
    for (const std::uint8_t byte : block)
        value = (value << 8U) | byte;
    return value;
}

// The candidates per window, and the window's best sync statistic on noise (quantiles).
void printCandidates(const std::vector<NoiseTrial>& windows) {
    std::uint64_t candidates = 0;
    std::uint64_t distinct = 0;
    std::size_t most = 0;
    std::vector<double> syncs;
    syncs.reserve(windows.size());
    for (const NoiseTrial& window : windows) {
        candidates += window.offered.size();
        most = std::max(most, window.offered.size());
        std::vector<std::uint64_t> unique;
        unique.reserve(window.offered.size());
        for (const std::vector<std::uint8_t>& block : window.offered)
            unique.push_back(packed(block));
        std::ranges::sort(unique);
        distinct += static_cast<std::uint64_t>(
            std::distance(unique.begin(), std::ranges::unique(unique).begin()));
        syncs.push_back(window.sync);
    }
    const auto per = [&windows](std::uint64_t total) {
        return static_cast<double>(total) / static_cast<double>(windows.size());
    };
    std::ranges::sort(syncs);
    const auto at = [&syncs](double q) {
        return syncs[static_cast<std::size_t>(q * static_cast<double>(syncs.size() - 1))];
    };
    std::cout << "\ncandidates per window: mean " << std::setprecision(2) << per(candidates)
              << " (distinct " << per(distinct) << "), most " << most
              << "\nsync statistic on noise: median " << at(0.5) << ", p99 " << at(0.99)
              << ", p99.9 " << at(0.999) << ", max " << syncs.back() << "\n";
}

int noise(const Plan& plan) {
    const std::vector<NoiseTrial> windows =
        runTrials(plan, [&plan](std::uint64_t seed) { return noiseTrial(plan.channel, seed); });
    const NoiseStudy study = studyNoise(windows);
    printChecks(study);
    printCandidates(windows);
    if (study.with_candidates > 0) return 0;
    std::cout << "no window offered a candidate block: the study measured nothing\n";
    return 3;
}

int run(const std::vector<std::string>& args) {
    if (args.size() == 1 && args[0] == "self-test") return selfTest();
    const std::optional<Plan> plan = planOf(args);
    if (!plan) {
        std::cerr << "usage: ack_probe fer --snr-db S[,S...] [options] | ack_probe noise "
                     "[options] (see the source)\n";
        return 2;
    }
    return plan->noise ? noise(*plan) : fer(*plan);
}

}  // namespace

}  // namespace ultra::ackprobe

int main(int argc, char** argv) {
    try {
        return ultra::ackprobe::run(std::vector<std::string>(argv + 1, argv + argc));
    } catch (const std::exception& e) {
        std::fprintf(stderr, "ack_probe: %s\n", e.what());
        return 1;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("ack_probe: an unknown exception\n", stderr);
        return 1;
    }
}
