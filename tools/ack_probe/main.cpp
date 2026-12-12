// ack_probe: the tone ACK measured through the modem's own receiver (docs/design/tools.md).
//
//   ack_probe fer --snr-db -13[,-12,...] [--fading awgn|good|moderate|poor] [--dial-hz 37]
//                 [--cfo-error-hz 0] [--window-s 1.5] [--trials 400] [--seed 1] [--jobs 1]
//                 [--require-all 0|1]
//   ack_probe noise [--trials 20000] [same channel options] [--seed 1] [--jobs 1]
//
// fer: one markdown row per SNR: ACKs decoded of trials at uniform starts in the window (trial t
// is seed + t), the FER's 95 % Wilson interval, and the decoded ACKs' worst start error.
// --require-all 1 exits 3 when any trial failed. noise: the channel's noise alone over the
// window, each decode's every candidate block counted and checked against a b-bit CRC-24 check
// (b = 6, 8, 10, 24): the false acceptance of a b-bit check per window, and over 2^-b the
// candidates' effective count. A malformed command line exits 2.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "ack_probe/options.hpp"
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

// Windows whose b-bit check some candidate passed, for b = 6, 8, 10, 24.
void printChecks(const std::vector<NoiseTrial>& windows) {
    std::cout << "| check bits | windows accepted | per window | x 2^b (effective candidates) |\n"
                 "| ---: | ---: | ---: | ---: |\n";
    for (const int bits : {6, 8, 10, 24}) {
        std::uint64_t accepted = 0;
        for (const NoiseTrial& window : windows)
            accepted += std::ranges::any_of(window.offered,
                                            [bits](const auto& b) { return checkPasses(b, bits); })
                            ? 1
                            : 0;
        const double rate = static_cast<double>(accepted) / static_cast<double>(windows.size());
        std::cout << "| " << bits << " | " << accepted << "/" << windows.size() << " | "
                  << std::scientific << std::setprecision(3) << rate << " | " << std::fixed
                  << std::setprecision(2) << rate * std::ldexp(1.0, bits) << " |\n";
    }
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
        std::vector<std::vector<std::uint8_t>> unique = window.offered;
        std::ranges::sort(unique);
        distinct += static_cast<std::uint64_t>(
            std::distance(unique.begin(), std::unique(unique.begin(), unique.end())));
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
    printChecks(windows);
    printCandidates(windows);
    return 0;
}

int run(const std::vector<std::string>& args) {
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
        std::cerr << "ack_probe: " << e.what() << "\n";
        return 1;
    }
}
