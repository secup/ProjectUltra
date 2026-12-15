// robust_fer: the robust DATA frame's frame error rate against SNR through the production path
// (docs/design/tools.md): random content sealed as a station seals a DATA block, fec's encode,
// tx's burst at the station's peak with its chirp, the sweeps' radios on sim::Air, and the
// station's rx::RobustReceiver (its chirp sync and CFO), judged against the block sent.
//
//   robust_fer --rung 1[,2,3] --snr-db S[,S...] [--fading awgn|good|moderate|poor]
//              [--dial-hz 7.3] [--clock-ppm 0] [--frames 200] [--seed 1] [--jobs 1]
//              [--require-fer F]
//   robust_fer --self-test
//
// Rungs: 1 16-FSK R1/4, 2 16-FSK R1/2, 3 DQPSK R1/4 (base/rung.hpp). The SNR is the channel SNR,
// the sender's PEP over the receiver's noise in 3 kHz, on connect_sweep's and transfer_sweep's
// scale: the same stations' radios (tools/sweep_common), so a row lines up with the M2 and M3
// gates' --snr-db. --dial-hz and --clock-ppm are the two radios' dial and card differences, each
// station off by half (sweep::Radios). One markdown row per rung and SNR: frames decoded, the FER
// and its 95 % Wilson interval, the mean turbo iterations, the frames whose chirp rx reported, and
// their channel SNR readings' mean power ratio in dB. After the table, each rung's interpolated
// 50 % and 10 % FER points. Frame f of a point runs on seed + f, so a row is the same for any
// --jobs.
// --require-fer F exits 3 when a row's FER is F or more. A malformed command line exits 2.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "robust_fer/measure.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/self_test.hpp"
#include "sweep_common/statistics.hpp"

namespace ultra::robustfer {

namespace {

std::string rungName(RungCode code) {
    const Rung& rung = *rungOfCode(code);
    const char* modulation = rung.modulation == Modulation::Fsk16 ? "16-FSK" : "DQPSK";
    return std::to_string(code.value) + " " + modulation + " R" +
           std::to_string(rung.rate.numerator) + "/" + std::to_string(rung.rate.denominator);
}

void printHeader() {
    std::printf(
        "| rung | channel | SNR dB | decoded | FER | FER 95 %% | iterations | chirps found | SNR "
        "read dB | dial Hz | clock ppm | first seed | rx ms | push ms | push p99 ms | push max ms "
        "| "
        "false |\n"
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: "
        "| ---: | ---: | ---: | ---: |\n");
}

// One point's row; its FER.
double printRow(const Plan& plan, RungCode rung, double snr_db, const Point& point) {
    const std::uint64_t failures = point.frames - point.decoded;
    const double fer = static_cast<double>(failures) / static_cast<double>(point.frames);
    const auto [low, high] = sweep::wilson(failures, point.frames);
    std::array<char, 16> read{};
    std::snprintf(read.data(), read.size(), "%.2f", point.snr_read_db);
    std::printf(
        "| %s | %s | %s | %llu/%llu | %.3f | %.3f-%.3f | %.1f | %llu/%llu | %s | %s | %s | "
        "%llu | %.1f | %.2f | %.2f | %.2f | %llu |\n",
        rungName(rung).c_str(), plan.fading.c_str(), sweep::exact(snr_db).c_str(),
        static_cast<unsigned long long>(point.decoded),
        static_cast<unsigned long long>(point.frames), fer, low, high,
        static_cast<double>(point.iterations) / static_cast<double>(point.frames),
        static_cast<unsigned long long>(point.found), static_cast<unsigned long long>(point.frames),
        point.found == 0 ? "-" : read.data(), sweep::exact(plan.dial_hz).c_str(),
        sweep::exact(plan.clock_ppm).c_str(), static_cast<unsigned long long>(plan.seed),
        point.rx_ms, point.push_ms, point.push_p99_ms, point.push_max_ms,
        static_cast<unsigned long long>(point.false_decodes));
    std::fflush(stdout);
    return fer;
}

// A crossing as text: its SNR, or the grid's edge it lies beyond.
std::string crossingText(double snr_db, const Plan& plan) {
    if (std::isinf(snr_db)) {
        const auto [lowest, highest] = std::ranges::minmax(plan.snrs);
        return snr_db < 0.0 ? "below " + sweep::exact(lowest) + " dB (under it there)"
                            : "above " + sweep::exact(highest) + " dB (not reached)";
    }
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.2f dB", snr_db);
    return text.data();
}

struct Curve {
    RungCode rung;
    std::vector<sweep::FerPoint> points;
};

// Each rung's 50 % and 10 % FER points (sweep::crossingDb: logit interpolation between grid
// points).
void printCrossings(const Plan& plan, std::span<const Curve> curves) {
    std::printf("\n");
    for (const Curve& curve : curves)
        std::printf("rung %s, %s: 50 %% FER %s, 10 %% FER %s\n", rungName(curve.rung).c_str(),
                    plan.fading.c_str(),
                    crossingText(sweep::crossingDb(curve.points, 0.5), plan).c_str(),
                    crossingText(sweep::crossingDb(curve.points, 0.1), plan).c_str());
}

// Every rung and SNR the plan asks for: whether any row's FER reached --require-fer.
bool runPoints(const Plan& plan) {
    bool failed = false;
    std::vector<Curve> curves;
    printHeader();
    for (const RungCode rung : plan.rungs) {
        FrameSetup setup{.rung = rung,
                         .fading = plan.profile,
                         .snr_db = 0.0,
                         .dial_hz = plan.dial_hz,
                         .clock_ppm = plan.clock_ppm};
        Curve curve{.rung = rung, .points = {}};
        for (const double snr : plan.snrs) {
            setup.snr_db = snr;
            const Point point = measure(setup, plan.frames, plan.seed, plan.jobs);
            failed = printRow(plan, rung, snr, point) >= plan.require_fer || failed;
            curve.points.push_back(
                {.snr_db = snr, .failures = point.frames - point.decoded, .frames = point.frames});
        }
        curves.push_back(std::move(curve));
    }
    printCrossings(plan, curves);
    return failed;
}

}  // namespace
}  // namespace ultra::robustfer

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() == 1 && args.front() == "--self-test") return ultra::robustfer::selfTest();
        const std::optional<ultra::robustfer::Plan> plan = ultra::robustfer::planOf(args);
        if (!plan) {
            std::fprintf(stderr,
                         "usage: robust_fer --rung 1[,2,3] --snr-db S[,S...] (see the source)\n");
            return 2;
        }
        return ultra::robustfer::runPoints(*plan) ? 3 : 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "robust_fer: %s\n", error.what());
        return 1;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("robust_fer: an unknown exception\n", stderr);
        return 1;
    }
}
