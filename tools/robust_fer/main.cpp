// robust_fer: the robust DATA frame's frame error rate against SNR through the production path
// (docs/design/tools.md): a DATA frame of random payload packed and sealed as a station's sender
// does, fec's encode, tx's burst at the station's peak with its chirp, the sweeps' radios on
// sim::Air, and the station's rx::RobustReceiver (its chirp sync and CFO), judged on the first
// block the wire accepts.
//
//   robust_fer --rung 1[,2,3] [--modem fsk16|dbpsk|dqpsk|spread] --snr-db S[,S...]
//              [--fading awgn|good|moderate|poor] [--dial-hz 7.3] [--clock-ppm 0] [--frames 200]
//              [--seed 1] [--jobs 1] [--require-fer F]
//   robust_fer --self-test
//
// Rungs: 1 16-FSK R1/4, 2 16-FSK R1/2, 3 DQPSK R1/4 (base/rung.hpp). --modem sends each rung's
// block on that robust modem instead, in the rung's airtime (a modem no rung carries yet: the
// spread modem's frame is rung 1's block in 2240 air bits); refused where fec cannot build the
// code. The SNR is the channel SNR,
// the sender's PEP over the receiver's noise in 3 kHz, on connect_sweep's and transfer_sweep's
// scale: the same stations' radios (tools/sweep_common), so a row lines up with the M2 and M3
// gates' --snr-db. --dial-hz and --clock-ppm are the two radios' dial and card differences, each
// station off by half (sweep::Radios). One markdown row per rung and SNR: frames decoded (the
// first block the wire accepted was the one sent), the FER and its 95 % Wilson interval, the wrong
// acceptances (blocks accepted other than the one sent), the mean turbo iterations, the frames
// whose chirp rx reported, and their channel SNR readings' mean power ratio in dB. After the table,
// each rung's interpolated 50 % and 10 % FER points. Frame f of a point runs on seed + f, so a row
// is the same whatever --jobs is.
// Exits 3 when a row has a wrong acceptance, or (--require-fer F) a FER of F or more. A malformed
// command line exits 2.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/measure.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/self_test.hpp"
#include "sweep_common/statistics.hpp"

namespace ultra::robustfer {

namespace {

// A row's frame: the rung, the modem its block is sent on, and that frame's code rate.
std::string frameName(const Plan& plan, RungCode rung) {
    const Modulation modem = plan.modem.value_or(rungOfCode(rung)->modulation);
    const fec::CodeSpec code = dataShapeOn(rung, modem).code;
    const std::size_t common = std::gcd(code.info_bits, code.air_bits);
    const auto named = std::ranges::find(kModemNames, modem, &ModemName::modulation);
    return std::to_string(rung.value) + " " + named->shown + " R" +
           std::to_string(code.info_bits / common) + "/" + std::to_string(code.air_bits / common);
}

void printHeader() {
    std::printf(
        "| rung | channel | SNR dB | decoded | FER | FER 95 %% | wrong accepts | iterations | "
        "chirps found | SNR read dB | dial Hz | clock ppm | first seed | rx ms | push ms | "
        "push p99 ms | push max ms |\n"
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
        "| %s | %s | %s | %llu/%llu | %.3f | %.3f-%.3f | %llu | %.1f | %llu/%llu | %s | %s | %s "
        "| %llu | %.1f | %.2f | %.2f | %.2f |\n",
        frameName(plan, rung).c_str(), plan.fading.c_str(), sweep::exact(snr_db).c_str(),
        static_cast<unsigned long long>(point.decoded),
        static_cast<unsigned long long>(point.frames), fer, low, high,
        static_cast<unsigned long long>(point.wrong_accepts),
        static_cast<double>(point.iterations) / static_cast<double>(point.frames),
        static_cast<unsigned long long>(point.found), static_cast<unsigned long long>(point.frames),
        point.found == 0 ? "-" : read.data(), sweep::exact(plan.dial_hz).c_str(),
        sweep::exact(plan.clock_ppm).c_str(), static_cast<unsigned long long>(plan.seed),
        point.rx_ms, point.push_ms, point.push_p99_ms, point.push_max_ms);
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
        std::printf("rung %s, %s: 50 %% FER %s, 10 %% FER %s\n",
                    frameName(plan, curve.rung).c_str(), plan.fading.c_str(),
                    crossingText(sweep::crossingDb(curve.points, 0.5), plan).c_str(),
                    crossingText(sweep::crossingDb(curve.points, 0.1), plan).c_str());
}

// Every rung and SNR the plan asks for: whether any row had a wrong acceptance or a FER at
// --require-fer.
bool runPoints(const Plan& plan) {
    bool failed = false;
    std::vector<Curve> curves;
    printHeader();
    for (const RungCode rung : plan.rungs) {
        FrameSetup setup{.rung = rung,
                         .modem = plan.modem.value_or(rungOfCode(rung)->modulation),
                         .fading = plan.profile,
                         .snr_db = 0.0,
                         .dial_hz = plan.dial_hz,
                         .clock_ppm = plan.clock_ppm};
        Curve curve{.rung = rung, .points = {}};
        for (const double snr : plan.snrs) {
            setup.snr_db = snr;
            const Point point = measure(setup, plan.frames, plan.seed, plan.jobs);
            failed = printRow(plan, rung, snr, point) >= plan.require_fer ||
                     point.wrong_accepts != 0 || failed;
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
