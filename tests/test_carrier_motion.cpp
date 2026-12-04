// test_carrier_motion.cpp - the 500 Hz steadiness statistic (ofdm/carrier_motion.hpp).
//
// Synthetic 500 Hz frame: 21 carriers, 46.7 ms symbols, scattered pilots rotating over 8 offsets
// (each carrier read every 8 symbols, 0.37 s), ~100 symbols (one 4.6 s frame).
//  1. A STATIC channel behind a 500 Hz IF filter - |H| from 0.2 at the band edges to 1 at the centre -
//     with white noise at 12 and 20 dB reads (almost) no motion: below the 1 dB-dip bound (0.109).
//  2. A channel that MOVES within the frame (|H| swinging +-30 % at 0.25-0.5 Hz, ITU Moderate's rate)
//     reads above the bound in every frame; a slow 0.1 Hz (ITU Good) swing in most frames.
//  3. No readings: unmeasured (-1).

#include "ofdm/carrier_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

int g_fail = 0;
void check(bool ok, const char* msg) {
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", msg);
    if (!ok) ++g_fail;
}

constexpr size_t kCarriers = 21;
constexpr int kSymbols = 100;
constexpr int kRevisit = 8;
constexpr double kSymbolS = 0.0467;
constexpr double kPi = 3.14159265358979323846;
constexpr float kBound = 0.109f;  // connection_policy::steadyMaxTemporalCv(): a 1 dB dip

struct Rng {
    uint32_t s;
    double uni() {
        s = s * 1664525u + 1013904223u;
        return (s >> 8) / static_cast<double>(1u << 24);
    }
    double gauss() {
        const double u1 = std::max(uni(), 1e-9), u2 = uni();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }
};

// |H| of a static 500 Hz IF-filtered band: 0.2 at the edges, 1 at the centre.
double filterShape(size_t k) {
    const double x = (static_cast<double>(k) - (kCarriers - 1) / 2.0) / ((kCarriers - 1) / 2.0);
    return 0.2 + 0.8 * (1.0 - x * x);
}

// Feeds one frame; returns {logical-carrier motion, pilot-slot motion}.
template <class Channel>
std::pair<float, float> frame(Channel channel_mag, double snr_db, uint32_t seed) {
    Rng rng{seed};
    ultra::ofdm::CarrierMotionAccumulator by_carrier, by_slot;
    by_carrier.reset(kCarriers);
    by_slot.reset(kCarriers);
    const double sigma = std::sqrt(0.5 / std::pow(10.0, snr_db / 10.0));
    for (int t = 0; t < kSymbols; ++t) {
        size_t slot = 0;
        for (size_t k = static_cast<size_t>(t % kRevisit); k < kCarriers; k += kRevisit, ++slot) {
            const double h = channel_mag(k, t * kSymbolS);
            const double re = h + sigma * rng.gauss(), im = sigma * rng.gauss();
            const float mag = static_cast<float>(std::sqrt(re * re + im * im));
            by_carrier.add(k, mag);
            by_slot.add(slot, mag);
        }
    }
    return {ultra::ofdm::CarrierMotionAccumulator::motion(by_carrier.autocovariance()),
            ultra::ofdm::CarrierMotionAccumulator::motion(by_slot.autocovariance())};
}

}  // namespace

int main() {
    std::printf("=== 500 Hz within-frame channel motion ===\n");
    for (const double snr : {12.0, 20.0}) {
        float worst = 0.0f, slot_min = 1e9f;
        for (uint32_t seed = 1; seed <= 20; ++seed) {
            const auto m = frame([](size_t k, double) { return filterShape(k); }, snr, seed);
            worst = std::max(worst, m.first);
            slot_min = std::min(slot_min, m.second);
        }
        std::printf("static filtered band, %.0f dB: worst motion %.3f (pilot-slot keyed: least %.3f)\n",
                    snr, worst, slot_min);
        check(worst < kBound, "a static channel behind an IF filter reads below the 1 dB-dip bound");
    }
    // ITU Moderate swings fast (0.5 Hz spread): every frame must read its motion. ITU Good's slow
    // swings (0.1 Hz) cover under half a cycle in a 4.6 s frame - near a crest |H| moves ~0.6 dB inside
    // the frame, which IS steady within it; the across-frame EVM test (three groups, ~30 s) covers them.
    // Most of their frames must still read motion.
    for (const double f : {0.1, 0.25, 0.5}) {
        std::vector<float> m;
        for (uint32_t seed = 1; seed <= 20; ++seed) {
            const double phase = seed * 0.7;
            m.push_back(frame(
                [&](size_t k, double t) {
                    return filterShape(k) * (1.0 + 0.3 * std::sin(2.0 * kPi * f * t + phase));
                },
                20.0, seed).first);
        }
        std::sort(m.begin(), m.end());
        std::printf("|H| swinging +-30 %% at %.2f Hz: least motion %.3f, median %.3f\n", f, m.front(),
                    m[m.size() / 2]);
        if (f >= 0.25) {
            check(m.front() > kBound, "a channel swinging at Moderate's rate reads above the bound every frame");
        } else {
            check(m[m.size() / 2] > kBound, "most frames of a slow (Good) swing read above the bound");
        }
    }
    ultra::ofdm::CarrierMotionAccumulator empty;
    empty.reset(kCarriers);
    check(ultra::ofdm::CarrierMotionAccumulator::motion(empty.autocovariance()) < 0.0f,
          "no readings: unmeasured");
    std::printf(g_fail == 0 ? "PASS\n" : "FAIL: %d check(s)\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
