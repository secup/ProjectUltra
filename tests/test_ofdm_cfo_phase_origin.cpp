// The CFO phase a frame's demodulation starts from (OFDMChirpWaveform::process, BUG-CFO-PHASE-WRAP-HANG).
//
// The demodulator removes the CFO from the frame's absolute stream position on: phase(n) =
// -2*pi*cfo*n/fs, wrapped to [-pi, pi]. n counts every sample the decoder was fed since it started,
// so it grows for as long as the station runs. Until 2026-12-10 the phase was formed in float and
// wrapped by subtracting 2*pi in a loop: O(n) iterations per frame (630 000 after one day at
// 7.3 Hz) and, once |phase| passed 2^27 rad (where float's spacing exceeds 2*pi: ~59 h at 100 Hz,
// ~34 days at 7.3 Hz), a loop that never ends.
//
// 1. process() at a position past 2^27 rad of phase returns (the old code never did: CTest's timeout
//    is the failure).
// 2. cfoPhaseAtSample matches -2*pi*frac(cfo*n/fs) computed exactly, at every scale.

#include "ultra/logging.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <cstdio>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++failures;
}

// -2*pi*frac(cfo*n/fs) for an integer-Hz CFO and fs = 48000: exact in integer arithmetic.
double referencePhase(int64_t cfo_hz, uint64_t n, int64_t fs) {
    // cfo*n mod fs from the two residues (each < fs, so the product fits 64 bits on every compiler).
    const uint64_t cfo_mod = static_cast<uint64_t>(((cfo_hz % fs) + fs) % fs);
    const uint64_t rem = (cfo_mod * (n % static_cast<uint64_t>(fs))) % static_cast<uint64_t>(fs);
    double phase = -2.0 * M_PI * static_cast<double>(rem) / static_cast<double>(fs);
    if (phase < -M_PI) phase += 2.0 * M_PI;
    return phase;
}

double wrapDiff(double a, double b) {
    return std::remainder(a - b, 2.0 * M_PI);
}

}  // namespace

int main() {
    using ultra::OFDMChirpWaveform;
    ultra::setLogLevel(ultra::LogLevel::WARN);

    // 1. A position whose phase is far past 2^27 rad (2^40 samples ~ 265 days at 48 kHz).
    {
        OFDMChirpWaveform w;
        w.setFrequencyOffset(100.0f);
        w.setAbsoluteTrainingPosition(uint64_t{1} << 40);
        const std::vector<float> zeros(48000, 0.0f);
        const auto t0 = std::chrono::steady_clock::now();
        (void)w.process(ultra::SampleSpan(zeros.data(), zeros.size()));
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::printf("  process() at 2^40 samples, 100 Hz: %.1f ms\n", ms);
        check(true, "process() returns at a position past 2^27 rad of CFO phase");
    }

    // 2. The phase origin itself, against the exact value.
    double worst = 0.0;
    for (int64_t cfo : {-100, -7, 0, 3, 7, 100}) {
        for (uint64_t n : {uint64_t{0}, uint64_t{1}, uint64_t{4800}, uint64_t{48000} * 3600,
                           uint64_t{48000} * 86400, uint64_t{48000} * 86400 * 34,
                           uint64_t{1} << 40, (uint64_t{1} << 44) + 12345}) {
            const float got = OFDMChirpWaveform::cfoPhaseAtSample(static_cast<float>(cfo), n, 48000.0f);
            const double want = referencePhase(cfo, n, 48000);
            const double err = std::fabs(wrapDiff(got, want));
            worst = std::max(worst, err);
            if (!(got >= -M_PI - 1e-6 && got <= M_PI + 1e-6)) {
                std::printf("  out of range: cfo %lld n %llu -> %f\n", static_cast<long long>(cfo),
                            static_cast<unsigned long long>(n), static_cast<double>(got));
                check(false, "phase in [-pi, pi]");
            }
        }
    }
    std::printf("  worst phase error over 48 cases: %.3g rad\n", worst);
    // Float output (2^-24 relative at pi) plus double's rounding of cfo*n/fs: at n = 2^44 and
    // 100 Hz that is ~3.7e10 cycles, 2^-53 relative = 4e-6 cycle = 2.5e-5 rad. A constant phase
    // error is absorbed by the LTS channel estimate anyway; the old float loop was ~0.004 rad off
    // after 35 minutes at 7.3 Hz and never finished past 2^27 rad.
    check(worst < 1e-4, "cfoPhaseAtSample within 1e-4 rad of the exact phase up to 2^44 samples");

    std::printf("%s\n", failures == 0 ? "ALL PASS" : "FAILURES");
    return failures == 0 ? 0 : 1;
}
