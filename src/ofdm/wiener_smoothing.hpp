#pragma once

#include <atomic>
#include <cstdlib>

namespace ultra {
namespace ofdm_wiener {

// TWO-SIDED (SMOOTHING) PILOT INTERPOLATION (2026-12-03, ULTRA_WIENER_SMOOTHING).
//
// The separable Wiener estimator interpolates each carrier in time from its pilot history, then
// across frequency. The history used to hold only the pilots of symbols already equalized, so each
// data cell's estimate was a PREDICTION from past pilots: on a 500 Hz frame a carrier's last pilot
// is up to 7 x 46.7 = 327 ms old, a full correlation time at ITU Moderate's 0.5 Hz Doppler. A frame
// is decoded only once it is whole, so its later pilots are already in hand: the demodulator puts
// every pilot of the frame into the history before equalizing (prefillWienerPilots), and the
// estimate becomes an INTERPOLATION between pilots on both sides of the cell (estimate1D already
// takes the nearest observations by distance, either side). Default ON (2026-12-03),
// ULTRA_WIENER_SMOOTHING=0 off. Measured: measure_ack_fer 500 Hz Moderate 22 dB 16QAM R3/4 FER
// 42 -> 22 %, wideband Poor 15 dB QPSK R1/2 68 -> 54 %; GUI wideband fading +17 % over five cases
// (Poor 15 380 -> 620 / 370 -> 500, Good 10 1040 -> 1350, Moderate 20 1730 -> 1890), 500 Hz fading
// 4 of 6 cases up, none down; AWGN unchanged (frame EVM +0.15-0.4 dB). Not lockstep: receive-only.
inline std::atomic<int>& wienerSmoothingOverride() {
    static std::atomic<int> value{-1};  // -1: follow the environment
    return value;
}

inline bool wienerSmoothingEnabled() {
    const int forced = wienerSmoothingOverride().load(std::memory_order_relaxed);
    if (forced >= 0) return forced != 0;
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_WIENER_SMOOTHING");
        return e == nullptr || e[0] != '0';
    }();
    return on;
}

// PER-FRAME DOPPLER ESTIMATE (default on, ULTRA_WIENER_DOPPLER_EST=0 off, 2026-12-04): the frame's own
// pilots give the effective Doppler for its time prior - the real part of their complex lag-1
// correlation (a residual CFO rotation by theta per revisit leaves cos(theta) of it for a real-valued
// model), inverted through the Jakes model J0(2 pi fd tau) at the revisit interval tau, times a margin
// (2), within [0.1, 1] Hz. Noise lowers the correlation, so a noisy frame errs toward the robust prior.
// Why: on 500 Hz a carrier's pilots are 373 ms apart, which the robust 1 Hz prior calls uncorrelated,
// so a still channel lost its time averaging (dense frames ~1.5 dB EVM, 64QAM never certified; GUI
// AWGN 20 710 -> 800 bps with the estimate). measure_ack_fer: decoding unchanged at every point (wideband
// AWGN 17 89, Poor 15 88, Moderate 18 41; 500 Hz Moderate 22 92-93, Good 16 94) - unlike a magnitude-only
// motion test, which is blind to a residual-CFO rotation (wideband AWGN 17 fell to 63).
inline std::atomic<int>& wienerDopplerEstimateOverride() {
    static std::atomic<int> value{-1};
    return value;
}
inline bool wienerDopplerEstimateEnabled() {
    const int forced = wienerDopplerEstimateOverride().load(std::memory_order_relaxed);
    if (forced >= 0) return forced != 0;
    static const bool on = [] {
        const char* e = std::getenv("ULTRA_WIENER_DOPPLER_EST");
        return e == nullptr || e[0] != '0';
    }();
    return on;
}
inline void setWienerDopplerEstimateForTesting(int value) {
    wienerDopplerEstimateOverride().store(value, std::memory_order_relaxed);
}
// The margin over the Jakes-equivalent Doppler: the ITU channels' Gaussian Doppler spectra decorrelate
// differently from Jakes at the revisit lag, and a wider prior only costs averaging. 1.5, 2 and 3 decoded
// identically at every measured point; 2.
inline constexpr float kWienerDopplerEstimateMargin = 2.0f;

// Tests compare both estimators in one process: 1 on, 0 off, -1 back to the environment.
inline void setWienerSmoothingForTesting(int value) {
    wienerSmoothingOverride().store(value, std::memory_order_relaxed);
}

}  // namespace ofdm_wiener
}  // namespace ultra
