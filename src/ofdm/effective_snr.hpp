#pragma once
// ============================================================================
// MULTI-CARRIER EFFECTIVE SNR (mutual-information effective SNR mapping)
// ============================================================================
//
// A coded OFDM frame's bits ride carriers of different SNR (a frequency-selective fade, the edges of
// a radio's SSB filter). The pooled decision-directed EVM (channel_equalizer_equalize.cpp) is total
// signal over total error: a harmonic-style mean that a few weak carriers dominate, so behind a
// 300-2700 Hz filter (9 of 59 carriers outside the passband) the rate controller read 3.9 dB less at
// AWGN 20 dB while the frames lost 9 % of their goodput (GUI gate, 2026-12-04). What a code sees is
// the mutual information its bits carry. For a candidate constellation m:
//
//     I_eff = (1/K) sum_k w_k I_m(snr_k),        snr_eff,m = I_m^-1(I_eff)
//
// I_m is the BICM mutual information per coded bit of the transmitter's own constellation
// (bicm_mi_table.hpp), snr_k carrier k's true SNR over the frame, w_k the fraction of its cells that
// were usable (an erased deep-null cell carries nothing). The rate selector compares snr_eff with
// rung r's threshold on the received frame's own reading scale (dd_evm_model.hpp): the scale and
// slope every rung's threshold was calibrated on (evm_rate_selector.hpp).
//
// Per carrier, the frame's decision-directed reading (the gain-corrected S_dd/S_ee/S_de of that
// carrier's cells) is mapped back to a true SNR through the frame constellation's decision model
// (dd_evm::expectedReadingDb): a weak carrier's decisions flatter it, the model removes that.
//
// IDENTITY ON A FLAT CHANNEL: with every carrier at one SNR, I_eff = I_m(snr) and snr_eff = snr, so
// mapped onto the frame's scale it IS the pooled reading - the thresholds measured on AWGN, and
// their slope, hold unchanged. I_m saturates (QPSK ~15 dB, 64QAM ~32 dB) far above each
// constellation's decode thresholds, so the inversion is exact where decisions are made; above
// saturation snr_eff is clamped to it, which no threshold reaches.
//
// A transmitter that clips each rung at its own headroom changes every carrier's SNR between rungs;
// ClipCarry applies that per carrier before the pooling (the rate selector's per-rung readings).
//
// Pure functions; the two reading tables are built once (thread-safe statics) from dd_evm.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "bicm_mi_table.hpp"
#include "dd_evm_model.hpp"
#include "ultra/types.hpp"

namespace ultra {
namespace effective_snr {

// The coherent constellations of the OFDM rungs, in the order of Readings.
inline constexpr std::array<Modulation, 5> kModulations = {
    Modulation::QPSK, Modulation::QAM8, Modulation::QAM16, Modulation::QAM32, Modulation::QAM64};
inline constexpr size_t kCount = kModulations.size();
// One frame's effective SNR per constellation (true SNR, dB); NaN = not measured.
using Readings = std::array<float, kCount>;

inline Readings unmeasured() {
    Readings r;
    r.fill(std::numeric_limits<float>::quiet_NaN());
    return r;
}

inline int indexOf(Modulation mod) {
    for (size_t i = 0; i < kCount; ++i) {
        if (kModulations[i] == mod) return static_cast<int>(i);
    }
    return -1;
}

namespace detail {
inline const float* miTable(Modulation mod) {
    switch (mod) {
        case Modulation::QPSK: return bicm_mi::kQpsk;
        case Modulation::QAM8: return bicm_mi::kQam8;
        case Modulation::QAM16: return bicm_mi::kQam16;
        case Modulation::QAM32: return bicm_mi::kQam32;
        case Modulation::QAM64: return bicm_mi::kQam64;
        default: return nullptr;
    }
}

// Decision-directed reading (dB) at true SNR on the grid kTrueMinDb + kTrueStepDb * g.
inline constexpr double kTrueMinDb = dd_evm::kMinTrueSnrDb;
inline constexpr double kTrueStepDb = 0.25;
inline constexpr int kTruePoints =
    static_cast<int>((dd_evm::kMaxTrueSnrDb - dd_evm::kMinTrueSnrDb) / kTrueStepDb) + 1;
struct ReadingTable {
    std::array<double, kTruePoints> reading_db{};
    bool valid = false;
};
inline const ReadingTable& readingTable(Modulation mod) {
    static const std::array<ReadingTable, kCount> tables = [] {
        std::array<ReadingTable, kCount> t{};
        for (size_t m = 0; m < kCount; ++m) {
            for (int g = 0; g < kTruePoints; ++g) {
                t[m].reading_db[static_cast<size_t>(g)] =
                    dd_evm::expectedReadingDb(kModulations[m], kTrueMinDb + kTrueStepDb * g);
            }
            t[m].valid = std::isfinite(t[m].reading_db[0]);
        }
        return t;
    }();
    const int i = indexOf(mod);
    static const ReadingTable none{};
    return i >= 0 ? tables[static_cast<size_t>(i)] : none;
}

// Linear interpolation of y over a uniform x grid; clamped at both ends.
inline double interpUniform(const double* y, int n, double x0, double dx, double x) {
    const double f = (x - x0) / dx;
    if (!(f > 0.0)) return y[0];
    if (f >= n - 1) return y[n - 1];
    const int i = static_cast<int>(f);
    return y[i] + (y[i + 1] - y[i]) * (f - i);
}
// Inverse of a monotone non-decreasing table: the x whose interpolated y equals `target`; the
// lowest such x on a flat stretch, clamped to the grid.
template <typename T>
inline double inverseUniform(const T* y, int n, double x0, double dx, double target) {
    if (!(target > static_cast<double>(y[0]))) return x0;
    if (target >= static_cast<double>(y[n - 1])) {
        int i = n - 1;
        while (i > 0 && static_cast<double>(y[i - 1]) >= target) --i;
        return x0 + dx * i;
    }
    int lo = 0, hi = n - 1;  // y[lo] < target <= y[hi]
    while (hi - lo > 1) {
        const int mid = (lo + hi) / 2;
        (static_cast<double>(y[mid]) < target ? lo : hi) = mid;
    }
    const double ylo = static_cast<double>(y[lo]), yhi = static_cast<double>(y[hi]);
    const double frac = yhi > ylo ? (target - ylo) / (yhi - ylo) : 0.0;
    return x0 + dx * (lo + frac);
}
}  // namespace detail

// BICM mutual information per coded bit at true SNR (dB); NaN for a constellation without a table.
inline double miPerBit(Modulation mod, double snr_db) {
    const float* t = detail::miTable(mod);
    if (!t) return std::numeric_limits<double>::quiet_NaN();
    const double f = (snr_db - bicm_mi::kGridMinDb) / bicm_mi::kGridStepDb;
    if (!(f > 0.0)) return t[0];
    if (f >= bicm_mi::kGridPoints - 1) return t[bicm_mi::kGridPoints - 1];
    const int i = static_cast<int>(f);
    return t[i] + (t[i + 1] - t[i]) * (f - i);
}

// True SNR (dB) at which the constellation carries `mi` per coded bit.
inline double snrForMiDb(Modulation mod, double mi) {
    const float* t = detail::miTable(mod);
    if (!t) return std::numeric_limits<double>::quiet_NaN();
    return detail::inverseUniform(t, bicm_mi::kGridPoints, bicm_mi::kGridMinDb,
                                  bicm_mi::kGridStepDb, mi);
}

// The decision-directed reading of a frame of `mod` at a true SNR, and its inverse (tables of
// dd_evm::expectedReadingDb).
inline double readingAtTrueSnrDb(Modulation mod, double true_snr_db) {
    const auto& t = detail::readingTable(mod);
    if (!t.valid) return std::numeric_limits<double>::quiet_NaN();
    return detail::interpUniform(t.reading_db.data(), detail::kTruePoints, detail::kTrueMinDb,
                                 detail::kTrueStepDb, true_snr_db);
}
inline double trueSnrAtReadingDb(Modulation mod, double reading_db) {
    const auto& t = detail::readingTable(mod);
    if (!t.valid) return std::numeric_limits<double>::quiet_NaN();
    return detail::inverseUniform(t.reading_db.data(), detail::kTruePoints, detail::kTrueMinDb,
                                  detail::kTrueStepDb, reading_db);
}

// One carrier of a frame and one frame's carriers (ultra/types.hpp).
using CarrierReading = ultra::CarrierReading;
using FrameCarriers = ultra::FrameCarrierReadings;

// A frame's carriers on the true-SNR scale: each reading mapped back through the frame
// constellation's decision model, each weight clamped to [0, 1]. usable = the sum of the weights
// (0: nothing to pool).
struct CarrierSnrs {
    std::vector<double> snr_db;
    std::vector<double> weight;
    double usable = 0.0;
};
inline CarrierSnrs trueCarrierSnrs(Modulation frame_mod, const std::vector<CarrierReading>& carriers) {
    CarrierSnrs out;
    if (carriers.empty() || !detail::readingTable(frame_mod).valid) return out;
    out.snr_db.resize(carriers.size());
    out.weight.resize(carriers.size());
    for (size_t k = 0; k < carriers.size(); ++k) {
        out.snr_db[k] = trueSnrAtReadingDb(frame_mod, carriers[k].reading_db);
        out.weight[k] = std::clamp(carriers[k].weight, 0.0, 1.0);
        out.usable += out.weight[k];
    }
    return out;
}

// A transmitter that clips each rung at its own headroom (ultra/peak_control.hpp) gives a frame's
// carriers the clip floor and power gain of the frame's rung; a candidate rung's frames would carry
// its own. On every carrier 1/gamma = 1/theta + 1/D (theta the thermal SNR at the rung's power, D the
// clip's signal-to-distortion ratio, linear), and theta scales with the clip's power gain G:
//
//     1/theta_r = (1/gamma_f - 1/D_f) G_f / G_r,        gamma_r = 1 / (1/theta_r + 1/D_r)
//
// (peak_control::predictEvmAcrossRungsDb's model). It is applied per carrier, BEFORE the mutual
// information is pooled: the pooling is nonlinear, so a shift of the pooled SNR credits carriers a
// filter or a fade erased with what only the live ones gain (BUG-MI-PEAK-CARRY-AFTER-POOLING). A
// carrier at or above the frame's clip floor (scatter around it) has no thermal part left: theta is
// infinite and the carrier reads the target's floor.
struct ClipCarry {
    double inv_sdr_frame = 0.0;           // 1/D_f (0: the frame was not clipped)
    double inv_sdr_target = 0.0;          // 1/D_r
    double gain_frame_over_target = 1.0;  // G_f / G_r, linear power
    bool identity() const {
        return inv_sdr_frame == 0.0 && inv_sdr_target == 0.0 && gain_frame_over_target == 1.0;
    }
};
inline double carryTrueSnrDb(double snr_db, const ClipCarry& c) {
    if (c.identity()) return snr_db;
    const double inv_theta =
        std::max(0.0, std::pow(10.0, -snr_db / 10.0) - c.inv_sdr_frame) * c.gain_frame_over_target;
    const double inv_gamma = inv_theta + c.inv_sdr_target;
    return inv_gamma > 0.0 ? -10.0 * std::log10(inv_gamma) : static_cast<double>(dd_evm::kMaxTrueSnrDb);
}

// The effective SNR (true, dB) of constellation `target` over a frame's carriers, each carried to the
// target rung's clip first. NaN when the constellation has no table or no carrier was usable.
inline float effectiveSnrDb(const CarrierSnrs& c, Modulation target, const ClipCarry& carry = {}) {
    if (!(c.usable > 0.0) || !detail::miTable(target)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    double mi = 0.0;
    for (size_t k = 0; k < c.snr_db.size(); ++k) {
        if (c.weight[k] > 0.0) mi += c.weight[k] * miPerBit(target, carryTrueSnrDb(c.snr_db[k], carry));
    }
    mi /= static_cast<double>(c.snr_db.size());
    return static_cast<float>(snrForMiDb(target, mi));
}

// The frame's effective SNR (true, dB) for every constellation, from its carriers as they are (no
// clip carry; frame_mod: the constellation the frame was sent on, whose decisions produced the
// readings). Unmeasured (NaN) when the frame's constellation has no decision model or no carrier
// was usable.
inline Readings effectiveSnrsDb(Modulation frame_mod, const std::vector<CarrierReading>& carriers) {
    Readings out = unmeasured();
    const CarrierSnrs c = trueCarrierSnrs(frame_mod, carriers);
    if (!(c.usable > 0.0)) return out;
    for (size_t m = 0; m < kCount; ++m) out[m] = effectiveSnrDb(c, kModulations[m]);
    return out;
}
inline Readings effectiveSnrsDb(const FrameCarriers& frame) {
    return effectiveSnrsDb(frame.frame_mod, frame.carriers);
}

}  // namespace effective_snr
}  // namespace ultra
