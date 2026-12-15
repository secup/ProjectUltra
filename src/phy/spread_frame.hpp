#pragma once

// The spread modem's internals, shared by its files (docs/design/phy.md, Spread robust modem):
// the chip code, the frame at baseband, the acquisition and the channel tracking.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

#include "base/design_channel.hpp"
#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "phy/spread.hpp"

namespace ultra::phy::spread {

// A chip's half-sine spans two chips; a slot's reference spans its chips' pulses.
inline constexpr std::size_t kPulseSamples = 2 * kSpreadChipSamples;
inline constexpr std::size_t kReferenceSamples = kSpreadSlotSamples + kSpreadChipSamples;
inline constexpr double kSlotSeconds = static_cast<double>(kSpreadSlotSamples) / kSampleRateHz;

// The chip code of one frame size: each slot's reference (its chips sent as +1: the matched
// filter), the pilot and data slots, and the reference energy, the same for every slot.
struct Code {
    std::size_t air_bits = 0;
    std::size_t slots = 0;
    std::vector<std::size_t> pilots;       // ascending
    std::vector<std::size_t> data;         // in air-bit order
    std::vector<dsp::Complex> references;  // kReferenceSamples per slot
    double reference_energy = 0.0;         // sum |reference|^2 of any slot
};
Code makeCode(std::size_t air_bits);

// The half-sine pulse's autocorrelation over its energy at a lag, 0 past the pulse.
double pulseCorrelation(double lag_samples);

// The frame mixed to baseband at the read's CFO, around its first sample. A slot's reference at
// delay d (receiver samples) and drift (fraction) lies at first + d + slot start x scale x
// (1 + drift), scale = stride / 1024.
struct Baseband {
    std::vector<dsp::Complex> samples;
    std::vector<std::uint8_t> heard;  // per slot: its samples are not all exactly zero
    double origin = 0.0;              // the read's first sample, as an index of `samples`
    double scale = 1.0;
};
void mixFrame(std::span<const dsp::Complex> analytic, const SpreadRead& read,
              std::array<double, 2> reach, std::size_t slots, Baseband& out);
dsp::Complex correlate(const Code& code, const Baseband& frame, std::size_t slot, double delay,
                       double drift);
// A slot's centre in seconds from the frame's first sample, on the receiver's clock.
double slotSeconds(const Baseband& frame, std::size_t slot, double drift);
// A parabola's peak through three equally spaced scores, in steps from the middle (|x| <= 1/2).
double parabolicPeak(double left, double middle, double right);

// The acquisition (spread_search.cpp): the residual CFO, the drift, the paths and the noise of
// one correlation (sigma_y^2), from the pilots.
struct Paths {
    double cfo_hz = 0.0;
    double drift = 0.0;
    std::vector<double> delays;  // receiver samples from the read's first, at most kSpreadMaxPaths
    double noise = 0.0;          // one correlation's noise variance
    bool significant = false;
};

// The acquisition's delay grid: a step of 4 samples leaves a path at most 2 samples off a grid
// point, where the pulse's correlation is 0.9916 (0.073 dB).
inline constexpr double kSearchStep = 4.0;
struct DelayGrid {
    double low = 0.0;
    std::size_t points = 0;
    double delay(std::size_t g) const { return low + kSearchStep * static_cast<double>(g); }
};

// The pilots summed coherently per block: within half the design channel's coherence time,
// 1 / (2 pi sigma_f) with ITU Poor's sigma_f = spread / 2 = 0.5 Hz: 0.159 s, 4 pilots of 32 ms.
inline constexpr double kPilotSeconds = static_cast<double>(kSpreadPilotPeriod) * kSlotSeconds;
inline constexpr std::size_t kBlockPilots = static_cast<std::size_t>(
    1.0 / (4.0 * std::numbers::pi * (kItuPoor.spread_hz / 2.0)) / kPilotSeconds);
static_assert(kBlockPilots == 4);

// Each block's pilots summed coherently at a CFO and drift: blocks x points, from the pilots'
// correlations (pilots x points).
void blockSums(const Code& code, const Baseband& frame, std::span<const dsp::Complex> outputs,
               std::array<double, 2> cfo_drift, std::size_t points,
               std::vector<dsp::Complex>& sums);

// The paths (spread_paths.cpp), from the narrow grid's block sums at the coarse CFO and drift:
// their delays to the sample, whether any stood out of the noise law, the drift read on them.
struct NarrowSearch {
    DelayGrid grid;
    std::vector<dsp::Complex> sums;  // blocks x points
    double cfo_hz = 0.0;
    double drift = 0.0;
    double drift_step = 0.0;  // the coarse search's (0: no drift searched)
};
void findPaths(const Code& code, const Baseband& frame, const NarrowSearch& search, Paths& paths);
// The delays a path may take: the read's timing span plus the design delay either way.
double pathSpanSamples(const SpreadRead& read);
// How far before the read's first sample, and after the frame's nominal end, the acquisition
// reads: the widest delay at the widest drift, and the noise delays past it.
std::array<double, 2> frameReach(const SpreadRead& read, std::size_t slots);
void acquire(const Code& code, const Baseband& frame, const SpreadRead& read, Paths& paths);

// The channel's tracking (spread_track.cpp). Per path, every slot's raw gain (the joint
// least-squares solution of the path outputs, over the reference energy), its noise, and the
// smoothed estimate the soft bits use with its error variance.
struct Track {
    std::size_t paths = 0;
    std::vector<double> coupling;        // paths x paths: pulseCorrelation of the delay differences
    std::vector<dsp::Complex> outputs;   // slots x paths: the paths' correlations, de-rotated
    std::vector<dsp::Complex> raw;       // slots x paths
    std::vector<double> raw_noise;       // per path
    std::vector<double> power;           // per path: mean |gain|^2 over the frame
    std::vector<double> soft;            // per slot: the symbol's evidence, -1..1 (pilots 1)
    std::vector<dsp::Complex> estimate;  // slots x paths
    std::vector<double> estimate_error;  // slots x paths
    double doppler_sigma_hz = 0.0;
    // The smoother's convolutions over the slots, by FFT (spread_track.cpp's workspace).
    std::unique_ptr<dsp::Fft> fft;
    std::vector<dsp::Complex> kernel;          // the kernel's spectrum
    std::vector<dsp::Complex> kernel_squared;  // its square's
    std::vector<dsp::Complex> weights;         // the soft symbols' squares' spectrum
    std::vector<dsp::Complex> work;
    std::vector<dsp::Complex> sums;     // per slot: kernel-weighted soft symbols squared
    std::vector<dsp::Complex> spreads;  // per slot: the same under the kernel squared
};
void startTrack(const Code& code, const Baseband& frame, const Paths& paths, Track& track);
// The Doppler from the pilots alone: the cross-validated smoothing width, read as the Gaussian
// Doppler spread whose mean-squared-error-optimal width it is.
void fitDoppler(const Code& code, Track& track);
// Smooths every path's gains with the current soft symbols: the width is the Doppler fit's
// optimum at the observations' rate, or (refit) the width cross-validated on them.
void smooth(const Code& code, bool refit, Track& track);

}  // namespace ultra::phy::spread
