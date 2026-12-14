#pragma once

// One OFDM data frame through the simulated air and the modem's own OFDM receiver (front end,
// LTS, channel estimate, soft bits) into the turbo decoder: decoded or not (docs/design/tools.md,
// ofdm_fer).

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::ofdmfer {

// What every frame of a measurement point shares.
// The noise per carrier the receiver's estimate and soft bits use.
enum class NoiseSource : std::uint8_t {
    Truth,     // what the channel put on each carrier: the noise and the Doppler's ICI, through the
               // IF filter's power response
    Read,      // phy::noisePerCarrier, from the frame's LTS
    Flat,      // the LTS difference's mean over the band: one noise for every carrier
    Residual,  // phy::residualNoise from the read noise's estimate, then the frame estimated again
};

// The source's name on the command line and in the table.
const char* noiseName(NoiseSource source);

// --tx-clip: the frame as the transmitter renders it (tx::ofdmFrameOnAir): peak-controlled by
// `control` (iterations 0: none), through the in-band filter `taps`. Its noise is then referenced
// to the rendered envelope's peak, the channel SNR scale (sim/noise.hpp: PEP over the noise in
// 3 kHz), and the receiver's grid takes the filter's delay, (taps - 1) / 2, exactly.
struct TxRender {
    tx::OfdmPeakControl control;
    std::vector<float> taps;
};

// phy's production frame: 2592 data cells (airBitsOf).
inline constexpr std::size_t kProductionCells = 2592;

struct FrameSetup {
    phy::OfdmGeometry geometry;
    Rung rung;
    std::size_t pilot_spacing;
    std::optional<sim::FadingProfile> fading;  // none: AWGN
    double snr_db;  // per-carrier Es/N0, a cell's power over its noise; with tx, the channel SNR
    phy::ChannelPrior prior;  // the estimate's
    double dial_hz;           // removed exactly: sync is not measured here
    std::optional<sim::IfFilter> if_filter = std::nullopt;  // the receiver's (sim::Receiver)
    NoiseSource noise = NoiseSource::Truth;
    // The FFT window's advance before each symbol's body, in samples; none: the centre of the CP
    // the design delay leaves free.
    std::optional<double> advance = std::nullopt;
    // The receiver's grid placed this many samples late (negative: early) against the truth.
    double lock_error = 0.0;
    std::optional<TxRender> tx = std::nullopt;  // none: phy's frame as modulated
    std::size_t data_cells = kProductionCells;  // the codeword's data cells
    double clock_ppm = 0.0;  // rate error of the recording card, nominal grid at the receiver
};

// The FFT window's advance a setup reads with: its own, else the centre of the CP the design delay
// (2 ms) leaves free, floored (0 wideband, 48 at 500 Hz). The one resolver: the grid and the
// outcomes' advance column both take it.
double windowAdvance(const FrameSetup& setup);

// The frame's codeword: by default v1's production frames, 2592 data cells at every modulation
// (QPSK 8 x 648 air bits, 8PSK 12, 16QAM 16, 32QAM 20, 64QAM 24); --frame-cells another count
// (a tool-only comparison: phy's 2592 stays production). The information is the rate's share in
// whole bytes.
std::size_t airBitsOf(const Rung& rung, std::size_t cells = kProductionCells);
std::size_t infoBitsOf(const Rung& rung, std::size_t cells = kProductionCells);

struct FrameResult {
    bool decoded;
    int iterations;
    // --noise residual: whether the residuals gave a reading covering at least one carrier
    // (otherwise the frame was read with the LTS reading alone), the carriers that had no residual
    // (they keep the LTS reading) and the reading's mean over the carriers of its rise above the
    // LTS reading, in dB.
    bool residual_read = false;
    std::size_t uncovered = 0;
    double residual_rise_db = 0.0;
    // With tx: the data cells' coherent power over the noise per bin as delivered, in dB (the
    // clip's gain and the filter's response per carrier inside it), and their distortion (the
    // rest of their power) over that coherent power, in dB: what decodes, and what is noise.
    double es_n0_db = 0.0;
    double evm_db = 0.0;
};

// Builds the setup's tables and codec once; run() is then a function of the seed alone.
class FrameRunner {
   public:
    explicit FrameRunner(const FrameSetup& setup);
    ~FrameRunner();
    FrameRunner(const FrameRunner&) = delete;
    FrameRunner& operator=(const FrameRunner&) = delete;

    FrameResult run(std::uint64_t seed);

   private:
    struct State;
    FrameSetup setup_;
    std::unique_ptr<State> state_;
};

}  // namespace ultra::ofdmfer
