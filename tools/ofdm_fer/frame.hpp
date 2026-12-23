#pragma once

// One OFDM data frame through the simulated air and the modem's own OFDM receiver (front end,
// LTS, channel estimate, soft bits) into the turbo decoder: decoded or not (docs/design/tools.md,
// ofdm_fer).

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "ofdm_fer/recording.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"

namespace ultra::ofdmfer {

// What every frame of a measurement point shares.
// The noise per carrier the receiver's estimate and soft bits use.
enum class NoiseSource : std::uint8_t {
    Truth,     // what the channel put on each carrier: the noise and the Doppler's ICI, through the
               // IF filter's power response
    Full,      // truth's and the transmitter's distortion, through the frame's mean path
    Read,      // phy::noisePerCarrier, from the frame's LTS
    Flat,      // the LTS difference's mean over the band: one noise for every carrier
    Residual,  // phy::residualNoise from the read noise's estimate, then the frame estimated again
};

// The source's name on the command line and in the table.
const char* noiseName(NoiseSource source);

// The channel estimate the decoder is handed (--estimate): the receiver's own (read); the channel
// itself, from the path's taps and the filters, the ceiling of every estimate (truth, genie.hpp);
// the receiver's with every data cell known, the bound of any data-aided estimate (oracle); the
// receiver's, and on a failure again with the failed decode's own hard decisions as known data
// cells (redecode) or its bits' extrinsic information as soft symbols (resoft).
enum class EstimateSource : std::uint8_t { Read, Truth, Oracle, Redecode, Resoft };
const char* estimateName(EstimateSource source);
// Its part of an outcomes key, empty for read. truth's is /est-path: files keyed /est-truth held a
// channel read off a noiseless copy of the frame, and pair with nothing measured since.
std::string outcomeTag(EstimateSource source);

// Whether a frame's path is recorded: its true channel is the estimate, or carries the distortion.
constexpr bool takesPath(EstimateSource estimate, NoiseSource noise) {
    return estimate == EstimateSource::Truth || noise == NoiseSource::Full;
}

// phy's production frame: phy::kOfdmMemberCells data cells (rx::ofdmDataCode).
inline constexpr std::size_t kProductionCells = phy::kOfdmMemberCells;

struct FrameSetup {
    phy::OfdmGeometry geometry;
    Rung rung;
    std::size_t pilot_spacing;
    std::optional<sim::FadingProfile> fading;  // none: AWGN
    double snr_db;  // per-carrier Es/N0, a cell's power over its noise; with tx, the channel SNR
    phy::ChannelPrior prior;    // the estimate's, unless chosen
    bool choose_prior = false;  // phy::choosePrior's from each frame, the receiver's
    double dial_hz;             // removed exactly: sync is not measured here
    std::optional<sim::IfFilter> if_filter = std::nullopt;  // the receiver's (sim::Receiver)
    NoiseSource noise = NoiseSource::Truth;
    // The FFT window's advance before each body, in samples. Omit for phy::defaultOfdmAdvance.
    std::optional<double> advance = std::nullopt;
    // The receiver's grid placed this many samples late (negative: early) against the truth.
    double lock_error = 0.0;
    std::optional<TxRender> tx = std::nullopt;  // none: phy's frame as modulated
    std::size_t data_cells = kProductionCells;  // the codeword's data cells
    double clock_ppm = 0.0;   // rate error of the recording card, nominal grid at the receiver
    double rx_gain_db = 0.0;  // the receiver's audio gain, ahead of the card's full scale
    EstimateSource estimate = EstimateSource::Read;
    std::size_t observations = phy::kEstimateObservations;  // each cell's estimate's budget
    double extrinsic_scale = 1.0;  // resoft: the extrinsic LLRs' scale before the soft symbols

    phy::OfdmShape shape() const;
};

// The grid and the outcomes' advance column both take the resolved advance.
double windowAdvance(const FrameSetup& setup);

// The frame's codeword: by default v1's production frames, 2592 data cells at every modulation
// (QPSK 8 x 648 air bits, 8PSK 12, 16QAM 16, 32QAM 20, 64QAM 24); --frame-cells another count
// (a tool-only comparison: phy's 2592 stays production). The information is the rate's share in
// whole bytes.
// The |L| bins' lower edges of FrameReliability::bins; the last bin is open above.
inline constexpr std::array<double, 9> kReliabilityEdges = {0.0, 0.5, 1.0, 2.0, 3.0,
                                                            4.0, 6.0, 8.0, 12.0};
inline constexpr std::size_t kReliabilitySums = 4;  // count, wrong, expected errors, log loss

// resoft, a frame's first read (the source attempt): whether it decoded, its decoder's stop
// (fec::DecodeStop's name), whether the re-read ran (a failure the decoder reached with energy),
// and on a re-read the scaled extrinsic LLRs L = A (posterior - input) against the bits sent, by
// |L| bin (kReliabilityEdges): per bin its finite bits, the wrong signs (a tie half), the errors
// their |L| predicts (sum of 1/(1+e^|L|)) and the log loss, sum of ln(1+e^(-t L)) with t = +1 for
// a 0 sent, kReliabilitySums numbers a bin.
struct FrameReliability {
    bool first_decoded = false;
    const char* stop = "NoRead";
    bool attempted = false;
    std::vector<double> bins{};
};

struct FrameResult {
    bool decoded;
    int iterations;
    // The noise per carrier the estimate and the soft bits were given (before --noise residual's
    // own reading), its mean over the band.
    double noise_given = 0.0;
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
    // --estimate truth: each data symbol's error of the receiver's own estimate against the true
    // channel, sum |h^ - h|^2 / sum |h|^2 over its carriers (empty when the estimate was refused).
    std::vector<double> symbol_error{};
    // resoft: the first read and its re-read (FrameReliability); none: the decoder was never
    // reached (NoRead).
    std::optional<FrameReliability> reliability{};
    // The frame's reading as rx's OfdmDecision gives it: the LTS meter (phy::ltsCarrierSnrDb,
    // -inf: the pair unheard) and the first read's soft bits' information per coded bit
    // (phy::bitInformation; NaN: never read).
    double carrier_snr_db = -std::numeric_limits<double>::infinity();
    double bit_information = std::numeric_limits<double>::quiet_NaN();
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
