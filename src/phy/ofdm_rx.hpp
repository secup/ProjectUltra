#pragma once

// The fast waveform's receiver (docs/design/phy.md, OFDM: Demodulation, Channel estimate, Soft
// bits): a frame's cells read from the analytic signal, what its LTS pair says, the channel
// estimate and the soft symbols.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy {

// Where a frame's symbols sit in the analytic span: symbol s (the LTS pair first) starts, CP
// included, at first + s * stride, the stride being symbolSamples at the session's clock ratio;
// the CFO to mix them down by; and how many samples before each symbol's body its FFT window
// opens. For nominal stride the receiver uses defaultOfdmAdvance (docs/design/phy.md).
// The default below is a literal zero for a window at the body.
struct OfdmGridRead {
    double first;
    double stride;
    double cfo_hz;
    double backoff = 0.0;
};

// A frame's received cells, symbol-major (the LTS pair, then the data symbols), one per carrier:
// each symbol's FFT with its window's start removed as a phase ramp, so a cell is the sent one
// times the channel at a common phase for the whole frame. A symbol the span does not hold, or
// whose samples are all zero (heardSymbol), is unheard and its cells are 0.
struct OfdmCells {
    std::size_t carriers = 0;
    std::vector<dsp::Complex> y;
    std::vector<std::uint8_t> heard;  // per symbol

    std::size_t symbols() const { return heard.size(); }
    dsp::Complex at(std::size_t symbol, std::size_t carrier) const {
        return y[symbol * carriers + carrier];
    }
};

// One geometry's FFT and window, built once and reused frame after frame.
class OfdmFrontEnd {
   public:
    explicit OfdmFrontEnd(const OfdmGeometry& geometry);

    // The cells of `symbols` symbols. The CFO's phase is counted from the frame's first sample.
    void read(const OfdmGridRead& grid, std::span<const dsp::Complex> analytic, std::size_t symbols,
              OfdmCells& cells);

    // Symbol s's cells into `cells` (sized for it) from its FFT window, which opens at sample
    // `start` of the grid's coordinates (`window` its fft_size samples): what read and
    // OfdmGridReader both do, so a symbol reads alike whichever reads it. An all-zero window is
    // unheard and runs no FFT.
    void readSymbol(const OfdmGridRead& grid, std::size_t s, std::size_t start,
                    std::span<const dsp::Complex> window, OfdmCells& cells);

    // Where symbol s's FFT window opens in the grid's coordinates (it may be negative).
    double windowStart(const OfdmGridRead& grid, std::size_t s) const;

    const OfdmGeometry& geometry() const { return geometry_; }
    // FFTs run since construction: the budget's count (docs/design/rx.md, OFDM step 6).
    std::size_t transforms() const { return transforms_; }

   private:
    OfdmGeometry geometry_;
    dsp::Fft fft_;
    std::vector<dsp::Complex> work_;
    std::size_t transforms_ = 0;
};

// One frame's grid read as its stream arrives: each symbol's FFT once, as soon as its whole
// window has arrived, all at the grid's one phase reference, so a stream pushed in any pieces
// reads the cells OfdmFrontEnd::read reads at once (docs/design/rx.md, OFDM step 6: two grids at
// most, each symbol's FFT once). Symbols are decided in order; a candidate reads its own prefix.
// The front end is borrowed: it must outlive the reader, and serve one reader at a time.
class OfdmGridReader {
   public:
    OfdmGridReader(OfdmFrontEnd& front_end, const OfdmGridRead& grid, std::size_t symbols);

    // `stream` holds the grid's samples [offset, offset + stream.size()), everything the caller
    // keeps so far. Every next symbol before `through` whose window now lies wholly in it is read;
    // one whose window opened before 0 or before `offset` (samples no longer kept) is unheard.
    // `through` lets a probe read the LTS pair alone and the rest later, each FFT still once.
    void extend(std::span<const dsp::Complex> stream, std::size_t offset,
                std::size_t through = std::numeric_limits<std::size_t>::max());
    // No more samples come: every symbol not yet decided is unheard.
    void finish();

    // Symbols decided so far (read, or unheard), in order from the first LTS symbol.
    std::size_t decided() const { return decided_; }
    const OfdmGridRead& grid() const { return grid_; }
    // The first `symbols` symbols' cells (at most decided()), for a candidate of that length.
    OfdmCells prefix(std::size_t symbols) const;
    // The symbols the grid was made for.
    std::size_t symbols() const { return cells_.heard.size(); }

   private:
    OfdmFrontEnd* front_end_;
    OfdmGridRead grid_;
    OfdmCells cells_;
    std::size_t decided_ = 0;
};

// What the LTS pair says. Its two symbols, a stride apart, carry the same cells: their rotation
// is the residual CFO, their mean the channel at the pair's centre, their difference the noise
// plus the channel's own change over one stride.
struct LtsReading {
    bool heard = false;  // both symbols heard; nothing else is read otherwise
    // The rotation has an angle: both symbols heard and the pair's resultant nonzero (a cancelling
    // sum has none). Carried apart from its error, which may be 0 (a perfectly coherent pair has
    // a well-defined angle and no scatter): validity never rests on the error's sign. Without it
    // the residual and its error are NaN and nothing is significant; the channel and the
    // difference below are still read (the noise floor needs no rotation).
    bool rotation_valid = false;
    double residual_hz = std::numeric_limits<double>::quiet_NaN();
    double residual_sigma_hz = std::numeric_limits<double>::quiet_NaN();  // delta method
    // Rayleigh, then |residual| strictly beyond kResidualSignificance standard errors: a measured
    // 0 is never significant, a coherent pair's nonzero rotation (error 0) always.
    bool significant = false;
    // Per carrier, with the pair de-rotated by the reading: the mean over the LTS cell (the channel
    // at the pair's centre, noise sigma^2 / 2) and |y1 - y0|^2 / 2, whose mean is
    // sigma^2 + (1 - R_t(stride)) |H|^2 (the fit's lost degree of freedom restored).
    std::vector<dsp::Complex> channel;
    std::vector<double> difference;
    // The pair as received, whatever its rotation: sum y1 conj(y0) over the band, unweighted, and
    // each carrier's (|y0|^2 + |y1|^2) / 2. The LTS meter reads these (ltsCarrierSnrDb).
    std::complex<double> correlation{};
    std::vector<double> power;
};

// The pair's rotation is fitted with each carrier weighted by 1 / its noise read from the fit
// before (noisePerCarrier), the first fit bounding each carrier's say to one carrier's worth: a
// bounded iteration of at most kLtsFits fits, ending early when the weights repeat (the reading
// is the last fit's, consistent with that fit; no convergence is promised). A flat reading gives
// the plain unweighted fit; the whole band's reading is less sensitive to a carrier of
// independently redrawn QRM, in the tested regime. A steady tone, coherent across the pair, is
// not covered (docs/design/phy.md). Cells of another shape, LTS cells of another count, or a
// stride that is not finite and positive give no reading (heard false).
inline constexpr int kLtsFits = 4;
LtsReading readLts(const OfdmCells& cells, std::span<const dsp::Complex> lts, double stride);

// The noise per bin on each carrier, from the LTS pair's difference: sigma_k^2 plus the channel's
// motion over one stride, which only a Doppler reading can take out (docs/design/phy.md). One
// frame gives a carrier one exponential reading (two real degrees of freedom), so the band is cut
// where its readings are significantly not flat and each carrier reads its piece's mean
// (circular binary segmentation: the likeliest run of carriers unlike the rest of a piece is cut
// out when flat noise would give its share with probability under kNoiseTail each side,
// Bonferroni over the piece's runs): the whole band when the noise is flat, the passband apart
// from an IF filter's skirts, one carrier under a carrier of QRM. Empty when the pair was not
// heard or its difference cannot be read (a reading not finite or negative, or a sum that is not
// finite): the frame has no noise reading, which is not a reading of zero (digital silence is).
std::vector<double> noisePerCarrier(const LtsReading& lts);

// The LTS meter (rx.md, OFDM step 4): the band's signal per bin over its noise per bin, in dB, from
// the pair's reading and its noise N_c (noisePerCarrier). The band's signal P = sum |H_c|^2 is read
// from the pair's correlation Z, whose rotation it never needs: E|Z|^2 = P^2 + 2 sum N_c |H_c|^2 +
// sum N_c^2 and E power_c = |H_c|^2 + N_c, so P^2 reads |Z|^2 - 2 sum N_c power_c + sum N_c^2. The
// pair's mean at the fitted rotation cannot: the rotation fitted to the pair's own noise aligns
// it, which read as signal (|Z| / 2 of it at no signal, about 0.89 sqrt(N_c) sigma^2: a -9.4 dB
// floor wideband, -7.1 dB at 500 Hz). -inf with the pair unheard, no noise reading for every
// carrier, or P^2 read at or below 0 (no signal shown).
double ltsCarrierSnrDb(const LtsReading& lts, std::span<const double> noise);

// The same segmentation over several readings per carrier: sums[k] the sum of carrier k's
// counts[k] exponential readings of its noise, the share's law Beta(K_in, K - K_in) over the
// readings' counts. Each carrier reads its piece's mean per reading, less the piece's share of
// `known` (per carrier, a part of the readings' sum that is not noise; none if empty), at least 0.
// Empty when the spans differ in size or are empty, a sum or known part is not finite or is
// negative, a count is 0, the counts total more than kMaxNoiseReadings, or the sums' or the
// known parts' total is not finite, or there are more than kMaxNoiseCarriers carriers (the
// search over pieces is quadratic in them: 21 and 59 here).
inline constexpr std::size_t kMaxNoiseCarriers = 256;

// Per carrier, the mean noise and the number of readings in its piece. Both vectors
// are empty on invalid inputs. The LTS pair supplies one reading per carrier.
struct NoiseReading {
    std::vector<double> noise;
    std::vector<std::size_t> readings;
};
NoiseReading segmentedReading(std::span<const double> sums, std::span<const std::size_t> counts,
                              std::span<const double> known = {});
NoiseReading ltsNoiseReading(const LtsReading& lts);

// The most readings segmentedReading takes over a band: 2^20, more than any frame's pilot and spare
// cells (a frame carries at most kMaxOfdmAirBits, at least 2 a cell); the share's law costs up to
// that many terms per tail, two tails a piece, at most 2N - 1 pieces.
inline constexpr std::size_t kMaxNoiseReadings = std::size_t{1} << 20U;

// Two-sided 0.27 % (kResidualSignificance's convention): a share of a part's noise sum this
// improbable says the noise is not flat across it.
inline constexpr double kNoiseTail = 0.00135;

// P(Beta(inside, total - inside) <= share): the law of the share of `total` independent
// exponential readings' sum that `inside` of them hold, and its log, summed where the tail is
// small (exact far under the smallest double; an upper tail is logShareCdf(total - inside, total,
// 1 - share)). Defined for any counts: inside 0 holds no share (CDF 1), inside >= total all of it
// (CDF 0 below a share of 1); a NaN share gives NaN. Exposed for tests.
double logShareCdf(std::size_t inside, std::size_t total, double share);
double shareCdf(std::size_t inside, std::size_t total, double share);

// The channel model the interpolation assumes: ITU-R F.1487's Gaussian Doppler spectrum of two-
// sigma spread doppler_hz, R_t(dt) = exp(-(pi s dt)^2 / 2), and about the frame's mean delay a
// uniform delay profile of the channel's RMS delay spread, width W = sqrt(12) delay_rms_s,
// R_f(df) = sinc(df W). Each is its reading's upper bound, or the design channel's before a
// reading resolves. The RMS, not the paths' span: two equal paths tau apart (ITU's channels) need
// W = sqrt(3) tau, and W = tau left the estimate 2-10 times its own error figure
// (docs/design/phy.md).
struct ChannelPrior {
    double doppler_hz;
    double delay_rms_s;
};

// ITU Poor: 1 Hz, two equal paths 2 ms apart.
inline constexpr ChannelPrior kDesignChannel{.doppler_hz = 1.0, .delay_rms_s = kDesignDelayS / 2.0};

// The observations each cell's estimate draws on, the ones the model correlates most with it: a
// CPU budget, a Cholesky of this size per cell (6 ms a 653 ms wideband frame on an M-series Mac).
// 16 and 24 left 20-60 % more error at 25 dB on ITU Moderate and Poor; 32 is within 10 % of 24
// on every channel at 10 dB.
inline constexpr std::size_t kEstimateObservations = 32;

// A data cell's symbol as a decode of the frame knows it: its mean and its variance about the
// mean (0: known exactly, as an accepted block's re-encoded cells are).
struct DataSymbol {
    dsp::Complex mean;
    float variance = 0.0F;
};

// What the estimate needs besides the frame's cells: the LTS reading, each carrier's noise per
// bin, the prior and the stride in samples.
struct ChannelInputs {
    const LtsReading* lts;
    std::span<const double> noise;
    ChannelPrior prior;
    double stride;
    std::size_t observations = kEstimateObservations;
    // The prior the frame's prediction error fits best (choosePrior's `fit`,
    // ofdm_prior_choice.hpp), where narrower than `prior` in a term: estimateChannel regresses its
    // estimate on the channel as this prior describes it, and residualNoise prices its residuals'
    // predicted error under it. None: the estimate and the residuals as `prior` gives them.
    std::optional<ChannelPrior> fit = std::nullopt;
    // Each data cell's symbol where a decode knows it (the tables' data cell order), observed as
    // a pilot is (docs/design/phy.md, Data-aided estimate); each data cell's own estimate leaves
    // its own observation out. Empty: the pilots, spares and LTS pair alone.
    std::span<const DataSymbol> data = {};
};

// The physical domain a frame's prior and stride are read in (channelInputsFit). ITU-R F.1487's
// worst conditions (high latitude, disturbed) are 7 ms and 30 Hz; the bounds leave room above
// both and keep every correlation's argument finite. A stride is the geometry's symbol within
// 1 %: an input domain, 20 times the physical bound on two cards' offset
// (sync::ClockTracker::kMaxPlausibleSlope, 500 ppm).
inline constexpr double kMaxPriorDopplerHz = 50.0;
inline constexpr double kMaxPriorDelayRmsS = 0.05;
inline constexpr double kMaxStrideOffset = 0.01;

// Whether `inputs` fit the tables and cells, checked in every build before estimateChannel and
// residualNoise read anything: the cells hold the tables' carriers, at least the LTS pair and no
// more data symbols than the tables' roles, y sized to them, every heard symbol's cells finite
// (an unheard symbol's are never read); the LTS reading is present, heard, with a finite channel
// per carrier; a noise per carrier, each finite and at least 0 (0 is digital silence); a prior in
// [0, kMaxPriorDopplerHz] and [0, kMaxPriorDelayRmsS]; a stride within kMaxStrideOffset of the
// geometry's symbol.
bool channelInputsFit(const OfdmTables& tables, const OfdmCells& cells,
                      const ChannelInputs& inputs);

// The channel at every cell of the data symbols (symbol-major, one per carrier) and the error
// variance of each estimate, the Wiener formula's P - w^T r, for the soft bits.
struct ChannelEstimate {
    std::vector<dsp::Complex> h;
    std::vector<double> error;
    double power = 0.0;         // the frame's mean channel power per cell, the prior's P
    double mean_delay_s = 0.0;  // removed before the interpolation and restored after
};

// Two-sided Wiener interpolation over the frame, time and frequency together, from the LTS pair's
// mean and every heard pilot and spare cell. Joint, not one axis after the other: a separable
// estimate's second stage takes the first stage's errors as independent across carriers, which
// they are not on a fading channel, and reported a fraction of its true error.
// False, the estimate emptied, when the inputs do not fit (channelInputsFit).
[[nodiscard]] bool estimateChannel(const OfdmTables& tables, const OfdmCells& cells,
                                   const ChannelInputs& inputs, ChannelEstimate& estimate);

// The noise per carrier where the data is: each pilot and spare cell of the data symbols
// predicted by the estimate from every other observation (leave one out); its residual's power
// less the prediction's own error variance reads the cell's noise and whatever else moves with the
// data (an IF filter's skirt distortion) that the LTS pair cannot see, pooled across carriers
// by segmentedReading, then pooled with inputs.noise (the LTS reading) where the two agree, the LTS
// reading where the residuals' is significantly lower (a cut carrier, whose prediction error is
// priced at the band's power) and the residuals' where it is significantly higher, each weighed
// by the readings behind it (Beta(k_r, k_l), kNoiseTail a side). The predictions weigh each
// carrier by the noise read before: the LTS reading first, then the residuals' own reading, at
// most kResidualPasses passes, ending early when it repeats; the last pass is the reading. The
// passes are bounded, not convergent: they can alternate between two readings,
// and the reading is then whichever side the last pass falls on. A carrier the LTS pair read
// clean but whose data symbols are not (QRM keyed after the pair) is weighted as clean in the first
// pass, and its neighbours' predictions lean on it; the next pass, told its noise, no longer do.
// The LTS reading bounds the noise reading only: the frame's next estimate refits its power, delay
// and weights, so its soft bits may still be more confident than the first's. The residuals hold
// any distortion that moves with the data; a caller adding a distortion term of its own counts it
// twice.
// Measured (QRM 40 dB over the noise after the LTS pair, ITU Good 15 dB, the other carriers'
// estimate error over 20 frames): one pass x1.31 wideband and x7.6 at 500 Hz (7 frames of 20
// over 3x), two x1.01 and x1.35, three x1.01 and x1.14 (none), six the same as three.
inline constexpr int kResidualPasses = 3;

struct ResidualNoise {
    std::vector<double> noise;  // per carrier; empty: no reading (inputs that do not fit, or a
                                // residual that is not finite)
    std::size_t uncovered = 0;  // carriers with no heard pilot or spare cell: they keep
                                // inputs.noise, and the rest are segmented as neighbours across
};
// What a residual reading covered: no carrier (no reading, or every carrier keeps the LTS
// reading: the frame is read as with the LTS alone), some, or every carrier.
enum class ResidualCoverage : std::uint8_t { None, Partial, Full };
inline ResidualCoverage coverageOf(const ResidualNoise& residual, std::size_t carriers) {
    if (carriers == 0 || residual.noise.size() != carriers || residual.uncovered >= carriers)
        return ResidualCoverage::None;
    return residual.uncovered == 0 ? ResidualCoverage::Full : ResidualCoverage::Partial;
}

ResidualNoise residualNoise(const OfdmTables& tables, const OfdmCells& cells,
                            const ChannelInputs& inputs);

// A frame's evidence before its bits: each data cell's matched-filter statistic
// (constellation.hpp), by data index. Receptions of one frame add theirs (maximum-ratio combining,
// exact for a known channel), which needs a resend to carry bit-identical cells. A cell of an
// unheard symbol holds none (z = g = 0).
struct OfdmSoftCells {
    std::vector<CellStatistic> cells;

    void add(const OfdmSoftCells& other);  // nothing added from a read of another size
};

// A cell's rounding, relative to its power: the receiver's float arithmetic rounds at FLT_EPSILON
// and an FFT's error grows with log2 N, so no noise reading below this share of the power can be
// told from arithmetic. It floors every noise the estimate and the soft bits use: a digital
// loopback's identical LTS pair reads a noise of exactly 0, and the Wiener solve and v would
// divide by it.
double cellRounding(const OfdmGeometry& geometry);

// What each cell's noise is made of: its carrier's noise per bin and the distortion delta, a
// share of the cell's own power (phy.md, Channel estimate).
struct CellNoise {
    std::span<const double> per_carrier;
    double distortion = 0.0;
};

// The data cells' statistics from one read: v = noise_k + delta |H^|^2 + eps per cell, at least
// cellRounding |H^|^2; a cell with neither channel nor noise (v = 0) is an erasure (z = g = 0).
// Inputs that do not fit the tables and cells (an estimate estimateChannel refused, so empty, or
// of another frame's size) leave every cell an erasure. The tables are taken as ofdmTables made
// them (their roles index the constellation's cells), not checked.
void ofdmSoftCells(const OfdmTables& tables, const OfdmCells& cells,
                   const ChannelEstimate& estimate, const CellNoise& noise, OfdmSoftCells& soft);

// The frame's air-bit LLRs (llrs.size() == air_bits; positive: 0). The last data cell's bits past
// the air bits are sent as 0: its points carrying a 1 there are left out, not marginalised. Sizes
// that do not fit the tables give every LLR 0 (erasures).
void ofdmLlrs(const OfdmTables& tables, const OfdmSoftCells& soft, std::span<float> llrs);

}  // namespace ultra::phy
