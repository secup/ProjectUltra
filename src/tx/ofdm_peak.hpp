#pragma once

// Peak control for an OFDM frame (docs/design/tx.md, The OFDM frame on the air; a prototype to
// measure, not yet on the air). The robust path's peak control filters the whole signal and needs
// 1024 samples of silence each side; an OFDM frame has none between its LTS pair and its data, and
// the LTS must stay exactly as phy built it. So each data symbol is processed on its own and
// cyclically: its analytic envelope is clipped, the result is projected back on the symbol's own
// carriers, and its CP is copied from the processed body. Nothing reaches across a symbol, and the
// LTS pair is untouched.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"

namespace ultra::tx {

struct OfdmPeakControl {
    double clip_ratio;  // the clipping level over the symbol's envelope RMS (amplitude)
    int iterations;     // clip-and-project passes; 0 returns the frame as phy built it, exactly
    // After the last pass the whole symbol is scaled by 1/a, a = sum(conj(X) Y) / sum(|X|^2) over
    // its cells: its coherent gain is the LTS's (1), and only the distortion is left, as noise.
    // Once, not after every pass: raising the cells between passes rebuilds the peaks the pass
    // took down. Computed at the transmitter, never signalled.
    bool unit_gain;
};

// The clip levels peak control supports (Codex on 2601e25b): under half the envelope RMS the clip
// erases most of a symbol (and a tiny ratio's float level is zero, its data gone); at 10 x the
// RMS it never clips. Passes 0..50.
inline constexpr double kMinClipRatio = 0.5;
inline constexpr double kMaxClipRatio = 10.0;
inline constexpr int kMaxPeakPasses = 50;
// The passes pull harder as they go: a sample over the level is scaled by (level / magnitude)^s,
// s rising from 1 on the first pass to this on the last. The projection grows part of each peak
// back; pulling past the level answers that growth in fewer passes.
inline constexpr float kLastPassStrength = 2.0F;
constexpr bool isValid(const OfdmPeakControl& control) {
    return control.clip_ratio >= kMinClipRatio && control.clip_ratio <= kMaxClipRatio &&
           control.iterations >= 0 && control.iterations <= kMaxPeakPasses;
}

// `frame`: ofdmModulate's samples for `tables`, the LTS pair then the data symbols. Returns it
// with every data symbol peak-controlled: each pass clips the envelope at clip_ratio times the
// symbol's unclipped envelope RMS, then keeps the symbol's carriers only; after the last, unit_gain
// rescales the symbol. Its pilots are clipped with its data (their distortion is noise to the
// estimate, as the data's is to the decoder): put back each pass, they regrew the peaks. `control`
// isValid. Not scaled to a peak: the caller puts the assembled job's largest envelope at the PEP.
std::vector<float> controlOfdmPeaks(const phy::OfdmTables& tables, std::span<const float> frame,
                                    const OfdmPeakControl& control);

// A rendered frame's data cells Y against phy's own X for the same air bits (Codex on 2601e25b and
// b47adbbc), each carrier k on its own (a filter's response is its gain a_k): the coherent part
// |a_k|^2 sum|X|^2, a_k = sum(Y conj X) / sum|X|^2 over the frame's data symbols, and the total
// sum|Y|^2, the rest the distortion, which helps no decoder. Both are means per data cell over a
// unit cell of the reference, X's pilots (+-1, phy's unit): a QAM payload whose points average
// above or below the constellation's unit mean counts as it is. Accumulated in double from the
// cells on, so a distortion far under the signal is not lost to float cancellation. Both frames
// start at their first LTS symbol; no pilot or no data cell gives zeros.
struct DataCellPowers {
    double coherent;
    double total;
};

// Where a symbol's cells are read: the receiver's FFT window (the body opened
// phy::defaultOfdmAdvance samples early, inside the CP: what a decoder pays for), or the body
// itself (a0, a labelled diagnostic: it scores samples no receiver reads, and would select against
// a taper or a filter tail that changes only those; Codex on WOLA's split taper).
enum class CellAperture : std::uint8_t { Receiver, Body };

DataCellPowers dataCellPowers(const phy::OfdmTables& tables, std::span<const float> rendered,
                              std::span<const float> reference,
                              CellAperture aperture = CellAperture::Receiver);

// The same per carrier, in carrier order: each carrier's coherent and total powers per data cell
// on it, over the same unit (a carrier with no data cell gives zeros). The decoder pays each
// carrier's own SINR (the clip rule's model), so a distortion that is not flat across the band
// counts where it lands.
std::vector<DataCellPowers> dataCellPowersPerCarrier(
    const phy::OfdmTables& tables, std::span<const float> rendered,
    std::span<const float> reference, CellAperture aperture = CellAperture::Receiver);

// Per carrier, the raw sums over one role's cells of a frame's data symbols: sum(Y conj X),
// sum|X|^2, sum|Y|^2 and the cells, with the reference's mean pilot power (the unit). Raw, so
// several frames' sums pool before a ratio is formed: a carrier holds a handful of pilots a frame,
// and |a|^2 read from so few cells is biased up by the distortion.
struct CarrierCellSums {
    std::vector<std::complex<double>> cross;
    std::vector<double> px;
    std::vector<double> py;
    std::vector<std::size_t> cells;
    double unit = 0.0;
};

// Zeroed sums over `carriers` carriers.
CarrierCellSums carrierCellSums(std::size_t carriers);
// Cell (x sent, y read) into carrier k's sums.
void addCell(CarrierCellSums& sums, std::size_t k, std::complex<double> x, std::complex<double> y);

// The pilots' sums (phy::kPilotCell): the cells a channel estimator reads.
CarrierCellSums pilotCellSumsPerCarrier(const phy::OfdmTables& tables,
                                        std::span<const float> rendered,
                                        std::span<const float> reference,
                                        CellAperture aperture = CellAperture::Receiver);

// A symbol's cells as the receiver's FFT sees them, before any channel: the window at `aperture`
// of symbol `symbol` of `frame` (0 and 1 the LTS pair, then the data symbols), at each carrier's
// bin, in carrier order. The receiver's window is the body shifted cyclically within the CP, so on
// an exactly cyclic symbol each cell turns by the same phase in a rendering and its reference.
std::vector<dsp::Complex> symbolCells(const phy::OfdmGeometry& geometry,
                                      std::span<const float> frame, std::size_t symbol,
                                      CellAperture aperture = CellAperture::Receiver);

}  // namespace ultra::tx
