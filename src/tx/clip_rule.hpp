#pragma once

// The clip ratio and final limit an OFDM rung's frames go on the air at (docs/design/tx.md, The
// clip ratio): a table (ofdmClip), derived by the rule below and re-derived by a test that fails,
// printing the new table, when the transmitter's chain moves it (theClipTableIsTheRulesPick). The
// transmitter is one mechanism at two levels: each data symbol is clipped at C times its envelope
// RMS and projected back on its carriers (kClipPasses, before the band filter; it sets the
// distortion and the PAPR), then the band-filtered key-down is limited and filtered again at L
// times its data envelope's RMS until its PEP is L (limitEnvelope; it makes the PEP deterministic,
// and it cuts the peaks the filter grew back). At a peak-limited transmitter that buys coherent
// power per data cell at the same PEP and costs distortion, which fades with the signal (it is made
// before the channel). Per carrier k of a fade g_k the decoder sees
//     SINR_k = 1 / (1 / (g_k P x) + D / P),
// x the PEP over the noise per cell, P and D the cell's coherent and distortion powers at a unit
// PEP for (C, L). A frame decodes where its carriers' mean BICM information per coded bit clears
// the code's threshold, the same on every channel (docs/design/rate.md), so on a fading channel
// half the frames decode where the median over fades of that mean meets the threshold. The rule
// takes, for each (C, L) of the grids, the x the rung needs on the worse of AWGN and the three
// design channels (base/design_channel.hpp), and picks the pair that needs the least.
//   The limit never corrects a reference below the PEP (limitEnvelope's reference spans: the LTS
// stays as phy built it, as peak control leaves it; a cut would cost the channel and CFO estimates,
// which D, read on the data cells, does not price), and a pair whose limit sits under the LTS's
// own envelope peak (the LTS alone through the filter, the data zeroed) is not a candidate. Only
// where the filter mixes the data into the LTS's last samples is a sample cut, to the PEP. The
// filter still spills the data's correction into the LTS, and the limit lowers the data's coherent
// gain (its Bussgang gain), not the LTS's: the need model assumes the receiver equalizes at the
// data's gain (rx's gain tracking), which the estimate-response check verifies (tx.md, The clip
// ratio).
//   P and D are the transmitter's own: the rung's own frame (kFrameDataCells data cells, a
// member), measureFrames(geometry) seeded payloads through this tx chain (peak control, the band
// filter, the limit), its cells read where the receiver's FFT reads them (dataCellPowers). The
// measurement takes seconds to minutes, so production reads the table, never the rule.

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"

namespace ultra::tx {

// The clip ratios the rule chooses among, and the passes each runs. At 3.0 hardly a symbol is
// clipped: the final limit alone makes the peak.
inline constexpr std::array<double, 11> kClipRatios = {1.0, 1.1, 1.2, 1.3, 1.4, 1.6,
                                                       1.8, 2.0, 2.2, 2.5, 3.0};
inline constexpr int kClipPasses = 4;

// The final limits the rule chooses among, over the data envelope's RMS.
inline constexpr std::array<double, 13> kLimitRatios = {1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6,
                                                        1.7, 1.8, 1.9, 2.0, 2.1, 2.2};

// The transmitter at one (C, L), per carrier in carrier order: a data cell's coherent and
// distortion powers at a unit PEP (dataCellPowersPerCarrier on the limited frame, over L^2 times
// its data envelope's mean power), averaged over kMeasureFrames seeded frames.
struct ClipEffect {
    double clip_ratio;
    double limit;
    std::vector<double> coherent;
    std::vector<double> distortion;
    // The same on each carrier's pilot cells, pooled over the measuring frames (each scaled to
    // its PEP first): the cells a channel estimator reads. They are clipped with the data (rate's
    // meter reads these; its decoder the data's).
    std::vector<double> pilot_coherent;
    std::vector<double> pilot_distortion;
    // The limited frames' worse neighbour, power-averaged over the measuring frames (the sums of
    // adjacentChannelPowers): the mask as an analyzer averaging over the transmission reads it.
    // Not the worst frame: that extreme grows with the frames' count (docs/design/tx.md).
    AdjacentPowers mask_powers;
    double mask_dbc;
    double peak_over_level;  // the limited frame's PEP over L x its data RMS, worst frame
};

// The measuring frames: the rung's own frame shape (kFrameDataCells data cells: the length a
// key-down's limit runs over, one frame in M4 and one member in M5), measureFrames(geometry) seeded
// payloads: the fewest whose pick's need sits within kPickToleranceDb of the best pair's over
// independent seeds (docs/design/tx.md, The clip ratio). A wideband frame is about 53 symbols, a
// 500 Hz one about 151, and the need's spread over payloads is the frame's peaks'.
inline constexpr std::size_t kFrameDataCells = phy::kOfdmMemberCells;
std::size_t measureFrames(const phy::OfdmGeometry& geometry);

// How far a pick's need may sit above the best pair's: the surface is flat near its optimum
// (neighbours within 0.1 dB), so a pick is right when its need is, not its (C, L).
inline constexpr double kPickToleranceDb = 0.05;

// The (C, L) pairs' effects for a geometry (kWideOfdm or kNarrowOfdm), an OFDM rung and a band
// transition (one of kOfdmBandTransitionsHz), C major: every pair whose limit clears the LTS pair's
// envelope peak. Measured on first use and kept; thread-safe, and different keys measure in
// parallel.
const std::vector<ClipEffect>& clipEffects(const phy::OfdmGeometry& geometry, RungCode rung,
                                           double transition_hz);

struct ClipChoice {
    double clip_ratio;
    double limit;  // its final limit, OfdmAirSettings::final_limit
    // Per clipEffects pair, the PEP over the noise per cell the rung needs on the worse of its
    // channels, in dB on clipEffects' unit (infinite where the distortion alone keeps it below its
    // threshold): only the differences mean anything.
    std::vector<double> required_db;
    double least_db;  // the chosen pair's
};

// The clip ratio and limit for an OFDM rung whose code decodes half its frames where the BICM
// information per coded bit is `threshold_information` (0 < it < 1), at band transition
// `transition_hz`: among the pairs whose frame alone keeps its neighbours kMaskMarginDb under the
// mask, the (C, L) that needs the least PEP on the worse of its channels; between equal needs, the
// gentler (larger C, then larger L). least_db is infinite when no pair clears the mask (required_db
// is too for each pair that does not).
ClipChoice ofdmClipChoice(const phy::OfdmGeometry& geometry, RungCode rung,
                          double threshold_information, double transition_hz);

// The band transition for a geometry, chosen over its OFDM rungs (it is the geometry's, not a
// rung's: the filter's support sets a key-down's timing). For each T of kOfdmBandTransitionsHz,
// each rung's ofdmClipChoice; a rung's regret at T is its need there over its least need at any T.
// The T with the least summed regret whose every rung's regret is within kBandRegretLimitDb;
// between equal sums, the wider (the shorter filter).
inline constexpr double kBandRegretLimitDb = 0.4;
struct RungThreshold {
    RungCode rung;
    double information;  // its threshold_information
};
struct BandChoice {
    double transition_hz;           // 0 when no T qualifies
    std::vector<ClipChoice> rungs;  // at the chosen T, in the thresholds' order
    // Per kOfdmBandTransitionsHz entry: the summed regret and the worst rung's (infinite where
    // some rung has no candidate).
    std::vector<double> summed_regret_db;
    std::vector<double> worst_regret_db;
};
BandChoice ofdmBandChoice(const phy::OfdmGeometry& geometry,
                          const std::vector<RungThreshold>& thresholds);

// The transmitter's setting for an OFDM rung on a geometry (kWideOfdm or kNarrowOfdm): the rule's
// pick at the rung's measured AWGN 50 % point, held. nullopt for any other rung or geometry.
struct OfdmClip {
    double clip_ratio;  // OfdmPeakControl::clip_ratio, at kClipPasses
    double limit;       // OfdmAirSettings::final_limit
};
std::optional<OfdmClip> ofdmClip(const phy::OfdmGeometry& geometry, RungCode rung);

}  // namespace ultra::tx
