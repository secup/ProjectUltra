#include "tx/clip_rule.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

#include "base/splitmix64.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_need.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

// The measuring frames per geometry (measureFrames; docs/design/tx.md, The clip ratio).
constexpr std::size_t kWideMeasureFrames = 16;
constexpr std::size_t kNarrowMeasureFrames = 4;

// The table: the rule's pick per OFDM rung, rungs kFirstOfdmRung up, at each rung's AWGN 50 %
// point (theClipTableIsTheRulesPick re-derives it and prints it when the chain moves it).
constexpr std::uint8_t firstOfdmRung() {
    for (const Rung& rung : kRungs)
        if (rung.waveform == Waveform::Ofdm) return rung.code.value;
    return 0;
}
constexpr std::size_t ofdmRungCount() {
    std::size_t count = 0;
    for (const Rung& rung : kRungs)
        count += rung.waveform == Waveform::Ofdm ? 1 : 0;
    return count;
}
constexpr std::uint8_t kFirstOfdmRung = firstOfdmRung();
constexpr std::array<OfdmClip, 10> kWideClips = {{
    {1.2, 1.6},
    {1.4, 1.6},
    {1.4, 1.6},
    {1.6, 1.8},
    {1.6, 1.8},
    {1.8, 2.0},
    {1.8, 2.0},
    {2.0, 2.2},
    {2.0, 2.2},
    {2.0, 2.2},
}};
constexpr std::array<OfdmClip, 10> kNarrowClips = {{
    {1.2, 1.2},
    {1.4, 1.4},
    {1.6, 1.4},
    {1.6, 1.4},
    {2.2, 1.6},
    {2.0, 1.8},
    {2.2, 1.8},
    {2.5, 2.0},
    {2.5, 2.0},
    {2.5, 2.2},
}};
static_assert(kWideClips.size() == ofdmRungCount() && kNarrowClips.size() == ofdmRungCount());

// The measuring frame's air bits: SplitMix64 from kMeasureSeed, so its envelope is a payload's,
// not a pattern's.
constexpr std::uint64_t kMeasureSeed = 0x636C6970;  // "clip"

// One rung's frame on one band, as the measurement renders it.
struct MeasuringFrame {
    const phy::OfdmGeometry& geometry;
    const phy::OfdmTables& tables;
    std::span<const float> taps;
};

// The LTS alone through the filter (the data of the peak-controlled frame zeroed): its envelope
// peak. The payload's spill at the junction is the limit's to cut (limitEnvelope), not the
// screen's to read.
double isolatedLtsPeak(std::vector<float> controlled, std::size_t lts_samples,
                       std::span<const float> taps) {
    std::fill(controlled.begin() + static_cast<std::ptrdiff_t>(lts_samples), controlled.end(),
              0.0F);
    return envelopePeak(filterBand(controlled, taps).samples);
}

ClipEffect emptyEffect(double clip, double limit, const phy::OfdmGeometry& geometry) {
    return {.clip_ratio = clip,
            .limit = limit,
            .coherent = std::vector<double>(geometry.carriers, 0.0),
            .distortion = std::vector<double>(geometry.carriers, 0.0),
            .pilot_coherent = std::vector<double>(geometry.carriers, 0.0),
            .pilot_distortion = std::vector<double>(geometry.carriers, 0.0),
            .mask_powers = {},
            .mask_dbc = -std::numeric_limits<double>::infinity(),
            .peak_over_level = 0.0};
}

CarrierCellSums emptySums(const phy::OfdmGeometry& geometry) {
    return {.cross = std::vector<std::complex<double>>(geometry.carriers),
            .px = std::vector<double>(geometry.carriers, 0.0),
            .py = std::vector<double>(geometry.carriers, 0.0),
            .cells = std::vector<std::size_t>(geometry.carriers, 0),
            .unit = 0.0};
}

// A frame's pilot sums into the pair's pool, its rendering scaled to unit PEP (the reference is
// the same scale every frame, so its unit is too).
void addPilots(const CarrierCellSums& frame, double pep, CarrierCellSums& pool) {
    for (std::size_t c = 0; c < pool.cross.size(); ++c) {
        pool.cross[c] += frame.cross[c] / pep;
        pool.px[c] += frame.px[c];
        pool.py[c] += frame.py[c] / (pep * pep);
        pool.cells[c] += frame.cells[c];
    }
    pool.unit = frame.unit;
}

// The pooled pilots' coherent and distortion powers per pilot cell, on the reference's unit: the
// least-squares gain over every measuring frame's pilots, then the rest.
void finishPilots(const CarrierCellSums& pool, ClipEffect& effect) {
    for (std::size_t c = 0; c < pool.cross.size(); ++c) {
        if (pool.cells[c] == 0 || pool.px[c] <= 0.0 || pool.unit <= 0.0) continue;
        const double cells = static_cast<double>(pool.cells[c]);
        const double coherent = std::norm(pool.cross[c]) / pool.px[c] / cells / pool.unit;
        effect.pilot_coherent[c] = coherent;
        effect.pilot_distortion[c] = std::max(pool.py[c] / cells / pool.unit - coherent, 0.0);
    }
}

// One seeded frame's contribution to every candidate pair's sums: per clip ratio, the frame as
// ofdmFrameOnAir renders it, before G (only ratios are read), then limited at each L as a
// key-down is (its cells at its PEP, the level within kLimitTolerance; where the frame never
// reaches it, under, and P a lower bound). The candidates are the first frame's; a later frame
// adds to them, and drops a pair whose L its own data RMS puts under the LTS's own peak (the
// screen holds on every measuring frame, so the set does not depend on the payloads' order: Codex
// on cb5a98ca).
void addFrame(const MeasuringFrame& m, std::span<const float> reference, bool first,
              std::vector<ClipEffect>& effects, std::vector<CarrierCellSums>& pilots) {
    const std::size_t symbol = phy::symbolSamples(m.geometry);
    const std::size_t data_samples = phy::dataSymbols(m.tables.shape) * symbol;
    const std::size_t lts_samples = ltsSamples(m.geometry);
    std::size_t pair = 0;
    for (const double clip : kClipRatios) {
        std::vector<float> controlled = controlOfdmPeaks(
            m.tables, reference,
            {.clip_ratio = clip, .iterations = kClipPasses, .unit_data_gain = true});
        const BandFiltered frame = filterBand(controlled, m.taps);
        const double rms = dataEnvelopeRms(frame.samples, frame.lead + lts_samples, data_samples);
        const double lts_peak = isolatedLtsPeak(std::move(controlled), lts_samples, m.taps) / rms;
        for (const double limit : kLimitRatios) {
            if (first && limit >= lts_peak) {
                effects.push_back(emptyEffect(clip, limit, m.geometry));
                pilots.push_back(emptySums(m.geometry));
            }
            if (pair >= effects.size() || effects[pair].clip_ratio != clip ||
                effects[pair].limit != limit)
                continue;
            if (limit < lts_peak) {
                effects.erase(effects.begin() + static_cast<std::ptrdiff_t>(pair));
                pilots.erase(pilots.begin() + static_cast<std::ptrdiff_t>(pair));
                continue;
            }
            std::vector<float> limited = frame.samples;
            const double pep = limit * rms;
            const std::array<SampleSpan, 1> references{
                {{.start = frame.lead, .length = lts_samples}}};
            const LimitOutcome outcome = limitEnvelope(limited, pep, m.taps, references);
            const std::vector<DataCellPowers> cells = dataCellPowersPerCarrier(
                m.tables, std::span<const float>(limited).subspan(frame.lead), reference);
            addPilots(pilotCellSumsPerCarrier(
                          m.tables, std::span<const float>(limited).subspan(frame.lead), reference),
                      pep, pilots[pair]);
            ClipEffect& effect = effects[pair++];
            effect.mask_powers += onAirAdjacentPowers(limited, m.geometry);
            effect.peak_over_level = std::max(effect.peak_over_level, outcome.peak_over_level);
            for (std::size_t c = 0; c < cells.size(); ++c) {
                effect.coherent[c] += cells[c].coherent / (pep * pep);
                // The total, until the frames are averaged; the distortion is the rest.
                effect.distortion[c] += cells[c].total / (pep * pep);
            }
        }
    }
}

std::vector<ClipEffect> measureEffects(const phy::OfdmGeometry& geometry, RungCode code,
                                       double transition_hz) {
    const Rung& rung = *rungOfCode(code);
    const auto bits_per_cell = static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(geometry, code, kFrameDataCells * bits_per_cell);
    assert(shape);
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    const std::optional<std::vector<float>> taps =
        bandFilterTaps(ofdmBand(geometry, sync::ofdmChirp(geometry), transition_hz));
    assert(taps);
    const MeasuringFrame m{.geometry = geometry, .tables = tables, .taps = *taps};
    std::vector<ClipEffect> effects;
    std::vector<CarrierCellSums> pilots;  // each pair's pooled pilot sums, beside effects
    std::uint64_t state = kMeasureSeed;
    const std::size_t frames = measureFrames(geometry);
    for (std::size_t frame_index = 0; frame_index < frames; ++frame_index) {
        std::vector<std::uint8_t> air((kFrameDataCells * bits_per_cell + 7) / 8);
        for (std::uint8_t& byte : air)
            byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
        std::vector<float> reference;
        phy::ofdmModulate(tables, air, kModulateRms, reference);
        addFrame(m, reference, frame_index == 0, effects, pilots);
    }
    for (std::size_t pair = 0; pair < effects.size(); ++pair)
        finishPilots(pilots[pair], effects[pair]);
    for (ClipEffect& effect : effects) {
        effect.mask_dbc = adjacentChannelDbc(effect.mask_powers);
        for (std::size_t c = 0; c < geometry.carriers; ++c) {
            effect.coherent[c] /= static_cast<double>(frames);
            effect.distortion[c] = std::max(
                effect.distortion[c] / static_cast<double>(frames) - effect.coherent[c], 0.0);
        }
    }
    return effects;
}

struct Key {
    std::size_t fft_size;
    std::uint8_t rung;
    double transition_hz;
    bool operator<(const Key& other) const {
        return std::tuple(fft_size, rung, transition_hz) <
               std::tuple(other.fft_size, other.rung, other.transition_hz);
    }
};

}  // namespace

const std::vector<ClipEffect>& clipEffects(const phy::OfdmGeometry& geometry, RungCode rung,
                                           double transition_hz) {
    assert(geometry == phy::kWideOfdm || geometry == phy::kNarrowOfdm);
    // Measured outside the lock, so callers may measure different keys at once; a key measured
    // twice keeps the first (both are the same deterministic measurement). std::map never moves
    // its values, so the reference stays valid.
    static std::mutex mutex;
    static std::map<Key, std::vector<ClipEffect>> kept;
    const Key key{
        .fft_size = geometry.fft_size, .rung = rung.value, .transition_hz = transition_hz};
    {
        const std::scoped_lock lock(mutex);
        const auto found = kept.find(key);
        if (found != kept.end()) return found->second;
    }
    std::vector<ClipEffect> measured = measureEffects(geometry, rung, transition_hz);
    const std::scoped_lock lock(mutex);
    return kept.emplace(key, std::move(measured)).first->second;
}

ClipChoice ofdmClipChoice(const phy::OfdmGeometry& geometry, RungCode rung,
                          double threshold_information, double transition_hz) {
    assert(threshold_information > 0.0 && threshold_information < 1.0);
    const std::vector<ClipEffect>& effects = clipEffects(geometry, rung, transition_hz);
    assert(!effects.empty());
    const NeedModel model(geometry, rungOfCode(rung)->modulation);
    ClipChoice choice{.clip_ratio = effects.front().clip_ratio,
                      .limit = effects.front().limit,
                      .required_db = std::vector<double>(effects.size()),
                      .least_db = std::numeric_limits<double>::infinity()};
    for (std::size_t i = 0; i < effects.size(); ++i) {
        if (effects[i].mask_dbc > kMaskDbc - kMaskMarginDb) {
            choice.required_db[i] = std::numeric_limits<double>::infinity();
            continue;
        }
        const std::vector<double>& coherent = effects[i].coherent;
        std::vector<double> floor(coherent.size());
        for (std::size_t c = 0; c < floor.size(); ++c)
            floor[c] = effects[i].distortion[c] / coherent[c];
        const double worst = model.requiredDb(coherent, floor, threshold_information);
        choice.required_db[i] = worst;
        if (worst <= choice.least_db) {
            choice.least_db = worst;
            choice.clip_ratio = effects[i].clip_ratio;
            choice.limit = effects[i].limit;
        }
    }
    return choice;
}

BandChoice ofdmBandChoice(const phy::OfdmGeometry& geometry,
                          const std::vector<RungThreshold>& thresholds) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<std::vector<ClipChoice>> by_band;
    by_band.reserve(kOfdmBandTransitionsHz.size());
    for (const double t : kOfdmBandTransitionsHz) {
        std::vector<ClipChoice> rungs;
        rungs.reserve(thresholds.size());
        for (const RungThreshold& threshold : thresholds)
            rungs.push_back(ofdmClipChoice(geometry, threshold.rung, threshold.information, t));
        by_band.push_back(std::move(rungs));
    }
    BandChoice out{
        .transition_hz = 0.0, .rungs = {}, .summed_regret_db = {}, .worst_regret_db = {}};
    double least = kInf;
    for (std::size_t b = 0; b < by_band.size(); ++b) {
        double summed = 0.0;
        double worst = 0.0;
        for (std::size_t r = 0; r < thresholds.size(); ++r) {
            double best = kInf;
            for (const std::vector<ClipChoice>& band : by_band)
                best = std::min(best, band[r].least_db);
            const double regret = best == kInf ? kInf : by_band[b][r].least_db - best;
            summed += regret;
            worst = std::max(worst, regret);
        }
        out.summed_regret_db.push_back(summed);
        out.worst_regret_db.push_back(worst);
        // Strictly less: between equal sums the wider, which comes first.
        if (worst <= kBandRegretLimitDb && summed < least) {
            least = summed;
            out.transition_hz = kOfdmBandTransitionsHz[b];
            out.rungs = by_band[b];
        }
    }
    return out;
}

std::size_t measureFrames(const phy::OfdmGeometry& geometry) {
    return geometry == phy::kNarrowOfdm ? kNarrowMeasureFrames : kWideMeasureFrames;
}

std::optional<OfdmClip> ofdmClip(const phy::OfdmGeometry& geometry, RungCode rung) {
    const bool wide = geometry == phy::kWideOfdm;
    if (!wide && geometry != phy::kNarrowOfdm) return std::nullopt;
    if (rung.value < kFirstOfdmRung || rung.value >= kFirstOfdmRung + kWideClips.size())
        return std::nullopt;
    const std::size_t row = rung.value - kFirstOfdmRung;
    return wide ? kWideClips[row] : kNarrowClips[row];
}

}  // namespace ultra::tx
