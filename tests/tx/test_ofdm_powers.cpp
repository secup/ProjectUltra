// The held powers (ofdmRungPowers) are clipEffects' at each OFDM rung's held (C, L) and band
// transition, on both geometries: the table rate builds its reducer from is the measurement, and a
// miss prints the re-derived table as its source.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_powers.hpp"
#include "workers.hpp"

namespace ultra::tx {

namespace {

// Across compilers the measurement's float rendering differs in its last bits, which can move a
// pulse of the limit by a sample or add a run. Each power is held to this much of itself: a tenth
// of the 0.1 dB steps the decode thresholds it is weighed against were measured in.
constexpr double kToleranceDb = 0.01;

std::vector<RungCode> ofdmRungs() {
    std::vector<RungCode> rungs;
    for (const Rung& rung : kRungs)
        if (rung.waveform == Waveform::Ofdm) rungs.push_back(rung.code);
    return rungs;
}

// The held pair's effect, measured.
const ClipEffect* heldEffect(const phy::OfdmGeometry& g, RungCode rung) {
    const std::optional<OfdmClip> held = ofdmClip(g, rung);
    if (!held) return nullptr;
    for (const ClipEffect& effect : clipEffects(g, rung, ofdmBandTransitionHz(g)))
        if (effect.clip_ratio == held->clip_ratio && effect.limit == held->limit) return &effect;
    return nullptr;
}

bool matches(std::span<const double> table, const std::vector<double>& measured) {
    if (table.size() != measured.size()) return false;
    for (std::size_t c = 0; c < table.size(); ++c)
        if (table[c] != measured[c] &&
            !(std::abs(dbFromPowerRatio(table[c] / measured[c])) <= kToleranceDb))
            return false;
    return true;
}

void printArray(const std::vector<double>& values) {
    std::printf("        {{");
    for (std::size_t c = 0; c < values.size(); ++c)
        std::printf("%s%.17g", c == 0 ? "" : (c % 3 == 0 ? ",\n          " : ", "), values[c]);
    std::printf("}},\n");
}

// Measures every rung's held pair on the job's workers, checks the table, and prints it on a miss.
void checkGeometry(const phy::OfdmGeometry& g, const char* table_name) {
    const std::vector<RungCode> rungs = ofdmRungs();
    test::parallelFor(rungs.size(), [&](std::size_t i) { (void)heldEffect(g, rungs[i]); });
    bool kept = true;
    for (const RungCode rung : rungs) {
        const ClipEffect* effect = heldEffect(g, rung);
        const std::optional<phy::OfdmPowers> powers = ofdmRungPowers(g, rung);
        CHECK(effect != nullptr && powers.has_value());
        if (effect == nullptr || !powers) return;
        const bool row = matches(powers->data_coherent, effect->coherent) &&
                         matches(powers->data_distortion, effect->distortion) &&
                         matches(powers->pilot_coherent, effect->pilot_coherent) &&
                         matches(powers->pilot_distortion, effect->pilot_distortion);
        if (!row)
            std::printf("%s rung %u: the table differs from clipEffects\n", table_name,
                        static_cast<unsigned>(rung.value));
        CHECK(row);
        kept = kept && row;
    }
    if (kept) return;
    std::printf("constexpr std::array<HeldPowers<%zu>, kOfdmRungCodes.size()> %s{{\n", g.carriers,
                table_name);
    for (const RungCode rung : rungs) {
        const ClipEffect& effect = *heldEffect(g, rung);
        std::printf("    {  // rung %u\n", static_cast<unsigned>(rung.value));
        printArray(effect.coherent);
        printArray(effect.distortion);
        printArray(effect.pilot_coherent);
        printArray(effect.pilot_distortion);
        std::printf("    },\n");
    }
    std::printf("}};\n");
}

}  // namespace

// Measured in the optimized gate only (test::kMeasuringBuild), on the isolated job's workers: ten
// clip measurements a geometry.
ULTRA_ISOLATED_TEST(theHeldPowersAreClipEffects) {
    if (!test::kMeasuringBuild) {
        std::printf("held powers: measured in the optimized gate only\n");
        return;
    }
    checkGeometry(phy::kWideOfdm, "kWideHeldPowers");
    checkGeometry(phy::kNarrowOfdm, "kNarrowHeldPowers");
}

namespace {

// A rung's arrays on a geometry: present exactly for an OFDM rung, a carrier each, finite and not
// negative.
void checkPowers(const phy::OfdmGeometry& g, const Rung& rung) {
    const std::optional<phy::OfdmPowers> powers = ofdmRungPowers(g, rung.code);
    CHECK(powers.has_value() == (rung.waveform == Waveform::Ofdm));
    if (!powers) return;
    for (const std::span<const double> values :
         {powers->data_coherent, powers->data_distortion, powers->pilot_coherent,
          powers->pilot_distortion}) {
        CHECK(values.size() == g.carriers);
        CHECK(std::all_of(values.begin(), values.end(),
                          [](double v) { return std::isfinite(v) && v >= 0.0; }));
    }
}

}  // namespace

// Every OFDM rung has the four arrays on both geometries; no other rung or geometry has any.
ULTRA_TEST(everyOfdmRungHasItsPowers) {
    for (const Rung& rung : kRungs)
        for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm})
            checkPowers(g, rung);
    CHECK(!ofdmRungPowers(phy::OfdmGeometry{.fft_size = 512, .cp_samples = 48, .carriers = 30},
                          RungCode{9})
               .has_value());
}

}  // namespace ultra::tx
