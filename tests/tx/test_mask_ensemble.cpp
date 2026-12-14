// The held clip picks against the mask on a large ensemble (Mac's decision (a), 2026-12-14): the
// power-averaged ACPR over many payloads, each frame weighted as it goes on the air, stays
// kMaskMarginDb under kMaskDbc with its sampling error. The table tests read 16 frames (4 at 500
// Hz), whose standard error is about 0.3 dB; this reads the ensemble whose bootstrap standard
// error is about 0.05 dB: 800 wideband frames, 96 at 500 Hz.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <thread>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

// Independent of the rule's measuring payloads (kMeasureSeed, "clip").
constexpr std::uint64_t kEnsembleSeed = 0x656E73656D626C65;  // "ensemble"

// `n` seeded payloads of `rung` at its held (C, L), rendered as the rule's measuring frame is
// (peak control, the held band, the limit at L times the frame's data RMS, the LTS a reference),
// each frame's powers at its on-air weight.
std::vector<AdjacentPowers> heldFrames(const phy::OfdmGeometry& g, RungCode code, std::size_t n) {
    const Rung& rung = *rungOfCode(code);
    const std::optional<OfdmClip> clip = ofdmClip(g, code);
    const auto bits = kFrameDataCells * static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(g, code, bits);
    const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g)));
    if (!clip || !shape || !taps) return {};
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    const std::size_t symbol = phy::symbolSamples(g);
    const std::size_t lts = phy::kLtsSymbols * symbol;
    const std::size_t data = phy::dataSymbols(tables.shape) * symbol;
    std::vector<AdjacentPowers> out;
    out.reserve(n);
    std::uint64_t state = kEnsembleSeed ^ code.value;
    for (std::size_t f = 0; f < n; ++f) {
        std::vector<std::uint8_t> air((bits + 7) / 8);
        for (std::uint8_t& b : air)
            b = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
        std::vector<float> reference;
        phy::ofdmModulate(tables, air, 0.1, reference);
        const std::vector<float> controlled = controlOfdmPeaks(
            tables, reference,
            {.clip_ratio = clip->clip_ratio, .iterations = kClipPasses, .unit_data_gain = true});
        BandFiltered frame = filterBand(controlled, *taps);
        const double rms = dataEnvelopeRms(frame.samples, frame.lead + lts, data);
        const std::array<SampleSpan, 1> references{{{.start = frame.lead, .length = lts}}};
        (void)limitEnvelope(frame.samples, clip->limit * rms, *taps, references);
        out.push_back(onAirAdjacentPowers(frame.samples, g));
    }
    return out;
}

double pooledDbc(const std::vector<AdjacentPowers>& frames) {
    AdjacentPowers sum;
    for (const AdjacentPowers& f : frames)
        sum += f;
    return adjacentChannelDbc(sum);
}

// The pooled ratio's bootstrap standard error, in dB.
double bootstrapSe(const std::vector<AdjacentPowers>& frames, std::uint64_t seed) {
    constexpr int kResamples = 400;
    std::vector<double> reads;
    reads.reserve(kResamples);
    std::uint64_t state = seed;
    for (int b = 0; b < kResamples; ++b) {
        AdjacentPowers sum;
        for (std::size_t i = 0; i < frames.size(); ++i)
            sum += frames[splitmix64Next(state) % frames.size()];
        reads.push_back(adjacentChannelDbc(sum));
    }
    double mean = 0.0;
    for (const double r : reads)
        mean += r;
    mean /= kResamples;
    double square = 0.0;
    for (const double r : reads)
        square += (r - mean) * (r - mean);
    return std::sqrt(square / (kResamples - 1));
}

void checkEnsemble(const phy::OfdmGeometry& g, const char* name, std::size_t frames) {
    std::vector<RungCode> rungs;
    for (const Rung& rung : kRungs)
        if (rung.waveform == Waveform::Ofdm) rungs.push_back(rung.code);
    // A sanitizer or debug build reads the densest rung on a sixteenth of the ensemble.
#if defined(NDEBUG)
    const bool full = !test::kSanitizerSized;
#else
    const bool full = false;
#endif
    if (!full) {
        rungs = {rungs.back()};
        frames /= 16;
    }
    std::vector<std::vector<AdjacentPowers>> measured(rungs.size());
    {
        std::vector<std::jthread> workers;
        workers.reserve(rungs.size());
        for (std::size_t i = 0; i < rungs.size(); ++i)
            workers.emplace_back([&, i] { measured[i] = heldFrames(g, rungs[i], frames); });
    }
    for (std::size_t i = 0; i < rungs.size(); ++i) {
        CHECK(measured[i].size() == frames);
        if (measured[i].size() != frames) continue;
        const double dbc = pooledDbc(measured[i]);
        const double se = bootstrapSe(measured[i], kEnsembleSeed + rungs[i].value);
        std::printf("%s rung %u, %zu frames: power-averaged %.2f dBc, standard error %.3f dB\n",
                    name, rungs[i].value, frames, dbc, se);
        CHECK(dbc + 2.0 * se <= kMaskDbc - kMaskMarginDb);
    }
}

}  // namespace

ULTRA_TEST(theWidePicksKeepTheMaskOnALargeEnsemble) {
    checkEnsemble(phy::kWideOfdm, "wide", 800);
}

ULTRA_TEST(theNarrowPicksKeepTheMaskOnALargeEnsemble) {
    checkEnsemble(phy::kNarrowOfdm, "narrow", 96);
}

}  // namespace ultra::tx
