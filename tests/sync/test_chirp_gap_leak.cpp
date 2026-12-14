#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::sync {

namespace {

// The design delay's second path (base's design delay, phy's CP rule).
constexpr auto kDesignDelaySamples = static_cast<std::size_t>(phy::kDesignDelayS * kSampleRateHz);

// The channel SNR (the PEP over the noise in 3 kHz) at which a rung's frames sit at a per-carrier
// Es/N0 of `es_n0_db`, at final limit L. A data cell's power is the data's mean power spread over
// the carriers, the data's envelope RMS L under the PEP; the noise in a carrier is its density
// times the spacing. So Es/N0 = SNR (3 kHz / (carriers spacing)) / L^2.
double channelSnrDb(const phy::OfdmGeometry& g, double es_n0_db, double limit) {
    const double occupied_hz = static_cast<double>(g.carriers) * phy::carrierSpacingHz(g);
    return es_n0_db - dbFromPowerRatio(kSnrNoiseBandwidthHz / occupied_hz) +
           dbFromAmplitudeRatio(limit);
}

// The blocks the gap meter reads (chirpGapNoise): per gap, its length between the guards in whole
// 1024-sample blocks; two gaps.
std::size_t gapBlocks(const ChirpGeometry& chirp) {
    const auto gap = static_cast<std::size_t>(std::llround(chirp.gap_s * kSampleRateHz));
    constexpr std::size_t kBlock = 1024;
    return 2 * ((gap - 2 * kGapGuardSamples) / kBlock);
}

std::vector<dsp::Complex> heard(const std::vector<float>& audio) {
    const std::vector<dsp::Complex> h = dsp::analyticTaps(rx::kReceiverAnalytic, kSampleRateHz);
    const std::size_t half = (h.size() - 1) / 2;
    std::size_t length = 1;
    while (length < audio.size() + h.size())
        length *= 2;
    std::vector<dsp::Complex> a(length);
    std::vector<dsp::Complex> b(length);
    std::copy(audio.begin(), audio.end(), a.begin());
    std::copy(h.begin(), h.end(), b.begin());
    const dsp::Fft fft(length);
    fft.forward(a);
    fft.forward(b);
    for (std::size_t k = 0; k < length; ++k)
        a[k] *= b[k];
    fft.inverse(a);
    return {a.begin() + static_cast<std::ptrdiff_t>(half),
            a.begin() + static_cast<std::ptrdiff_t>(half + audio.size())};
}

// A noiseless key-down of the densest rung on `g`, at its held clip and limit.
tx::OfdmKeyDown densestKeyDown(const phy::OfdmGeometry& g, ChirpOrder order) {
    const RungCode densest{test::kDensestOfdmRung};
    const std::optional<tx::OfdmClip> clip = tx::ofdmClip(g, densest);
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(
        g, densest,
        tx::kFrameDataCells *
            static_cast<std::size_t>(bitsPerSymbol(rungOfCode(densest)->modulation)));
    if (!shape || !clip) return {};
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    std::vector<std::uint8_t> air((shape->air_bits + 7) / 8);
    std::uint64_t state = 0x67617073;  // "gaps"
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
    const std::optional<std::vector<float>> taps =
        tx::bandFilterTaps(tx::ofdmBand(g, tx::ofdmChirp(g)));
    if (!taps) return {};
    return tx::ofdmKeyDown(tables, air, order,
                           {.peak = 0.5,
                            .control = {.clip_ratio = clip->clip_ratio,
                                        .iterations = tx::kClipPasses,
                                        .unit_data_gain = true},
                            .taps = *taps,
                            .final_limit = clip->limit});
}

// The channel SNR at which the noise per sample equals the gaps' leak (q = |A|^2 / sigma^2 =
// SNR 3 kHz / fs), less the whole leak in one block: the key-down heard on a direct path, and
// with `second` a second path at the design delay too.
double worstBlockCeilingDb(const tx::OfdmKeyDown& key_down, const ChirpGeometry& chirp,
                           ChirpOrder order, bool second) {
    std::vector<float> audio(key_down.samples.size() + kDesignDelaySamples, 0.0F);
    for (std::size_t n = 0; n < key_down.samples.size(); ++n) {
        audio[n] += key_down.samples[n];
        if (second) audio[n + kDesignDelaySamples] += key_down.samples[n];
    }
    const std::vector<dsp::Complex> z = heard(audio);
    const ChirpPlace place{
        .start = static_cast<double>(key_down.chirp_start), .cfo_hz = 0.0, .order = order};
    const double power = chirpPower(z, place, chirp, 0.0);
    const double leak = chirpGapNoise(z, place, chirp);
    return dbFromPowerRatio(power / leak * kSampleRateHz / kSnrNoiseBandwidthHz) -
           dbFromPowerRatio(static_cast<double>(gapBlocks(chirp)));
}

}  // namespace

// What the band filter's tails leave in the chirp's gaps, where the meter reads the noise
// (chirpGapNoise): a noiseless key-down of the densest rung, at its own clip and limit, through the
// receiver's analytic filter, on a direct path and with a second at the design delay. The leak
// must sit test::kLeakMarginDb under the noise at the highest SNR the meter serves: the densest
// rung's 10 % point as a channel SNR. The leak is bounded per block (all of it in one of the
// meter's blocks), which is what a reader of one block would see.
ULTRA_TEST(theChirpGapsHoldTheNoiseReadingAboveTheDensestRung) {
    const RungCode densest{test::kDensestOfdmRung};
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const std::optional<tx::OfdmClip> clip = tx::ofdmClip(*g, densest);
        const std::optional<double> ten_percent = test::awgnThresholdDb(*g, densest.value, true);
        CHECK(clip.has_value() && ten_percent.has_value());
        if (!clip || !ten_percent) continue;
        const double required_db =
            channelSnrDb(*g, *ten_percent, clip->limit) + test::kLeakMarginDb;
        for (const ChirpOrder order : {ChirpOrder::UpDown, ChirpOrder::DownUp}) {
            const tx::OfdmKeyDown key_down = densestKeyDown(*g, order);
            CHECK(!key_down.samples.empty());
            // Direct, then with the second path.
            const std::array<double, 2> ceilings_db{
                worstBlockCeilingDb(key_down, tx::ofdmChirp(*g), order, false),
                worstBlockCeilingDb(key_down, tx::ofdmChirp(*g), order, true)};
            std::printf(
                "fft %zu order %d: worst-block ceiling %.1f dB direct, %.1f two paths, "
                "required %.1f dB (10 %% point %.2f dB Es/N0, L %.1f)\n",
                g->fft_size, static_cast<int>(order), ceilings_db[0], ceilings_db[1], required_db,
                *ten_percent, clip->limit);
            CHECK(std::min(ceilings_db[0], ceilings_db[1]) >= required_db);
        }
    }
}

}  // namespace ultra::sync
