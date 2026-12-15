#include "tx/robust_clip.hpp"

#include <algorithm>
#include <cassert>
#include <complex>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <span>
#include <tuple>
#include <utility>

#include "base/splitmix64.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "tx/clip_need.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::tx {

namespace {

constexpr std::uint64_t kPayloadSeed = 0x726f62757374;  // "robust"
constexpr double kNoiseGain = static_cast<double>(phy::kRobustSymbolSamples);

// The SPEC channel a robust frame's neighbours are read against: the 2.8 kHz one (adjacentChannel
// reads the geometry only for its channel's width).
const phy::OfdmGeometry& maskChannel() {
    return phy::kWideOfdm;
}

// Per carrier, raw sums over its cells and the frames: sum(Y conj X), sum|X|^2, sum|Y|^2, cells.
struct Sums {
    std::vector<std::complex<double>> cross;
    std::vector<double> px;
    std::vector<double> py;
    std::vector<std::size_t> cells;
    explicit Sums(std::size_t carriers)
        : cross(carriers), px(carriers), py(carriers), cells(carriers) {}
};

// One clip ratio's effect on `air_bits` frames: kRobustClipFrames seeded payloads, the same for
// every ratio.
RobustClipEffect measureEffect(Modulation modulation, std::size_t air_bits, double clip_ratio) {
    const phy::RobustModem& modem = phy::robustModem(modulation);
    assert(modem.shaped && modem.air_bits(air_bits) == air_bits);
    const phy::ShapedEnvelope& shaped = *modem.shaped;
    const std::size_t cells = shaped.matched_cells(air_bits);
    std::vector<double> cell_hz(cells);
    shaped.cell_hz(air_bits, cell_hz);
    std::vector<double> carrier_hz = cell_hz;
    std::ranges::sort(carrier_hz);
    carrier_hz.erase(std::ranges::unique(carrier_hz).begin(), carrier_hz.end());
    std::vector<std::size_t> carrier_of(cells);
    for (std::size_t c = 0; c < cells; ++c)
        carrier_of[c] = static_cast<std::size_t>(std::ranges::lower_bound(carrier_hz, cell_hz[c]) -
                                                 carrier_hz.begin());

    std::vector<std::vector<std::uint8_t>> payloads(kRobustClipFrames,
                                                    std::vector<std::uint8_t>((air_bits + 7) / 8));
    std::uint64_t state = kPayloadSeed;
    for (std::vector<std::uint8_t>& payload : payloads)
        for (std::uint8_t& byte : payload)
            byte = static_cast<std::uint8_t>(splitmix64Next(state));

    std::vector<float> clean;
    std::vector<dsp::Complex> x(cells);
    std::vector<dsp::Complex> y(cells);
    {
        PeakControl control = robustPeakControl(modulation);
        control.clip_ratio = clip_ratio;
        Sums sums(carrier_hz.size());
        AdjacentPowers mask{};
        for (const std::vector<std::uint8_t>& air : payloads) {
            clean.clear();
            modem.modulate(air, air_bits, 1.0, clean);
            const Controlled controlled = controlPeak(clean, control, 1.0);
            mask += onAirAdjacentPowers(controlled.samples, maskChannel());
            shaped.matched_read(clean, air_bits, x);
            shaped.matched_read(
                std::span<const float>(controlled.samples).subspan(controlled.lead, clean.size()),
                air_bits, y);
            for (std::size_t c = 0; c < cells; ++c) {
                const std::size_t k = carrier_of[c];
                const std::complex<double> xc(x[c]);
                const std::complex<double> yc(y[c]);
                sums.cross[k] += yc * std::conj(xc);
                sums.px[k] += std::norm(xc);
                sums.py[k] += std::norm(yc);
                ++sums.cells[k];
            }
        }
        RobustClipEffect effect{.clip_ratio = clip_ratio,
                                .carrier_hz = carrier_hz,
                                .coherent = std::vector<double>(carrier_hz.size()),
                                .distortion = std::vector<double>(carrier_hz.size()),
                                .mask_powers = mask,
                                .mask_dbc = adjacentChannelDbc(mask)};
        for (std::size_t k = 0; k < carrier_hz.size(); ++k) {
            // The Bussgang decomposition Y = a X + D, a = sum(Y conj X) / sum|X|^2, per cell, over
            // the read's noise gain: the matched read is an unwindowed DFT of a symbol (a carrier
            // of amplitude A reads A N / 2), so real white noise of variance s^2 reads N s^2 per
            // cell, and x is the PEP over the noise per sample. A common scale: it moves no pick.
            const double n = static_cast<double>(sums.cells[k]) * kNoiseGain;
            const double coherent_sum = std::norm(sums.cross[k]) / sums.px[k];
            effect.coherent[k] = coherent_sum / n;
            effect.distortion[k] = std::max(sums.py[k] - coherent_sum, 0.0) / n;
        }
        return effect;
    }
}

}  // namespace

const RobustClipEffect& robustClipEffect(Modulation modulation, std::size_t air_bits,
                                         double clip_ratio) {
    // Measured outside the lock, so callers may measure different keys at once; a key measured
    // twice keeps the first (the measurement is deterministic). std::map never moves its values.
    using Key = std::tuple<Modulation, std::size_t, double>;
    static std::mutex mutex;
    static std::map<Key, RobustClipEffect> kept;
    const Key key{modulation, air_bits, clip_ratio};
    {
        const std::scoped_lock lock(mutex);
        const auto found = kept.find(key);
        if (found != kept.end()) return found->second;
    }
    RobustClipEffect measured = measureEffect(modulation, air_bits, clip_ratio);
    const std::scoped_lock lock(mutex);
    return kept.emplace(key, std::move(measured)).first->second;
}

RobustClipChoice robustClipChoice(Modulation modulation,
                                  std::span<const RobustFrameThreshold> frames) {
    assert(!frames.empty());
    RobustClipChoice choice{.clip_ratio = kRobustClipRatios.front(),
                            .required_db = std::vector<double>(
                                kRobustClipRatios.size(), -std::numeric_limits<double>::infinity()),
                            .least_db = std::numeric_limits<double>::infinity()};
    for (const RobustFrameThreshold& frame : frames) {
        assert(frame.information > 0.0 && frame.information < 1.0);
        const NeedModel model(
            robustClipEffect(modulation, frame.air_bits, kRobustClipRatios.front()).carrier_hz,
            phy::robustModem(modulation).shaped->bit_information);
        for (std::size_t i = 0; i < kRobustClipRatios.size(); ++i) {
            const RobustClipEffect& effect =
                robustClipEffect(modulation, frame.air_bits, kRobustClipRatios[i]);
            double need = std::numeric_limits<double>::infinity();
            if (effect.mask_dbc <= kMaskDbc - kMaskMarginDb) {
                const std::vector<double>& coherent = effect.coherent;
                std::vector<double> floor(coherent.size());
                for (std::size_t k = 0; k < floor.size(); ++k)
                    floor[k] = effect.distortion[k] / coherent[k];
                need = model.requiredDb(coherent, floor, frame.information);
            }
            choice.required_db[i] = std::max(choice.required_db[i], need);
        }
    }
    for (std::size_t i = 0; i < kRobustClipRatios.size(); ++i) {
        if (choice.required_db[i] <= choice.least_db) {  // ascending C: a tie takes the gentler
            choice.least_db = choice.required_db[i];
            choice.clip_ratio = kRobustClipRatios[i];
        }
    }
    return choice;
}

double robustClip(Modulation modulation) {
    if (!phy::robustModem(modulation).shaped) return 1.0;
    // The rule's picks, held (theRobustClipIsTheRulesPick re-derives them).
    constexpr std::array<std::pair<Modulation, double>, 2> kHeld{
        {{Modulation::Dbpsk, 1.1}, {Modulation::Dqpsk, 1.2}}};
    const auto held = std::ranges::find(kHeld, modulation, &std::pair<Modulation, double>::first);
    assert(held != kHeld.end());
    return held->second;
}

}  // namespace ultra::tx
