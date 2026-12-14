#include "tx/ofdm_burst.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

namespace {

// A held band's taps. Its design cannot fail on the two held bands (test theHeldBandsDesign); if it
// ever did, this throws in every build rather than leave empty taps, whose (size - 1) / 2 would
// wrap and give link a garbage burst end to key the ACK from (Mac on 3df290a3).
std::vector<float> designedTaps(const phy::OfdmGeometry& geometry) {
    std::optional<std::vector<float>> taps =
        bandFilterTaps(ofdmBand(geometry, sync::ofdmChirp(geometry)));
    if (!taps) throw std::logic_error("tx: a held OFDM band failed to design");
    return std::move(*taps);
}

const std::vector<float>& heldTaps(const phy::OfdmGeometry& geometry) {
    static const std::vector<float> wide = designedTaps(phy::kWideOfdm);
    static const std::vector<float> narrow = designedTaps(phy::kNarrowOfdm);
    assert(geometry == phy::kWideOfdm || geometry == phy::kNarrowOfdm);
    return geometry == phy::kNarrowOfdm ? narrow : wide;
}

// The key-down of member 0 as assembleMembers takes a member: its "frame" is the chirp and the
// frame together, its references the chirp and the LTS pair (both never cut below the PEP).
OfdmFrameOnAir headOf(OfdmKeyDown key_down, std::size_t lts_samples) {
    const std::size_t anchor = key_down.frame_start - key_down.chirp_start;
    return {.samples = std::move(key_down.samples),
            .frame_start = key_down.chirp_start,
            .frame_samples = anchor + key_down.frame_samples,
            .lts_samples = anchor + lts_samples};
}

}  // namespace

OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members) {
    const std::size_t half = (heldTaps(member.geometry).size() - 1) / 2;
    const sync::OfdmBurstPlaces places = sync::ofdmBurstPlaces(member, members, 0);
    return {.places = places, .lead = half, .total = half + places.end() + half};
}

double holdPeak(std::vector<float>& audio, double peak) {
    assert(std::isfinite(peak) && peak > 0.0);
    const double measured = envelopePeak(audio);
    if (!(measured > peak)) return 1.0;
    const double gain = peak / measured;
    for (float& s : audio)
        s = static_cast<float>(s * gain);
    return gain;
}

OfdmBurst ofdmBurst(const phy::OfdmTables& tables, RungCode rung,
                    std::span<const std::vector<std::uint8_t>> airs, sync::ChirpOrder order,
                    double peak) {
    assert(!airs.empty());
    const phy::OfdmGeometry& geometry = tables.shape.geometry;
    const std::optional<OfdmClip> clip = ofdmClip(geometry, rung);
    if (!clip) throw std::invalid_argument("tx::ofdmBurst: not an OFDM rung of the geometry");
    const OfdmAirSettings settings{.peak = peak,
                                   .control = {.clip_ratio = clip->clip_ratio,
                                               .iterations = kClipPasses,
                                               .unit_data_gain = true},
                                   .taps = heldTaps(geometry),
                                   .final_limit = clip->limit};
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(geometry);
    std::vector<OfdmFrameOnAir> members;
    members.reserve(airs.size());
    members.push_back(headOf(ofdmKeyDown(tables, airs[0], order, settings), lts));
    for (std::size_t k = 1; k < airs.size(); ++k)
        members.push_back(ofdmFrameOnAir(tables, airs[k], settings));
    OfdmMembers joined = assembleMembers(members, peak, settings.taps);
    if (!joined.join.reached) (void)holdPeak(joined.samples, peak);
    return {.samples = std::move(joined.samples),
            .layout = ofdmBurstLayout(tables.shape, airs.size())};
}

}  // namespace ultra::tx
