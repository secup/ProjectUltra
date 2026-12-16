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
#include "tx/release_bound.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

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

OfdmDescriptorShape ofdmDescriptorShape(const phy::OfdmGeometry& geometry) {
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(geometry, kDescriptorRung, kDescriptorAirBits);
    if (!shape) throw std::invalid_argument("tx::ofdmDescriptorShape: not an OFDM geometry");
    return {.shape = *shape,
            .code = {.info_bits = (wire::kShortContentBytes + wire::kCrcBytes) * 8,
                     .air_bits = kDescriptorAirBits}};
}

OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members,
                                bool descriptor) {
    const std::size_t half = (heldTaps(member.geometry).size() - 1) / 2;
    const std::size_t descriptor_samples =
        descriptor ? phy::frameSamples(ofdmDescriptorShape(member.geometry).shape) : 0;
    const sync::OfdmBurstPlaces places = sync::ofdmBurstPlaces(member, members, descriptor_samples);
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

namespace {

// The level a burst is limited to: the PEP less the certified read's reserve (release_bound.hpp),
// so each core its own read takes within kLimitTolerance of it certifies within it of the PEP.
double limitLevel(const phy::OfdmGeometry& geometry, double peak) {
    return peak * (1.0 - releaseReserve(geometry));
}

// A frame's settings at `rung`'s held clip and limit on the geometry.
OfdmAirSettings settingsAt(const phy::OfdmGeometry& geometry, RungCode rung, double peak) {
    const std::optional<OfdmClip> clip = ofdmClip(geometry, rung);
    if (!clip) throw std::invalid_argument("tx::ofdmBurst: not an OFDM rung of the geometry");
    return {.peak = limitLevel(geometry, peak),
            .control = {.clip_ratio = clip->clip_ratio,
                        .iterations = kClipPasses,
                        .unit_data_gain = true},
            .taps = heldTaps(geometry),
            .final_limit = clip->limit};
}

}  // namespace

OfdmFrameOnAir ofdmBurstHead(const phy::OfdmTables& tables, RungCode rung,
                             const OfdmBurstAirs& airs, sync::ChirpOrder order, double peak) {
    const phy::OfdmGeometry& geometry = tables.shape.geometry;
    const std::size_t lts = phy::kLtsSymbols * phy::symbolSamples(geometry);
    if (airs.descriptor.empty()) {
        assert(!airs.members.empty());
        return headOf(ofdmKeyDown(tables, airs.members[0], order, settingsAt(geometry, rung, peak)),
                      lts);
    }
    const phy::OfdmTables head = phy::ofdmTables(ofdmDescriptorShape(geometry).shape);
    return headOf(
        ofdmKeyDown(head, airs.descriptor, order, settingsAt(geometry, kDescriptorRung, peak)),
        lts);
}

OfdmFrameOnAir ofdmBurstMember(const phy::OfdmTables& tables, RungCode rung,
                               std::span<const std::uint8_t> air, double peak) {
    return ofdmFrameOnAir(tables, air, settingsAt(tables.shape.geometry, rung, peak));
}

OfdmBurst assembleBurst(const phy::OfdmShape& member, std::span<const OfdmFrameOnAir> frames,
                        std::size_t members, bool descriptor, double peak) {
    assert(frames.size() == members + (descriptor ? 1 : 0));
    const double level = limitLevel(member.geometry, peak);
    OfdmMembers joined = assembleMembers(frames, level, heldTaps(member.geometry));
    if (!joined.join.reached) (void)holdPeak(joined.samples, level);
    return {.samples = std::move(joined.samples),
            .layout = ofdmBurstLayout(member, members, descriptor)};
}

OfdmBurst ofdmBurst(const phy::OfdmTables& tables, RungCode rung, const OfdmBurstAirs& airs,
                    sync::ChirpOrder order, double peak) {
    assert(!airs.members.empty());
    const bool descriptor = !airs.descriptor.empty();
    std::vector<OfdmFrameOnAir> frames;
    frames.reserve(airs.members.size() + 1);
    frames.push_back(ofdmBurstHead(tables, rung, airs, order, peak));
    for (std::size_t k = descriptor ? 0 : 1; k < airs.members.size(); ++k)
        frames.push_back(ofdmBurstMember(tables, rung, airs.members[k], peak));
    return assembleBurst(tables.shape, frames, airs.members.size(), descriptor, peak);
}

}  // namespace ultra::tx
