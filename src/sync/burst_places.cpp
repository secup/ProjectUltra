#include "sync/burst_places.hpp"

#include <cstddef>

namespace ultra::sync {

const ChirpGeometry& ofdmChirp(const phy::OfdmGeometry& geometry) {
    return geometry == phy::kNarrowOfdm ? kNarrowChirp : kWideChirp;
}

std::size_t anchorSamples(const ChirpGeometry& anchor) {
    return 2 * static_cast<std::size_t>(sweepSpacingSamples(anchor));
}

OfdmBurstPlaces ofdmBurstPlaces(const phy::OfdmShape& member, std::size_t members,
                                std::size_t descriptor_samples) {
    return {.anchor_samples = anchorSamples(ofdmChirp(member.geometry)),
            .descriptor_samples = descriptor_samples,
            .member_samples = phy::frameSamples(member),
            .members = members};
}

OfdmBurstPlaces ofdmChirplessPlaces(const phy::OfdmShape& member, std::size_t members,
                                    std::size_t descriptor_samples) {
    OfdmBurstPlaces places = ofdmBurstPlaces(member, members, descriptor_samples);
    places.anchor_samples = 0;
    return places;
}

}  // namespace ultra::sync
