#include <cstddef>
#include <optional>
#include <stdexcept>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"

namespace ultra::sync {

// The anchor is the dual chirp as rendered, on both geometries and in both orders.
ULTRA_TEST(theAnchorIsTheRenderedDualChirp) {
    for (const ChirpGeometry* anchor : {&kWideChirp, &kNarrowChirp})
        for (const ChirpOrder order : {ChirpOrder::UpDown, ChirpOrder::DownUp})
            CHECK(anchorSamples(*anchor) == dualChirp(*anchor, 1.0, order).size());
}

// Each OFDM geometry's anchor is its own chirp.
ULTRA_TEST(eachGeometryHasItsChirp) {
    CHECK(&ofdmChirp(phy::kWideOfdm) == &kWideChirp);
    CHECK(&ofdmChirp(phy::kNarrowOfdm) == &kNarrowChirp);
}

// A band's rows agree: its OFDM anchor is its chirp, wideband today's constants, 500 Hz the
// narrow ones.
ULTRA_TEST(eachBandsChirpIsItsOfdmAnchor) {
    CHECK(&chirpOf(Band::Wide) == &kWideChirp && &phy::ofdmOf(Band::Wide) == &phy::kWideOfdm);
    CHECK(&chirpOf(Band::Narrow) == &kNarrowChirp &&
          &phy::ofdmOf(Band::Narrow) == &phy::kNarrowOfdm);
    for (const Band band : kBands)
        CHECK(&ofdmChirp(phy::ofdmOf(band)) == &chirpOf(band));
}

// A value outside the enum maps to no band's row.
ULTRA_TEST(aValueOutsideTheBandsHasNoRow) {
    const auto stray = static_cast<Band>(2);
    bool chirp_refused = false;
    bool ofdm_refused = false;
    try {
        (void)chirpOf(stray);
    } catch (const std::invalid_argument&) {
        chirp_refused = true;
    }
    try {
        (void)phy::ofdmOf(stray);
    } catch (const std::invalid_argument&) {
        ofdm_refused = true;
    }
    CHECK(chirp_refused && ofdm_refused);
}

// The members follow the anchor and the descriptor back to back, each phy's frame long, and the
// burst ends after the last; on both geometries.
ULTRA_TEST(theMembersFollowBackToBack) {
    for (const phy::OfdmGeometry* geometry : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const std::optional<phy::OfdmShape> shape = phy::ofdmShape(*geometry, RungCode{13}, 15552);
        CHECK(shape.has_value());
        if (!shape) continue;
        const std::size_t anchor = anchorSamples(ofdmChirp(*geometry));
        const std::size_t descriptor = 10080;
        const OfdmBurstPlaces places = ofdmBurstPlaces(*shape, 3, descriptor);
        const std::size_t frame = phy::frameSamples(*shape);
        CHECK(places.memberStart(0) == anchor + descriptor);
        CHECK(places.memberStart(2) - places.memberStart(1) == frame);
        CHECK(places.end() == anchor + descriptor + 3 * frame);
        // Without a descriptor, member 0 starts where the chirp's second gap ends.
        CHECK(ofdmBurstPlaces(*shape, 1, 0).memberStart(0) == anchor);
    }
}

}  // namespace ultra::sync
