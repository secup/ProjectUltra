#include <cstddef>
#include <optional>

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
