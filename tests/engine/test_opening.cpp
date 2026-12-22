// How long a transfer's first burst is (docs/design/link.md, The opening).
#include <cstddef>
#include <limits>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/opening.hpp"
#include "link/turns.hpp"

namespace ultra {

namespace {

constexpr link::PeerTiming kTiming{.my_deaf_after = 14'400, .peer_deaf_after = 14'400};

bool opensShort(int first, double snr_db) {
    const RungCode rung{static_cast<std::uint8_t>(first)};
    const std::size_t slots = engine::openingSlots(Band::Wide, rung, snr_db, kTiming);
    CHECK(slots == link::kOpeningSlots || slots == engine::dataWindow(Band::Wide, rung));
    return slots == link::kOpeningSlots;
}

}  // namespace

// Far under what the reading predicts, the first burst only asks; near it, it carries.
ULTRA_TEST(theFirstBurstIsShortWhereAFasterRungIsExpected) {
    CHECK(opensShort(4, 10.0) && opensShort(5, 15.0) && opensShort(7, 25.0));
    CHECK(!opensShort(5, 5.0) && !opensShort(7, 10.0) && !opensShort(11, 20.0));
    // Once a reading asks for it, so does every better one.
    for (const int first : {4, 5, 6, 7}) {
        bool before = false;
        for (int snr = -5; snr <= 30; ++snr) {
            const bool now = opensShort(first, snr);
            CHECK(now || !before);
            before = now;
        }
        CHECK(before);
    }
}

ULTRA_TEST(withoutAReadingTheFirstBurstFillsItsWindow) {
    for (const double none :
         {std::numeric_limits<double>::quiet_NaN(), -std::numeric_limits<double>::infinity()})
        CHECK(!opensShort(4, none));
}

// The narrow band's window is no longer than the opening.
ULTRA_TEST(aNarrowFirstBurstIsItsWindow) {
    for (const double snr : {0.0, 20.0})
        CHECK(engine::openingSlots(Band::Narrow, RungCode{4}, snr, kTiming) ==
              engine::dataWindow(Band::Narrow, RungCode{4}));
}

}  // namespace ultra
