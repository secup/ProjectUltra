// The one naming rule (session/chirp_naming.hpp): Short where the band has a short chirp and
// rate's verdict pays at the frame's shape, the reading and a lost frame's cost; Full otherwise.

#include <limits>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "session/chirp_naming.hpp"
#include "sync/chirp.hpp"

namespace ultra::session {

namespace {

constexpr double kStrongDb = 20.0;
constexpr double kWeakDb = -9.0;  // below every reading rate measured the short chirp at
constexpr SampleTime kTurn = 480'000;

}  // namespace

// A measured spread rung on a strong reading goes Short on the wideband, Full below the table, on
// the 500 Hz band (no short chirp) and on an OFDM rung or no rung (no measured row).
ULTRA_TEST(aDataAnchorIsShortOnlyWhereTheBandAndTheMeasurementAllowIt) {
    using sync::ChirpLength;
    for (const RungCode spread : {RungCode{1}, RungCode{2}}) {
        CHECK(dataChirpFor(Band::Wide, spread, kStrongDb, kTurn) == ChirpLength::Short);
        CHECK(dataChirpFor(Band::Wide, spread, kWeakDb, kTurn) == ChirpLength::Full);
        CHECK(dataChirpFor(Band::Narrow, spread, kStrongDb, kTurn) == ChirpLength::Full);
    }
    CHECK(dataChirpFor(Band::Wide, RungCode{5}, kStrongDb, kTurn) == ChirpLength::Full);
    CHECK(dataChirpFor(Band::Wide, kNoRung, kStrongDb, kTurn) == ChirpLength::Full);
}

// A reading rx did not make (NaN: a structure-acquired burst has no chirp) names Full.
ULTRA_TEST(anUnreadBurstNamesTheFullChirp) {
    CHECK(dataChirpFor(Band::Wide, RungCode{1}, std::numeric_limits<double>::quiet_NaN(),
                       kTurn) == sync::ChirpLength::Full);
}

}  // namespace ultra::session
