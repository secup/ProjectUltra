// The one naming rule (session/chirp_naming.hpp): Short where rate's verdict pays on the band at
// the frame's shape, the reading, the prior and a lost frame's cost; Full otherwise.

#include <limits>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "session/chirp_naming.hpp"
#include "sync/chirp.hpp"

namespace ultra::session {

namespace {

// A strong reading at a narrow prior, which every measured row holds at; the same prior below
// every reading rate measured the short chirp at.
constexpr PeerReading kStrong{.channel_snr_db = 20.0, .prior_bound_hz = 1.0};
constexpr PeerReading kWeak{.channel_snr_db = -9.0, .prior_bound_hz = 1.0};
constexpr SampleTime kTurn = 480'000;

}  // namespace

// A DATA rung (spread 1 and 2, DQPSK 3, OFDM 5) on a strong reading goes Short, Full below its
// band's table (OFDM below 3 dB wideband, below -3 dB at 500 Hz), on a rung the band lacks (DQPSK
// at 500 Hz) and with no rung.
ULTRA_TEST(aDataAnchorIsShortOnlyWhereTheMeasurementAllowsIt) {
    using sync::ChirpLength;
    for (const RungCode spread : {RungCode{1}, RungCode{2}, RungCode{3}}) {
        CHECK(dataChirpFor(Band::Wide, spread, kStrong, kTurn) == ChirpLength::Short);
        CHECK(dataChirpFor(Band::Wide, spread, kWeak, kTurn) == ChirpLength::Full);
        CHECK(dataChirpFor(Band::Narrow, spread, kStrong, kTurn) ==
              (carries(Band::Narrow, spread) ? ChirpLength::Short : ChirpLength::Full));
        CHECK(dataChirpFor(Band::Narrow, spread, kWeak, kTurn) == ChirpLength::Full);
    }
    CHECK(dataChirpFor(Band::Wide, RungCode{5}, kStrong, kTurn) == ChirpLength::Short);
    CHECK(dataChirpFor(Band::Narrow, RungCode{5}, kStrong, kTurn) == ChirpLength::Short);
    // Between the two tables' first readings the band decides.
    constexpr PeerReading kBetween{.channel_snr_db = 2.0, .prior_bound_hz = 1.0};
    CHECK(dataChirpFor(Band::Wide, RungCode{5}, kBetween, kTurn) == ChirpLength::Full);
    CHECK(dataChirpFor(Band::Narrow, RungCode{5}, kBetween, kTurn) == ChirpLength::Short);
    CHECK(dataChirpFor(Band::Narrow, RungCode{5}, kWeak, kTurn) == ChirpLength::Full);
    CHECK(dataChirpFor(Band::Wide, kNoRung, kStrong, kTurn) == ChirpLength::Full);
}

// A reading rx did not make (NaN: a structure-acquired burst has no chirp) names Full; so does a
// prior wider than rate measured the short chirp at (a joined decode's, which reports no span, is
// the full acquisition range: namedChirpPrior), or none at all.
ULTRA_TEST(anUnreadBurstOrAWidePriorNamesTheFullChirp) {
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    using sync::ChirpLength;
    CHECK(dataChirpFor(Band::Wide, RungCode{1}, {kNaN, 1.0}, kTurn) == ChirpLength::Full);
    for (const double bound : {100.0, std::numeric_limits<double>::infinity(), kNaN})
        CHECK(dataChirpFor(Band::Wide, RungCode{1}, {20.0, bound}, kTurn) == ChirpLength::Full);
}

}  // namespace ultra::session
