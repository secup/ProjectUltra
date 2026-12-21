#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/chirp_choice.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/short_read.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"

namespace ultra::rate {

namespace {

// A prior every row's table holds at: a frame just read at its own chirp, in a call's turn.
constexpr double kReadableBoundHz = 1.0;

}  // namespace

// The rows are the shapes measured: the robust DATA rungs' frames as rx reads them, spread's two
// on one table and DQPSK's on its own.
ULTRA_TEST(theMeasuredShapesAreTheRobustDataRungs) {
    CHECK(kShortChirpLosses.size() == 3);
    for (std::size_t k = 0; k < kShortChirpLosses.size(); ++k) {
        const Rung* rung = rungOfCode(RungCode{static_cast<std::uint8_t>(k + 1)});
        CHECK(rung != nullptr && !isOfdm(*rung));
        if (rung == nullptr) continue;
        CHECK(rx::sameShape(kShortChirpLosses[k].shape, rx::robustDataShape(*rung)));
        const bool spread = rung->modulation == Modulation::Spread;
        CHECK(kShortChirpLosses[k].table.data() ==
              (spread ? kSpreadDataExtraMiss.data() : kDqpskDataExtraMiss.data()));
    }
}

// Each table is its measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share held above the highest; fewer misses at every higher
// reading.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    for (const ShortChirpLoss& row : kShortChirpLosses) {
        const auto& table = row.table;
        const auto miss = [&row](double reading_db) {
            return shortChirpExtraMiss(row.shape, reading_db);
        };
        for (const ExtraMiss& point : table)
            CHECK_NEAR(miss(point.reading_db), point.share, 1e-12);
        const double middle = (table[0].reading_db + table[1].reading_db) / 2.0;
        CHECK_NEAR(miss(middle), (table[0].share + table[1].share) / 2.0, 1e-12);
        CHECK(miss(table.front().reading_db - 0.01) == 1.0);
        CHECK(miss(std::numeric_limits<double>::quiet_NaN()) == 1.0);
        CHECK(miss(30.0) == table.back().share);
        for (std::size_t k = 1; k < table.size(); ++k)
            CHECK(table[k].share < table[k - 1].share);
    }
}

// A short chirp pays where its extra misses cost less in retries than the airtime it saves: at
// each measured reading the decision turns at retry = saved / share (2 % either side), and a
// higher reading pays at any retry a lower one pays at; no reading, no short chirp.
ULTRA_TEST(aShortChirpPaysWhereItsMissesCostLessThanItSaves) {
    constexpr double kSaved = 0.82;
    for (const ShortChirpLoss& row : kShortChirpLosses) {
        const auto pays = [&row](double reading_db, double retry_s) {
            return shortChirpPays(row.shape, reading_db, kReadableBoundHz, retry_s, kSaved);
        };
        for (const ExtraMiss& point : row.table) {
            const double edge = kSaved / point.share;
            CHECK(pays(point.reading_db, 0.98 * edge));
            CHECK(!pays(point.reading_db, 1.02 * edge));
            CHECK(pays(point.reading_db + 1.0, 0.98 * edge));
        }
        CHECK(!pays(std::numeric_limits<double>::quiet_NaN(), 0.1));
        CHECK(!pays(row.table.front().reading_db - 6.0, 0.1));
    }
}

// A table holds at the priors rx reads its frames at as measured: spread up to its measured bound
// (a full chirp's frame and 10 s of drift: 5.3 Hz), DQPSK under the short chirp's own phantom
// bound, where rx turns to the chirp's own estimate; no bound (NaN) and no row, never.
ULTRA_TEST(aTableHoldsAtThePriorsItWasMeasuredAt) {
    const rx::RobustShape spread = kShortChirpLosses[0].shape;
    const rx::RobustShape dqpsk = kShortChirpLosses[2].shape;
    CHECK_NEAR(kSpreadMeasuredPriorBoundHz,
               sync::phantomBoundHz(sync::kWideChirp) + sync::kDialDriftHzPerS * 10.0, 1e-12);
    CHECK(kSpreadMeasuredPriorBoundHz < rx::kWideShortPriorLimitHz);
    CHECK(shortChirpReadable(spread, kSpreadMeasuredPriorBoundHz));
    CHECK(!shortChirpReadable(spread, kSpreadMeasuredPriorBoundHz + 0.01));
    CHECK(shortChirpReadable(dqpsk, rx::kWideShortPriorLimitHz - 0.01));
    CHECK(!shortChirpReadable(dqpsk, rx::kWideShortPriorLimitHz));
    // Where the price pays, a prior the table was not read at still takes the full chirp.
    for (const ShortChirpLoss& row : kShortChirpLosses) {
        CHECK(shortChirpReadable(row.shape, kReadableBoundHz));
        CHECK(shortChirpPays(row.shape, 30.0, kReadableBoundHz, 0.1, 0.82));
        for (const double unread :
             {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
              rx::kWideShortPriorLimitHz}) {
            CHECK(!shortChirpReadable(row.shape, unread));
            CHECK(!shortChirpPays(row.shape, 30.0, unread, 0.1, 0.82));
        }
    }
    const rx::RobustShape frame3{.modulation = Modulation::Spread,
                                 .code = {.info_bits = 160, .air_bits = 224}};
    CHECK(!shortChirpReadable(frame3, kReadableBoundHz));
}

// A frame of a shape never measured behind the short chirp takes the full one, at any reading and
// however cheap a retry (Codex on cut23): every OFDM rung's, and spread frames of the short call's
// lengths (frames 3 and 4: 160 bits at 224 and 336, tx::kShortCallCodes; 16 and 24 blocks against
// the DATA frames' 80 and 160).
ULTRA_TEST(anUnmeasuredShapeTakesTheFullChirp) {
    std::vector<rx::RobustShape> unmeasured{
        {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 224}},
        {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 336}}};
    for (const Rung& rung : kRungs) {
        if (isOfdm(rung)) unmeasured.push_back({rung.modulation, rx::ofdmDataCode(rung)});
    }
    for (const rx::RobustShape& next : unmeasured) {
        CHECK(shortChirpExtraMiss(next, 30.0) == 1.0);
        CHECK(!shortChirpPays(next, 30.0, kReadableBoundHz, 0.1, 0.82));
    }
}

}  // namespace ultra::rate
