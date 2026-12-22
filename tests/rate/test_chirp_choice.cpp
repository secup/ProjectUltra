#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/chirp_choice.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/short_read.hpp"
#include "sync/chirp.hpp"

namespace ultra::rate {

namespace {

// A prior every row's table holds at: a frame just read at its own chirp, in a call's turn.
constexpr double kReadableBoundHz = 1.0;

}  // namespace

// One row per DATA rung, its frame's shape as rx reads it: spread's two on one table, DQPSK's on
// its own, every OFDM rung on the anchor's.
ULTRA_TEST(everyDataRungHasItsRow) {
    for (std::size_t k = 0; k < kRungs.size(); ++k) {
        const Rung& rung = kRungs[k];
        CHECK(rx::sameShape(kShortChirpLosses[k].shape, rx::dataShapeOf(rung)));
        const ExtraMiss* table = isOfdm(rung) ? kOfdmAnchorExtraMiss.data()
                                 : rung.modulation == Modulation::Spread
                                     ? kSpreadDataExtraMiss.data()
                                     : kDqpskDataExtraMiss.data();
        CHECK(kShortChirpLosses[k].table.data() == table);
    }
}

// The short call's frames 3 and 4 at each code: a lost one costs about 30 s, the fallback to the
// full Connect, so the short chirp pays from about +2 dB at 224 bits and -1 dB at 336.
ULTRA_TEST(theShortCallsFramesHaveTheirRows) {
    constexpr double kFallbackS = 30.0;
    const auto pays = [](std::size_t air_bits, double reading_db) {
        return shortChirpPays(
            {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = air_bits}},
            reading_db, kReadableBoundHz, kFallbackS, 0.82);
    };
    CHECK(pays(224, 2.5) && !pays(224, 1.5));
    CHECK(pays(336, -0.5) && !pays(336, -1.5));
}

// An OFDM burst goes Short only from a 10 dB reading (the user's rule: a good link), where the
// anchor's miss (1.5 %) pays against a lost burst's retry; below it, Full however cheap a retry.
ULTRA_TEST(anOfdmBurstIsShortFromTenDb) {
    for (const Rung& rung : kRungs) {
        if (!isOfdm(rung)) continue;
        const rx::RobustShape shape = rx::dataShapeOf(rung);
        CHECK(shortChirpExtraMiss(shape, 9.9) == 1.0);
        CHECK(!shortChirpPays(shape, 9.9, kReadableBoundHz, 0.1, 0.82));
        CHECK(shortChirpExtraMiss(shape, 10.0) == 0.015);
        CHECK(shortChirpPays(shape, 10.0, kReadableBoundHz, 20.0, 0.82));
        CHECK(!shortChirpPays(shape, 30.0, kReadableBoundHz, 60.0, 0.82));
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
        if (table.size() >= 2) {  // linear between its first two points
            const double middle = (table[0].reading_db + table[1].reading_db) / 2.0;
            CHECK_NEAR(miss(middle), (table[0].share + table[1].share) / 2.0, 1e-12);
        }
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

// A table holds at every prior rx reads its frames at: a bound under the short chirp's own phantom
// bound (19.2 Hz), where rx turns to the chirp's own estimate, which no table measured; no bound
// (NaN) and no row, never.
ULTRA_TEST(aTableHoldsAtThePriorsRxReadsAt) {
    CHECK(rx::kWideShortPriorLimitHz == sync::phantomBoundHz(sync::kWideShortChirp));
    for (const ShortChirpLoss& row : kShortChirpLosses) {
        CHECK(shortChirpReadable(row.shape, rx::kWideShortPriorLimitHz - 0.01));
        CHECK(!shortChirpReadable(row.shape, rx::kWideShortPriorLimitHz));
    }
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
}

// A shape never measured behind the short chirp takes the full one, at any reading and however
// cheap a retry (Codex on cut23): a full Connect's frame.
ULTRA_TEST(anUnmeasuredShapeTakesTheFullChirp) {
    const rx::RobustShape next{.modulation = Modulation::Spread,
                               .code = {.info_bits = 304, .air_bits = 1408}};
    CHECK(!shortChirpReadable(next, kReadableBoundHz));
    CHECK(shortChirpExtraMiss(next, 30.0) == 1.0);
    CHECK(!shortChirpPays(next, 30.0, kReadableBoundHz, 0.1, 0.82));
}

}  // namespace ultra::rate
