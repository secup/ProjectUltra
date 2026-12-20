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
#include "tx/control_tx.hpp"

namespace ultra::rate {

// The rows are the shapes measured: rungs 1 and 2's DATA frames, as rx reads them, and the short
// call's frames 3 and 4 at each of tx's codes, as tx sends them.
ULTRA_TEST(theMeasuredShapesAreTheSpreadDataRungsAndTheShortCallsFrames) {
    CHECK(kShortChirpLosses.size() == 2 + tx::kShortCallCodes.size());
    for (std::size_t k = 0; k < 2; ++k) {
        const Rung* rung = rungOfCode(RungCode{static_cast<std::uint8_t>(k + 1)});
        CHECK(rung != nullptr && rung->modulation == Modulation::Spread);
        if (rung == nullptr) continue;
        CHECK(rx::sameShape(kShortChirpLosses[k].shape, rx::robustDataShape(*rung)));
    }
    for (std::size_t k = 0; k < tx::kShortCallCodes.size(); ++k) {
        const rx::RobustShape sent{tx::kControlModulation, tx::kShortCallCodes[k].spec};
        CHECK(rx::sameShape(kShortChirpLosses[2 + k].shape, sent));
    }
}

// Each table is its measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share held above the highest; fewer misses at every higher
// reading.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    for (const ShortChirpLoss& loss : kShortChirpLosses) {
        const auto& table = loss.table;
        const auto miss = [&](double reading_db) {
            return shortChirpExtraMiss(loss.shape, reading_db);
        };
        for (const ExtraMiss& point : table)
            CHECK_NEAR(miss(point.reading_db), point.share, 1e-12);
        const double middle = (table[1].reading_db + table[2].reading_db) / 2.0;
        CHECK_NEAR(miss(middle), (table[1].share + table[2].share) / 2.0, 1e-12);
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
    for (const ShortChirpLoss& loss : kShortChirpLosses) {
        const auto pays = [&](double reading_db, double retry_s) {
            return shortChirpPays(loss.shape, reading_db, retry_s, kSaved);
        };
        for (const ExtraMiss& point : loss.table) {
            const double edge = kSaved / point.share;
            CHECK(pays(point.reading_db, 0.98 * edge));
            CHECK(!pays(point.reading_db, 1.02 * edge));
            CHECK(pays(point.reading_db + 1.0, 0.98 * edge));
        }
        CHECK(!pays(std::numeric_limits<double>::quiet_NaN(), 0.1));
        CHECK(!pays(loss.table.front().reading_db - 6.0, 0.1));
    }
}

// At the short call's ~30 s fallback, frames 3 and 4 go Short from about 4.2 dB at 224 air bits
// and 2.6 dB at 336 (the station-pair sweep, #368), Full below.
ULTRA_TEST(theShortCallsFramesGoShortFromTheirMeasuredReading) {
    const auto pays = [](const rx::RobustShape& shape, double reading_db) {
        return shortChirpPays(shape, reading_db, 30.0, 0.82);
    };
    CHECK(pays(kShortCall224Shape, 4.3));
    CHECK(!pays(kShortCall224Shape, 4.1));
    CHECK(pays(kShortCall336Shape, 2.7));
    CHECK(!pays(kShortCall336Shape, 2.5));
}

// A frame of a shape never measured behind the short chirp takes the full one, at any reading and
// however cheap a retry (Codex on cut23): rung 3's DQPSK frame (it reads at the prior's centre),
// and every OFDM rung's.
ULTRA_TEST(anUnmeasuredShapeTakesTheFullChirp) {
    std::vector<rx::RobustShape> unmeasured;
    for (const Rung& rung : kRungs) {
        if (rung.modulation == Modulation::Spread) continue;
        unmeasured.push_back(isOfdm(rung) ? rx::RobustShape{rung.modulation, rx::ofdmDataCode(rung)}
                                          : rx::robustDataShape(rung));
    }
    for (const rx::RobustShape& next : unmeasured) {
        CHECK(shortChirpExtraMiss(next, 30.0) == 1.0);
        CHECK(!shortChirpPays(next, 30.0, 0.1, 0.82));
    }
}

}  // namespace ultra::rate
