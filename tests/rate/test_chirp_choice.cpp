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

namespace ultra::rate {

// The rows are the shapes measured: rungs 1 and 2's DATA frames, as rx reads them.
const rx::RobustShape& rungOne() {
    return kShortChirpLosses.front().shape;
}

ULTRA_TEST(theMeasuredShapesAreTheSpreadDataRungs) {
    CHECK(kShortChirpLosses.size() == 2);
    for (std::size_t k = 0; k < kShortChirpLosses.size(); ++k) {
        const Rung* rung = rungOfCode(RungCode{static_cast<std::uint8_t>(k + 1)});
        CHECK(rung != nullptr && rung->modulation == Modulation::Spread);
        if (rung == nullptr) continue;
        CHECK(rx::sameShape(kShortChirpLosses[k].shape, rx::robustDataShape(*rung)));
    }
}

// The table is the measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share held above the highest; fewer misses at every higher
// reading.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    const auto& table = kSpreadDataExtraMiss;
    const auto miss = [](double reading_db) { return shortChirpExtraMiss(rungOne(), reading_db); };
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

// A short chirp pays where its extra misses cost less in retries than the airtime it saves: at
// each measured reading the decision turns at retry = saved / share (2 % either side), and a
// higher reading pays at any retry a lower one pays at; no reading, no short chirp.
ULTRA_TEST(aShortChirpPaysWhereItsMissesCostLessThanItSaves) {
    constexpr double kSaved = 0.82;
    const auto pays = [&](double reading_db, double retry_s) {
        return shortChirpPays(rungOne(), reading_db, retry_s, kSaved);
    };
    for (const ExtraMiss& point : kSpreadDataExtraMiss) {
        const double edge = kSaved / point.share;
        CHECK(pays(point.reading_db, 0.98 * edge));
        CHECK(!pays(point.reading_db, 1.02 * edge));
        CHECK(pays(point.reading_db + 1.0, 0.98 * edge));
    }
    CHECK(!pays(std::numeric_limits<double>::quiet_NaN(), 0.1));
    CHECK(!pays(kSpreadDataExtraMiss.front().reading_db - 6.0, 0.1));
}

// A frame of a shape never measured behind the short chirp takes the full one, at any reading and
// however cheap a retry (Codex on cut23): rung 3's DQPSK frame (it reads at the prior's centre),
// every OFDM rung's, and spread frames of the short call's lengths (frames 3 and 4: 160 bits at
// 224 and 336, tx::kShortCallCodes; 16 and 24 blocks against the DATA frames' 80 and 160).
ULTRA_TEST(anUnmeasuredShapeTakesTheFullChirp) {
    std::vector<rx::RobustShape> unmeasured{
        {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 224}},
        {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 336}}};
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
