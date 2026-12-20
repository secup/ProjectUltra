#include <cmath>
#include <cstddef>
#include <limits>

#include "check.hpp"
#include "rate/chirp_choice.hpp"

namespace ultra::rate {

// The table is the measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share held above the highest; fewer misses at every higher
// reading.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    const auto& table = kShortChirpExtraMiss;
    for (const ExtraMiss& point : table)
        CHECK_NEAR(shortChirpExtraMiss(point.reading_db), point.share, 1e-12);
    const double middle = (table[1].reading_db + table[2].reading_db) / 2.0;
    CHECK_NEAR(shortChirpExtraMiss(middle), (table[1].share + table[2].share) / 2.0, 1e-12);
    CHECK(shortChirpExtraMiss(table.front().reading_db - 0.01) == 1.0);
    CHECK(shortChirpExtraMiss(std::numeric_limits<double>::quiet_NaN()) == 1.0);
    CHECK(shortChirpExtraMiss(30.0) == table.back().share);
    for (std::size_t k = 1; k < table.size(); ++k)
        CHECK(table[k].share < table[k - 1].share);
}

// A short chirp pays where its extra misses cost less in retries than the airtime it saves: at
// each measured reading the decision turns at retry = saved / share (2 % either side), and a
// higher reading pays at any retry a lower one pays at; no reading, no short chirp.
ULTRA_TEST(aShortChirpPaysWhereItsMissesCostLessThanItSaves) {
    constexpr double kSaved = 0.82;
    for (const ExtraMiss& point : kShortChirpExtraMiss) {
        const double edge = kSaved / point.share;
        CHECK(shortChirpPays(point.reading_db, 0.98 * edge, kSaved));
        CHECK(!shortChirpPays(point.reading_db, 1.02 * edge, kSaved));
        CHECK(shortChirpPays(point.reading_db + 1.0, 0.98 * edge, kSaved));
    }
    CHECK(!shortChirpPays(std::numeric_limits<double>::quiet_NaN(), 0.1, kSaved));
    CHECK(!shortChirpPays(kShortChirpExtraMiss.front().reading_db - 6.0, 0.1, kSaved));
}

}  // namespace ultra::rate
