#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/chirp_choice.hpp"

namespace ultra::rate {

// Spread's table, the one measured.
const std::array<ExtraMiss, 4>& spreadTable() {
    CHECK(kShortChirpLosses.front().modulation == Modulation::Spread);
    return kShortChirpLosses.front().table;
}

// The table is the measurement: its points as measured, linear between them, nothing assumed
// below the lowest point, the last share held above the highest; fewer misses at every higher
// reading.
ULTRA_TEST(theShortChirpsExtraMissFollowsItsMeasurement) {
    const auto& table = spreadTable();
    const auto miss = [](double reading_db) {
        return shortChirpExtraMiss(Modulation::Spread, reading_db);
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

// A short chirp pays where its extra misses cost less in retries than the airtime it saves: at
// each measured reading the decision turns at retry = saved / share (2 % either side), and a
// higher reading pays at any retry a lower one pays at; no reading, no short chirp.
ULTRA_TEST(aShortChirpPaysWhereItsMissesCostLessThanItSaves) {
    constexpr double kSaved = 0.82;
    const auto pays = [&](double reading_db, double retry_s) {
        return shortChirpPays(Modulation::Spread, reading_db, retry_s, kSaved);
    };
    for (const ExtraMiss& point : spreadTable()) {
        const double edge = kSaved / point.share;
        CHECK(pays(point.reading_db, 0.98 * edge));
        CHECK(!pays(point.reading_db, 1.02 * edge));
        CHECK(pays(point.reading_db + 1.0, 0.98 * edge));
    }
    CHECK(!pays(std::numeric_limits<double>::quiet_NaN(), 0.1));
    CHECK(!pays(spreadTable().front().reading_db - 6.0, 0.1));
}

// A frame of a modulation never measured behind the short chirp takes the full one, at any reading
// and however cheap a retry (DQPSK reads at the prior's centre and loses frames a spread read
// finds: Codex on cut23).
ULTRA_TEST(anUnmeasuredModulationTakesTheFullChirp) {
    for (const Modulation next : {Modulation::Dqpsk, Modulation::Qpsk, Modulation::Psk8,
                                  Modulation::Qam16, Modulation::Qam32, Modulation::Qam64}) {
        CHECK(shortChirpExtraMiss(next, 30.0) == 1.0);
        CHECK(!shortChirpPays(next, 30.0, 0.1, 0.82));
    }
}

}  // namespace ultra::rate
