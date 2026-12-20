#include "rate/chirp_choice.hpp"

#include <cmath>
#include <cstddef>

namespace ultra::rate {

double shortChirpExtraMiss(double reading_db) {
    const auto& table = kShortChirpExtraMiss;
    if (!(reading_db >= table.front().reading_db)) return 1.0;  // NaN included
    if (reading_db >= table.back().reading_db) return table.back().share;
    std::size_t k = 1;
    while (table[k].reading_db < reading_db)
        ++k;
    const ExtraMiss& low = table[k - 1];
    const ExtraMiss& high = table[k];
    const double t = (reading_db - low.reading_db) / (high.reading_db - low.reading_db);
    return low.share + t * (high.share - low.share);
}

bool shortChirpPays(double reading_db, double retry_s, double saved_s) {
    // Below what was measured, or without a reading (NaN): the full chirp, whatever a retry costs.
    if (!(reading_db >= kShortChirpExtraMiss.front().reading_db)) return false;
    return shortChirpExtraMiss(reading_db) * retry_s < saved_s;
}

}  // namespace ultra::rate
