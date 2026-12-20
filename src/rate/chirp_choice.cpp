#include "rate/chirp_choice.hpp"

#include <cmath>
#include <cstddef>

#include "rx/frame_span.hpp"

namespace ultra::rate {

namespace {

const ShortChirpLoss* measured(const rx::RobustShape& next) {
    for (const ShortChirpLoss& loss : kShortChirpLosses)
        if (rx::sameShape(loss.shape, next)) return &loss;
    return nullptr;
}

}  // namespace

double shortChirpExtraMiss(const rx::RobustShape& next, double reading_db) {
    const ShortChirpLoss* loss = measured(next);
    if (!loss) return 1.0;
    const auto& table = loss->table;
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

bool shortChirpPays(const rx::RobustShape& next, double reading_db, double retry_s,
                    double saved_s) {
    // Not measured (the shape, a reading below its table, or none): the full chirp, whatever a
    // retry costs.
    const ShortChirpLoss* loss = measured(next);
    if (!loss || !(reading_db >= loss->table.front().reading_db)) return false;
    return shortChirpExtraMiss(next, reading_db) * retry_s < saved_s;
}

}  // namespace ultra::rate
