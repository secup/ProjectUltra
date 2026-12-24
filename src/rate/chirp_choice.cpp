#include "rate/chirp_choice.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <span>

#include "rx/frame_span.hpp"

namespace ultra::rate {

namespace {

const ShortChirpLoss* measured(Band band, const rx::RobustShape& next) {
    const std::span<const ShortChirpLoss> losses =
        band == Band::Wide ? std::span<const ShortChirpLoss>(kWideShortChirpLosses)
                           : std::span<const ShortChirpLoss>(kNarrowShortChirpLosses);
    for (const ShortChirpLoss& loss : losses)
        if (rx::sameShape(loss.shape, next)) return &loss;
    return nullptr;
}

}  // namespace

double shortChirpExtraMiss(Band band, const rx::RobustShape& next, double reading_db) {
    const ShortChirpLoss* loss = measured(band, next);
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

bool shortChirpReadable(Band band, const rx::RobustShape& next, double prior_bound_hz) {
    const double limit_hz =
        band == Band::Wide ? rx::kWideShortPriorLimitHz : std::numeric_limits<double>::infinity();
    return measured(band, next) != nullptr && prior_bound_hz < limit_hz;  // NaN: false
}

bool shortChirpPays(Band band, const rx::RobustShape& next, double reading_db,
                    double prior_bound_hz, double retry_s, double saved_s) {
    // Not measured (the shape, at that prior, a reading below its table, or none): the full
    // chirp, whatever a retry costs.
    if (!shortChirpReadable(band, next, prior_bound_hz)) return false;
    if (!(reading_db >= measured(band, next)->table.front().reading_db)) return false;
    return shortChirpExtraMiss(band, next, reading_db) * retry_s < saved_s;
}

}  // namespace ultra::rate
