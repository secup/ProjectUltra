#include "sweep_common/if_filter.hpp"

#include <vector>

#include "sweep_common/options.hpp"
#include "sweep_common/statistics.hpp"

namespace ultra::sweep {

std::optional<sim::IfFilter> parseIfFilter(const std::string& text) {
    const std::optional<std::vector<double>> values = parseNumbers(text);
    if (!values || values->size() < 2 || values->size() > 4) return std::nullopt;
    sim::IfFilterConfig config{.low_hz = (*values)[0], .high_hz = (*values)[1]};
    if (values->size() > 2) config.transition_hz = (*values)[2];
    if (values->size() > 3) config.tilt_db = (*values)[3] + 0.0;  // -0 reads as 0
    return sim::IfFilter::design(config);
}

std::string ifFilterText(const std::optional<sim::IfFilter>& filter) {
    if (!filter) return "none";
    const sim::IfFilterConfig& config = filter->config();
    std::string text = exact(config.low_hz) + "-" + exact(config.high_hz) + " Hz";
    if (config.transition_hz != sim::IfFilterConfig{}.transition_hz)
        text += " skirt " + exact(config.transition_hz) + " Hz";
    if (config.tilt_db != 0.0) text += " tilt " + exact(config.tilt_db) + " dB";
    return text;
}

}  // namespace ultra::sweep
