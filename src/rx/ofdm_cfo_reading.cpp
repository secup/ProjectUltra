#include "rx/ofdm_cfo_reading.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <span>

namespace ultra::rx {

std::optional<sync::CfoReading> cfoReading(const OfdmDecision& decision) {
    if (!decision.accepted || decision.decode == OfdmDecode::Joined ||
        !std::isfinite(decision.read_cfo_hz) || !std::isfinite(decision.lts_residual_sigma_hz))
        return std::nullopt;
    return sync::CfoReading{.read_hz = decision.read_cfo_hz,
                            .measured_hz = decision.chirp_cfo_hz + decision.lts_residual_hz,
                            .sigma_hz = decision.lts_residual_sigma_hz};
}

double cfoSpanHz(const OfdmDecision& decision, const sync::CfoPrior& prior) {
    if (decision.decode == OfdmDecode::Joined) return kOfdmNaN;
    if (!std::isfinite(decision.read_cfo_hz)) return prior.bound_hz;
    double own_hz = std::numeric_limits<double>::infinity();
    if (const std::optional<sync::CfoReading> reading = cfoReading(decision))
        if (const auto certified = sync::certifiedBy(std::span(&*reading, 1)))
            own_hz = certified->bound_hz;
    return sync::boundAtGrid(decision.read_cfo_hz, own_hz, prior.hz, prior.bound_hz);
}

}  // namespace ultra::rx
