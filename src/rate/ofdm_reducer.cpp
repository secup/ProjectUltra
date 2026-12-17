#include "rate/ofdm_reducer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

#include "phy/ofdm_rx.hpp"
#include "rx/data_shape.hpp"

namespace ultra::rate {

std::optional<OfdmReducer> OfdmReducer::make(const phy::OfdmGeometry& geometry,
                                             std::span<const phy::OfdmPowers> powers) {
    if (powers.size() != phy::kOfdmDataRungs.size()) return std::nullopt;
    OfdmReducer reducer(geometry);
    reducer.models_.reserve(powers.size());
    for (std::size_t i = 0; i < powers.size(); ++i) {
        const auto code = phy::kOfdmDataRungs[i];
        auto model = OfdmRungModel::make(geometry, code, powers[i]);
        if (!model) return std::nullopt;
        reducer.models_.push_back(std::move(*model));

        // A comparison needs the same carrier and time for each coded cell.
        const auto member = rx::ofdmDataShape(geometry, code);
        if (!member) return std::nullopt;
        auto roles = phy::cellRoles(member->shape);
        if (i == 0)
            reducer.roles_ = std::move(roles);
        else if (reducer.roles_ != roles)
            return std::nullopt;
    }
    return reducer;
}

phy::MemberInformation OfdmReducer::reduce(const phy::OfdmGeometry& geometry, RungCode rung,
                                           const phy::OfdmTables& tables,
                                           const phy::OfdmSoftCells& soft) const {
    const auto member = rx::ofdmDataShape(geometry, rung);
    const auto& shape = tables.shape;
    if (!member || geometry != geometry_ || shape.geometry != geometry_ ||
        shape.modulation != member->shape.modulation || shape.air_bits != member->shape.air_bits ||
        shape.pilot_spacing != member->shape.pilot_spacing || tables.roles != roles_ ||
        soft.cells.size() != phy::kOfdmMemberCells)
        return {};

    const auto source = std::ranges::find(models_, rung, &OfdmRungModel::rung_);
    if (source == models_.end()) return {};
    phy::MemberInformation result;
    result.per_bit.fill(0.0);
    for (std::size_t i = 0; i < roles_.size(); ++i) {
        const auto role = roles_[i];
        if (role < 0) continue;
        const double g = soft.cells[static_cast<std::size_t>(role)].g;
        if (!std::isfinite(g) || g < 0.0) return {};
        if (g == 0.0) continue;

        const std::size_t k = i % geometry_.carriers;
        const double noise = source->bins_[k].pilot.noiseFrom(g);
        if (noise <= 0.0) ++result.censored_cells;
        for (std::size_t j = 0; j < models_.size(); ++j) {
            const auto& target = models_[j];
            const double sinr = target.bins_[k].data.translated(g, noise);
            result.per_bit[j] += target.curve_.at(sinr);
        }
    }
    for (double& value : result.per_bit)
        value /= static_cast<double>(phy::kOfdmMemberCells);
    return result;
}

phy::EquivalentSnr OfdmReducer::equivalent(const phy::MemberInformation& member,
                                           RungCode target) const {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        if (models_[i].rung_ == target) return models_[i].curve_.inverse(member.per_bit[i]);
    }
    return {std::numeric_limits<double>::quiet_NaN(), phy::CurveLimit::Invalid};
}

}  // namespace ultra::rate
