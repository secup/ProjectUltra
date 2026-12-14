#include "rate/ofdm_rung_model.hpp"

#include <algorithm>
#include <cmath>

#include "rx/data_shape.hpp"

namespace ultra::rate {

namespace {

bool validPowers(std::size_t count, std::span<const double> coherent,
                 std::span<const double> distortion) {
    return coherent.size() == count && distortion.size() == count &&
           std::ranges::all_of(coherent, [](double p) { return std::isfinite(p) && p > 0.0; }) &&
           std::ranges::all_of(distortion, [](double d) { return std::isfinite(d) && d >= 0.0; });
}

}  // namespace

std::optional<OfdmRungModel> OfdmRungModel::make(const phy::OfdmGeometry& geometry, RungCode rung,
                                                 OfdmPowers powers) {
    if (geometry != phy::kWideOfdm && geometry != phy::kNarrowOfdm) return std::nullopt;
    const auto member = rx::ofdmDataShape(geometry, rung);
    if (!member || !validPowers(geometry.carriers, powers.data_coherent, powers.data_distortion) ||
        !validPowers(geometry.carriers, powers.pilot_coherent, powers.pilot_distortion))
        return std::nullopt;
    return OfdmRungModel(rung, member->shape, powers);
}

OfdmRungModel::OfdmRungModel(RungCode rung, const phy::OfdmShape& shape, OfdmPowers powers)
    : rung_(rung), carriers_(shape.geometry.carriers), curve_(shape.modulation) {
    for (std::size_t k = 0; k < carriers_; ++k) {
        bins_[k].data = {powers.data_coherent[k], powers.data_distortion[k]};
        bins_[k].pilot = {powers.pilot_coherent[k], powers.pilot_distortion[k]};
    }
    const auto tables = phy::ofdmTables(shape);
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const auto role = tables.roles[i];
        if (role != phy::kPilotCell && role != phy::kSpareCell) ++bins_[i % carriers_].coded;
    }
}

std::optional<MemberEstimate> OfdmRungModel::decodeFrom(
    const OfdmRungModel& source, const phy::OfdmDataEvidence& reading) const {
    return estimate(source, reading, Domain::Data);
}

std::optional<MemberEstimate> OfdmRungModel::meterFrom(const OfdmRungModel& source,
                                                       const phy::OfdmDataEvidence& reading) const {
    return estimate(source, reading, Domain::Pilot);
}

std::optional<MemberEstimate> OfdmRungModel::estimate(const OfdmRungModel& source,
                                                      const phy::OfdmDataEvidence& reading,
                                                      Domain domain) const {
    if (source.carriers_ != carriers_ || reading.carriers != carriers_) return std::nullopt;
    const bool identity = domain == Domain::Pilot && source.rung_ == rung_;
    double sum = 0.0;
    std::size_t heard = 0;
    std::size_t censored = 0;
    for (std::size_t k = 0; k < carriers_; ++k) {
        const auto& bin = reading.bins[k];
        if (bin.coded != source.bins_[k].coded || bin.coded != bins_[k].coded ||
            bin.erased > bin.coded || !std::isfinite(bin.sinr) || bin.sinr < 0.0F)
            return std::nullopt;
        const std::size_t used = bin.coded - bin.erased;
        if ((used == 0) != (bin.sinr == 0.0F)) return std::nullopt;
        if (used == 0) continue;

        const Power from = source.bins_[k].pilot;
        const Power to = domain == Domain::Pilot ? bins_[k].pilot : bins_[k].data;
        double sinr = bin.sinr;
        const double noise = from.coherent / sinr - from.distortion;
        if (noise <= 0.0) {
            // The reading cannot resolve the external noise. Grant no gain
            // and respect the candidate's own distortion ceiling.
            ++censored;
            if (!identity && to.distortion > 0.0)
                sinr = std::min(sinr, to.coherent / to.distortion);
        } else if (!identity) {
            sinr = to.coherent / (noise + to.distortion);
        }
        sum += static_cast<double>(used) * curve_.at(sinr);
        heard += used;
    }
    const double mean = sum / static_cast<double>(phy::kOfdmMemberCells);
    return MemberEstimate{mean, curve_.inverse(mean), heard, censored};
}

}  // namespace ultra::rate
