#pragma once

// Per-cell OFDM information for the receiver worker (docs/design/rate.md).

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "rate/ofdm_rung_model.hpp"
#include "rx/data_reducer.hpp"

namespace ultra::rate {

class OfdmReducer final : public rx::DataReducer {
   public:
    // At configuration, copy one power table per phy::kOfdmDataRungs entry.
    static std::optional<OfdmReducer> make(const phy::OfdmGeometry& geometry,
                                           std::span<const phy::OfdmPowers> powers);

    // Information per coded bit across the whole member, including erasures.
    phy::MemberInformation reduce(const phy::OfdmGeometry& geometry, RungCode rung,
                                  const phy::OfdmTables& tables,
                                  const phy::OfdmSoftCells& soft) const override;

    // Use the same target curve as reduce. Missing evidence and non-OFDM
    // targets give CurveLimit::Invalid. An outage reaches the low limit.
    phy::EquivalentSnr equivalent(const phy::MemberInformation& member, RungCode target) const;

   private:
    explicit OfdmReducer(const phy::OfdmGeometry& geometry) : geometry_(geometry) {}

    phy::OfdmGeometry geometry_;
    std::vector<OfdmRungModel> models_;
    std::vector<std::int32_t> roles_;
};

}  // namespace ultra::rate
