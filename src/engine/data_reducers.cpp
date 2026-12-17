#include "engine/data_reducers.hpp"

#include <array>
#include <cassert>
#include <cstddef>

#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_rung_model.hpp"
#include "tx/ofdm_powers.hpp"

namespace ultra::engine {

namespace {

// The geometry's reducer from tx's powers, one set per phy::kOfdmDataRungs entry in its order.
// Both tables come from one build, so a refusal is a defect, not a runtime condition.
std::optional<rate::OfdmReducer> reducerOf(const phy::OfdmGeometry& geometry) {
    std::array<phy::OfdmPowers, phy::kOfdmDataRungs.size()> powers{};
    for (std::size_t i = 0; i < phy::kOfdmDataRungs.size(); ++i) {
        const std::optional<phy::OfdmPowers> held =
            tx::ofdmRungPowers(geometry, phy::kOfdmDataRungs[i]);
        if (!held) return std::nullopt;
        powers[i] = *held;
    }
    return rate::OfdmReducer::make(geometry, powers);
}

}  // namespace

const DataReducers& DataReducers::shared() {
    // A function-local static: its initialisation is thread-safe, and readers only ever see it
    // built.
    static const DataReducers reducers;
    return reducers;
}

DataReducers::DataReducers()
    : wide_(reducerOf(phy::kWideOfdm)), narrow_(reducerOf(phy::kNarrowOfdm)) {
    assert(wide_.has_value() && narrow_.has_value());
}

const rate::OfdmReducer* DataReducers::reducerFor(const phy::OfdmGeometry& geometry) const {
    if (geometry == phy::kWideOfdm && wide_) return &*wide_;
    if (geometry == phy::kNarrowOfdm && narrow_) return &*narrow_;
    return nullptr;
}

}  // namespace ultra::engine
