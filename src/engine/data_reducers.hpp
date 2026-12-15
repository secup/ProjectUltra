// The station's OFDM DATA reducers (docs/design/engine.md, The DATA readings): one per geometry,
// built once from the transmitter's powers at each rung's held setting, alive as long as the
// station. rx borrows one into every OFDM burst it expects; each decoded or failed DATA member's
// event then carries its information for all ten OFDM targets. Readings only: no decision reads
// them yet.

#pragma once

#include <optional>

#include "phy/ofdm.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/data_reducer.hpp"

namespace ultra::engine {

class DataReducers {
   public:
    DataReducers();

    // The geometry's reducer; null for any other geometry (rx then leaves the readings NaN).
    const rx::DataReducer* reducerFor(const phy::OfdmGeometry& geometry) const;

   private:
    std::optional<rate::OfdmReducer> wide_;
    std::optional<rate::OfdmReducer> narrow_;
};

}  // namespace ultra::engine
