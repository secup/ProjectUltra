// The OFDM DATA reducers (docs/design/engine.md, The DATA readings): one per geometry, built from
// the transmitter's powers at each rung's held setting. They depend on nothing but the two
// geometries, so the process holds one immutable set that every station shares (shared()). rx
// borrows one into every OFDM burst it expects; each decoded or failed DATA member's event then
// carries its information for all ten OFDM targets. Readings only: no decision reads them yet.

#pragma once

#include <optional>

#include "phy/ofdm.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/data_reducer.hpp"

namespace ultra::engine {

class DataReducers {
   public:
    // The process's one set: built on the first call (a station's construction), thread-safe,
    // never changed after, and destroyed after every station built since.
    static const DataReducers& shared();

    DataReducers(const DataReducers&) = delete;
    DataReducers& operator=(const DataReducers&) = delete;
    DataReducers(DataReducers&&) = delete;
    DataReducers& operator=(DataReducers&&) = delete;
    ~DataReducers() = default;

    // The geometry's reducer; null for any other geometry (rx then leaves the readings NaN).
    const rate::OfdmReducer* reducerFor(const phy::OfdmGeometry& geometry) const;

   private:
    DataReducers();

    std::optional<rate::OfdmReducer> wide_;
    std::optional<rate::OfdmReducer> narrow_;
};

}  // namespace ultra::engine
