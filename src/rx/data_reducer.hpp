#pragma once

// Optional reduction of the same attempt as the member's other evidence
// (docs/design/rx.md, DATA measurements and cost). The receiver borrows the reducer.
// It must outlive every pending reader and keep no references to the cells.

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"

namespace ultra::rx {

class DataReducer {
   public:
    virtual ~DataReducer() = default;

    virtual phy::MemberInformation reduce(const phy::OfdmGeometry& geometry, RungCode rung,
                                          const phy::OfdmTables& tables,
                                          const phy::OfdmSoftCells& soft) const = 0;
};

}  // namespace ultra::rx
