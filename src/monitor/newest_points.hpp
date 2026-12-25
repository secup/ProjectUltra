#pragma once

// The constellation of the OFDM DATA member read last, whoever sent it, for a frontend to draw.

#include <span>

#include "base/sample_time.hpp"
#include "engine/member_points.hpp"
#include "rx/rx_event.hpp"

namespace ultra::monitor {

class NewestPoints {
   public:
    // A step's frames, once nothing else needs their cells: they are gone from them after.
    void note(std::span<rx::RxEvent> frames);
    // The newest member's since the last take; false, `points` untouched, when there is none.
    bool take(engine::MemberPoints& points);
    // One past the last sample of the latest robust frame decoded, which has no constellation.
    SampleTime robustEnd() const { return robust_end_; }

   private:
    engine::MemberPoints points_;
    bool fresh_ = false;
    SampleTime robust_end_ = 0;
};

}  // namespace ultra::monitor
