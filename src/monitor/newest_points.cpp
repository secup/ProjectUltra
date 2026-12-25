#include "monitor/newest_points.hpp"

#include <algorithm>
#include <utility>

#include "phy/robust_family.hpp"

namespace ultra::monitor {

void NewestPoints::note(std::span<rx::RxEvent> frames) {
    for (rx::RxEvent& event : frames) {
        if (engine::takePoints(event, points_))
            fresh_ = true;
        else if (event.kind == rx::RxEventKind::FrameDecoded &&
                 phy::robustModemRow(event.modulation))
            robust_end_ = std::max(robust_end_, event.evidence.end);
    }
}

bool NewestPoints::take(engine::MemberPoints& points) {
    if (!std::exchange(fresh_, false)) return false;
    points = points_;
    return true;
}

}  // namespace ultra::monitor
