#include "engine/member_points.hpp"

#include <cassert>
#include <optional>
#include <utility>
#include <vector>

#include "phy/constellation.hpp"
#include "rx/data_shape.hpp"

namespace ultra::engine {

bool takePoints(rx::RxEvent& event, MemberPoints& points) {
    const std::vector<phy::CellStatistic> cells = std::exchange(event.cells, {});
    const std::optional<RungCode> rung = rx::rungOfShape(event.modulation, event.code);
    if (cells.empty() || !rung) return false;
    assert(cells.size() <= points.cells.size());
    const auto shape = rx::ofdmDataShape(phy::ofdmOf(event.evidence.band), *rung);
    points.modulation = event.modulation;
    points.rung = *rung;
    points.band = event.evidence.band;
    points.decoded = event.kind == rx::RxEventKind::FrameDecoded;
    points.end = event.evidence.end;
    points.samples = shape ? static_cast<SampleTime>(phy::frameSamples(shape->shape)) : 0;
    points.evm_db = -event.evidence.data_evidence.hard_evm_db;
    points.count = 0;
    for (const phy::CellStatistic& cell : cells)
        if (cell.g > 0.0F && points.count < points.cells.size())
            points.cells[points.count++] = {
                .i = cell.z.real() / cell.g, .q = cell.z.imag() / cell.g, .noise = 1.0F / cell.g};
    return true;
}

}  // namespace ultra::engine
