// Rendering ahead (docs/design/engine.md, Turn timing): while a DATA burst is on the air, and the
// station deaf for it, the next burst's new members and head render into the cache, so the burst
// after the ACK has only its joins left to make.

#include <optional>

#include "base/rung.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::engine {

// What the next burst carries if its answer keeps the rung and the epoch: an answer that moves
// either leaves these unused, and the cache drops them.
void StationCore::Impl::renderAhead() {
    if (!data_tx) return;
    const std::optional<DataSender::Ahead> ahead = data_tx->ahead();
    if (!ahead) return;
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(
        kDataOfdmGeometry, ahead->rung, rx::ofdmDataCode(*rungOfCode(ahead->rung)).air_bits);
    if (!shape) return;
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    render_cache.prepareHead(tables, ahead->descriptor_air, ahead->order);
    for (const tx::TxFrame& frame : ahead->frames)
        render_cache.prepare(tables, ahead->rung, frame.air);
}

}  // namespace ultra::engine
