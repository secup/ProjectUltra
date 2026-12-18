// Rendering ahead (docs/design/engine.md, Turn timing): while a DATA burst is on the air, and the
// station deaf for it, the next burst's new members and head render into the cache, so the burst
// after the ACK has only its joins left to make.

#include <cstddef>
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
    // The time to render in is the burst on the air's, as it went: a tail burst's shorter (link.md,
    // The tail), a chirpless one's without its anchor.
    const DataSender::SentBurst& on_air = data_tx->lastBurst();
    const SampleTime air = dataBurstSamples(data_tx->band(), on_air.rung, on_air.slots.size(),
                                            on_air.anchor != TraceAnchor::Omitted);
    const std::size_t members =
        framesRenderedAhead(air, settings.frame_render_bound, ahead->frames.size());
    if (members == 0) return;
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(phy::ofdmOf(data_tx->band()), ahead->rung,
                       rx::ofdmDataCode(*rungOfCode(ahead->rung)).air_bits);
    if (!shape) return;
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    render_cache.prepareHead(tables, ahead->descriptor_air, ahead->order, true);
    for (std::size_t k = 0; k < members; ++k)
        render_cache.prepare(tables, ahead->rung, ahead->frames[k].air);
}

}  // namespace ultra::engine
