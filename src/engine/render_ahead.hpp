#pragma once

// Speculative work for one fully rendered DATA burst. The sender remains the sole owner of its
// transfer. Only the proposed air bytes and waveform tables survive into a later control step.

#include <cstddef>
#include <optional>

#include "base/sample_time.hpp"
#include "engine/burst_pump.hpp"
#include "engine/data_sender.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_render_cache.hpp"

namespace ultra::engine {

class RenderAhead {
   public:
    static std::optional<RenderAhead> plan(const DataSender& sender, AheadTime time);

    // Prepare at most one frame. True while another step is needed. Late work is discarded.
    bool step(tx::OfdmRenderCache& cache, SampleTime now);

   private:
    RenderAhead(AheadTime time, DataSender::Ahead ahead, phy::OfdmTables tables);

    AheadTime time_;
    DataSender::Ahead ahead_;
    phy::OfdmTables tables_;
    std::size_t next_ = 0;  // the head, then the unsent members
};

}  // namespace ultra::engine
