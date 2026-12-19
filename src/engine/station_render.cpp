#include <atomic>
#include <cstddef>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "engine/data_geometry.hpp"
#include "engine/render_ahead.hpp"
#include "engine/station_impl.hpp"
#include "link/arq.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"

namespace ultra::engine {

RenderAhead::RenderAhead(AheadTime time, DataSender::Ahead ahead, phy::OfdmTables tables)
    : time_(time), ahead_(std::move(ahead)), tables_(std::move(tables)) {}

std::optional<RenderAhead> RenderAhead::plan(const DataSender& sender, AheadTime time) {
    const std::size_t limit =
        framesRenderedAhead(time.until - time.from, time.frame_bound, link::kMaxWindow);
    if (limit == 0 || !sender.awaitingEnd()) return std::nullopt;
    auto ahead = sender.ahead(limit);
    if (!ahead || ahead->frames.empty()) return std::nullopt;
    const auto shape = phy::ofdmShape(phy::ofdmOf(sender.band()), ahead->rung,
                                      rx::ofdmDataCode(*rungOfCode(ahead->rung)).air_bits);
    if (!shape) return std::nullopt;
    return RenderAhead(time, std::move(*ahead), phy::ofdmTables(*shape));
}

bool RenderAhead::step(tx::OfdmRenderCache& cache, SampleTime now) {
    if (next_ > ahead_.frames.size()) return false;
    if (now < time_.from) return true;
    // Don't start the head alone. Recheck the clock even if planning left ample time:
    // encoding, a delayed control step or a slow render can consume the remaining budget.
    if ((time_.until - now) / time_.frame_bound < (next_ == 0 ? 2 : 1)) return false;
    if (next_ == 0)
        cache.prepareHead(tables_, ahead_.descriptor_air, ahead_.order, true);
    else
        cache.prepare(tables_, ahead_.rung, ahead_.frames[next_ - 1].air);
    ++next_;
    return next_ <= ahead_.frames.size();
}

void StationCore::Impl::renderStep(SampleTime now) {
    const auto current = [this] {
        return data_tx && data_tx->awaitingEnd() && !open_turn && keyed.size() == 1 &&
               keyed.front().kind == KeyedJob::Kind::Data &&
               data_generation == keyed.front().generation && playout.busy() &&
               !stopping.load(std::memory_order_acquire);
    };
    if (burst_pump) {
        ahead.reset();
        burst_pump->pump(now);
        if (!burst_pump->done()) return;
        measured_render.store(burst_pump->slowestRender(), std::memory_order_relaxed);
        const auto time = burst_pump->aheadTime(now);
        burst_pump.reset();
        if (time && current()) ahead = RenderAhead::plan(*data_tx, *time);
        return;  // let control take reports and commands again before the speculative head
    }
    if (!ahead) return;
    // As in BurstPump::position, allow for the period the card may already be playing.
    const SampleTime card = settings.threading == Threading::Threads
                                ? card_now.load(std::memory_order_acquire) + period_size
                                : now;
    if (!current() || !ahead->step(render_cache, card)) ahead.reset();
}

}  // namespace ultra::engine
