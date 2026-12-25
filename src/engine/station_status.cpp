#include "engine/station_status.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <optional>
#include <span>

#include "engine/station_impl.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

void StatusKeeper::note(const StationEvent& event) {
    using Kind = StationEventKind;
    if (event.kind == Kind::Calling) heard_snr_db_.reset();
    if (event.kind == Kind::Calling || event.kind == Kind::Connected) rung_ = event.data_rung;
    if (event.kind == Kind::FrameSent && event.data_rung != kNoRung) rung_ = event.data_rung;
    if (event.kind != Kind::FrameHeard) return;
    if (event.frame_kind != rx::RxEventKind::FrameDecoded &&
        event.frame_kind != rx::RxEventKind::DescriptorDecoded)
        return;
    // A robust burst has no descriptor, and an OFDM one may lose it: a member's shape names the
    // rung too.
    const std::optional<RungCode> shape = rx::rungOfShape(event.modulation, event.code);
    if (event.data_rung != kNoRung)
        rung_ = event.data_rung;
    else if (shape)
        rung_ = *shape;
    if (std::isfinite(event.evidence.channel_snr_db)) heard_snr_db_ = event.evidence.channel_snr_db;
}

void StatusKeeper::publish(const StationStatus& next) {
    const std::unique_lock lock(mutex_, std::try_to_lock);
    if (lock.owns_lock()) published_ = next;
}

StationStatus StatusKeeper::read() const {
    const std::scoped_lock lock(mutex_);
    return published_;
}

void StatusKeeper::noteHeard(std::span<const float> samples) {
    float peak = 0.0F;
    for (const float sample : samples)
        peak = std::max(peak, std::abs(sample));
    // Only a take comes between the two: at worst this block's peak counts in the next one.
    if (peak > peak_.load(std::memory_order_relaxed)) peak_.store(peak, std::memory_order_relaxed);
}

std::optional<CallWait> StationCore::Impl::callWait() const {
    if (calls->state() != session::CallState::Calling || !calls->callUnsent()) return std::nullopt;
    if (calls->disconnectQueued()) return CallWait{.why = CallWait::Why::CallClosing};
    // What is still on the air may yet move the bound: its report does.
    const std::optional<SampleTime> due = calls->nextJobAt();
    if (!due || *due <= step_from + period_size) return std::nullopt;
    return CallWait{.why = CallWait::Why::PeerMayAnswer, .until = due};
}

void StationCore::Impl::publishStatus() {
    StationStatus next{};
    next.call = calls->state();
    next.receiving = receiving;
    next.answering = calls->answering();
    if (sense) next.frequency = FrequencyStatus{watch.reading(), watch.waitingSince()};
    next.call_waits = callWait();
    next.ident_owed = !closing && calls->owesIdent();
    if (next.call != session::CallState::Idle) {
        next.peer = calls->peer();
        next.callsign = calls->peerCallsign();
        next.seq = calls->callSeq();
        next.band = calls->band();
        next.rung = shown.rung();
        next.heard_snr_db = shown.heardSnrDb();
        // A closing call's receiver outlives the call: its transfer is over.
        if (data_generation && calls->setupGeneration() == data_generation) {
            if (data_tx)
                next.transfer =
                    TransferProgress{true, data_tx->acknowledged(), data_tx->streamBytes()};
            else if (data_rx)
                next.transfer =
                    TransferProgress{false, data_rx->heldBytes(), data_rx->streamBytes()};
        }
    }
    shown.publish(next);
}

StationStatus StationCore::status() const {
    return impl_->shown.read();
}

bool StationCore::hears(SampleTime at) const {
    return impl_->hears(at);
}

float StationCore::takeHeardPeak() {
    return impl_->shown.takePeak();
}

}  // namespace ultra::engine
