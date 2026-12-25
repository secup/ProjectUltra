#include "app/call_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "rx/rx_event.hpp"

namespace ultra::app {

namespace {

const char* reasonOf(engine::TransferEnd end) {
    switch (end) {
        case engine::TransferEnd::SendsSpent:
        case engine::TransferEnd::NoProgress:
            return "too little got through";
        case engine::TransferEnd::LinkLost:
            return "nothing more was heard from the other station";
        case engine::TransferEnd::FileCorrupt:
            return "it arrived damaged";
        case engine::TransferEnd::PeerClosed:
            return "the other station ended the call";
        case engine::TransferEnd::PeerUnidentified:
            return "the other station never gave its callsign";
        case engine::TransferEnd::None:
            break;
    }
    return "no reason given";
}

std::string shown(const std::string& peer) {
    return peer.empty() ? "a station not known by name" : peer;
}

}  // namespace

std::string CallTracker::nameOf(wire::StationHash station) const {
    const auto name = names_.find(station.value);
    return name == names_.end() ? std::string{} : name->second;
}

void CallTracker::dialled(const wire::Callsign& to, std::vector<std::uint64_t> batch) {
    const wire::StationHash hash = wire::hashCallsign(to);
    names_[hash.value] = callsignText(to);
    dial_ = Dial{.to = hash, .batch = std::move(batch)};
    status_.phase = CallPhase::Calling;
    status_.peer = callsignText(to);
    status_.cfo_hz.reset();
    notice("calling " + status_.peer);
}

void CallTracker::hungUp() {
    if (dial_ && !dial_->begun && status_.phase == CallPhase::Calling) callOver({});
}

void CallTracker::take(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    switch (event.kind) {
        case Kind::Calling:  // once an attempt
            answering_ = false;
            status_.phase = CallPhase::Calling;
            status_.peer = nameOf(event.peer);
            if (dial_) dial_->begun = true;
            break;
        case Kind::Connected:
            connected(event);
            break;
        case Kind::CallFailed:
            notice(shown(nameOf(event.peer)) + " did not take the call");
            callOver("the call failed");
            break;
        case Kind::Disconnected:
            notice("the call with " + shown(nameOf(event.peer)) + " ended");
            callOver("the call ended before the other station confirmed it");
            break;
        case Kind::FileSent:
            itemSent();
            break;
        case Kind::TransferFailed:
            transferFailed(event);
            break;
        default:
            observe(event);
    }
}

// What is no turn of the call: the frames heard and sent, and this station's own limits. Content
// received comes whole (received), and the rest only studies read.
void CallTracker::observe(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    switch (event.kind) {
        case Kind::FrameHeard:
            heard(event);
            break;
        case Kind::FrameSent:
            if (event.data_rung != kNoRung) status_.rung = event.data_rung;
            if (event.data_frames != 0) batchTaken();
            break;
        case Kind::ControlSent:
            controlSent(event.control);
            break;
        case Kind::RenderLate:
            notice("this computer prepares its transmissions too slowly");
            break;
        case Kind::DutyExceeded:
        case Kind::DutyCleared:
            status_.duty_exceeded = event.kind == Kind::DutyExceeded;
            break;
        case Kind::KeyDownTooLong:
            notice("a transmission was longer than the rig's rating allows");
            break;
        default:
            break;
    }
}

void CallTracker::connected(const engine::StationEvent& event) {
    status_.phase = CallPhase::Connected;
    status_.peer = nameOf(event.peer);
    status_.rung = event.data_rung == kNoRung ? std::nullopt : std::optional(event.data_rung);
    notice("connected to " + shown(status_.peer));
    if (answering_)
        dial_.reset();
    else
        batchTaken();
}

bool CallTracker::carries(std::uint64_t id) const {
    return dial_ && std::ranges::find(dial_->batch, id) != dial_->batch.end();
}

// Only a caller sends data, and its sender takes the dial's batch as the call comes up, or with a
// first burst before that. A dial that ended by answering the other station leaves its batch
// queued.
void CallTracker::batchTaken() {
    if (!dial_ || dial_->taken) return;
    dial_->taken = true;
    for (const std::uint64_t id : dial_->batch)
        log_.progress(id, Progress::Sending);
}

// The engine's receipts come one an item, in the batch's order.
void CallTracker::itemSent() {
    if (!dial_ || dial_->delivered == dial_->batch.size()) return;
    log_.progress(dial_->batch[dial_->delivered++], Progress::Delivered);
}

// A caller's failure is its batch's, even with its first burst still on the air: the engine gives
// it up. An answerer's is what the other station was sending.
void CallTracker::transferFailed(const engine::StationEvent& event) {
    if (dial_ && !answering_ && dial_->to == event.peer) {
        batchLost(reasonOf(event.transfer_end));
        return;
    }
    notice("what " + shown(nameOf(event.peer)) +
           " was sending did not arrive whole: " + reasonOf(event.transfer_end));
}

void CallTracker::batchLost(const std::string& why) {
    if (!dial_) return;
    for (std::size_t k = dial_->delivered; k < dial_->batch.size(); ++k)
        log_.progress(dial_->batch[k], Progress::Failed, why);
    dial_.reset();
}

// A batch the sender never took is queued still, for that station's next call.
void CallTracker::callOver(const std::string& why) {
    if (dial_ && dial_->taken) batchLost(why);
    dial_.reset();
    answering_ = false;
    status_.phase = CallPhase::Idle;
    status_.peer.clear();
    status_.rung.reset();
}

void CallTracker::heard(const engine::StationEvent& event) {
    // A descriptor is a frame of its own, accepted by its own checks; it names its burst's rung.
    if (event.frame_kind != rx::RxEventKind::FrameDecoded &&
        event.frame_kind != rx::RxEventKind::DescriptorDecoded)
        return;
    if (std::isfinite(event.evidence.channel_snr_db))
        status_.snr_db = event.evidence.channel_snr_db;
    // A frame from before this station's request is no answer to it. From there on the receiver
    // accepts the called station's alone.
    if (std::isfinite(event.evidence.cfo_hz) && (!dial_ || dial_->begun))
        status_.cfo_hz = event.evidence.cfo_hz;
    if (event.data_rung != kNoRung && status_.phase == CallPhase::Connected)
        status_.rung = event.data_rung;
}

void CallTracker::controlSent(session::ControlJob job) {
    answering_ = answering_ || job == session::ControlJob::ConnectAck ||
                 job == session::ControlJob::AnswerSignature ||
                 job == session::ControlJob::ShortConnectAck;
}

void CallTracker::received(engine::ReceivedItem item) {
    LogEntry entry;
    entry.direction = Direction::Received;
    entry.peer = nameOf(item.peer);
    entry.content = std::move(item.content.metadata);
    entry.bytes = std::move(item.content.bytes);
    entry.progress = Progress::Delivered;
    log_.add(std::move(entry));
}

void CallTracker::stationGone() {
    callOver("the station stopped before the other one confirmed it");
    status_.duty_exceeded = false;
}

}  // namespace ultra::app
