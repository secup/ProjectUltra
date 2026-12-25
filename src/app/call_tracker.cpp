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
        case engine::TransferEnd::HungUp:
            return "you hung up before the other station confirmed it";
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

void CallTracker::dialled(std::uint32_t number, const wire::Callsign& to,
                          std::vector<std::uint64_t> batch) {
    const wire::StationHash hash = wire::hashCallsign(to);
    const std::string name = callsignText(to);
    names_[hash.value] = name;
    dials_.push_back({.number = number, .to = hash, .name = name, .announced = std::move(batch)});
    if (!up_) status_.cfo_hz.reset();
    notice("calling " + name);
    showCall();
}

void CallTracker::hungUp() {
    for (Dial& dial : dials_)
        dial.hung_up = true;
    showCall();
}

const CallTracker::Dial* CallTracker::dial(std::uint32_t number) const {
    const auto found = std::ranges::find(dials_, number, &Dial::number);
    return found == dials_.end() ? nullptr : &*found;
}

// The dial to show: the operator's last, unless they gave it up before it began.
const CallTracker::Dial* CallTracker::calling() const {
    const auto last = std::ranges::find_if(dials_.rbegin(), dials_.rend(), [](const Dial& dial) {
        return dial.begun || !dial.hung_up;
    });
    return last == dials_.rend() ? nullptr : &*last;
}

std::string CallTracker::stationOf(const engine::StationEvent& event) const {
    if (const Dial* const placed = dial(event.dial)) return placed->name;
    const auto name = names_.find(event.peer.value);
    return name == names_.end() ? std::string{} : name->second;
}

bool CallTracker::carries(std::uint64_t id) const {
    return std::ranges::any_of(dials_, [id](const Dial& dial) {
        return !dial.hung_up && std::ranges::find(dial.announced, id) != dial.announced.end();
    });
}

void CallTracker::showCall() {
    const Dial* const placed = calling();
    status_.phase = CallPhase::Idle;
    status_.peer.clear();
    if (up_) {
        status_.phase = CallPhase::Connected;
        status_.peer = up_->name;
    } else if (placed != nullptr) {
        status_.phase = CallPhase::Calling;
        status_.peer = placed->name;
    } else {
        status_.rung.reset();
        status_.transfer.reset();
    }
}

void CallTracker::take(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    switch (event.kind) {
        case Kind::Calling:  // once an attempt
            for (Dial& dial : dials_)
                dial.begun = dial.begun || dial.number == event.dial;
            showCall();
            break;
        case Kind::Connected:
            connected(event);
            break;
        case Kind::CallFailed:
        case Kind::Disconnected:
        case Kind::Yielded:
            ended(event);
            break;
        case Kind::FileSent:
            itemSent(event);
            break;
        case Kind::TransferFailed:
            transferFailed(event);
            break;
        default:
            observe(event);
    }
}

// What is no turn of the call: the frames heard, and this station's own limits. Content received
// comes whole (received), and the rest only studies read.
void CallTracker::observe(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    switch (event.kind) {
        case Kind::FrameHeard:
            heard(event);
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
        case Kind::IncomingCall:
            if (event.incoming && std::isfinite(event.incoming->channel_snr_db))
                snr_db_[event.peer.value] = event.incoming->channel_snr_db;
            break;
        default:
            break;
    }
}

// A caller may prove its callsign only with its first data: look() tells of the call then.
void CallTracker::connected(const engine::StationEvent& event) {
    up_ = Up{.dial = event.dial, .peer = event.peer, .name = stationOf(event)};
    if (!up_->name.empty()) notice("connected to " + up_->name);
    showCall();
}

// A dial's one end, or that of the call that came in. What its sender never took is queued still;
// what it took has an outcome of its own, before or after this.
void CallTracker::ended(const engine::StationEvent& event) {
    const std::string name = shown(stationOf(event));
    const Dial* const placed = dial(event.dial);
    if (event.kind == engine::StationEventKind::Yielded)
        notice(name + " called at the same time: its call is answered first");
    else if (event.kind == engine::StationEventKind::Disconnected)
        notice("the call with " + name + " ended");
    else if (placed != nullptr && !placed->begun)
        notice(name + " was not called: another call was under way");
    else
        notice(name + " did not take the call");
    if (up_ && up_->dial == event.dial && event.kind == engine::StationEventKind::Disconnected)
        up_.reset();
    std::erase_if(dials_, [&event](const Dial& dial) { return dial.number == event.dial; });
    // The next call's station is another; the one that called first was heard already.
    if (!up_ && event.kind != engine::StationEventKind::Yielded) status_.cfo_hz.reset();
    showCall();
}

void CallTracker::taken(const engine::StationEvent& event, std::vector<std::uint64_t> entries) {
    for (Dial& dial : dials_)
        if (dial.number == event.dial) dial.announced.clear();
    for (const std::uint64_t id : entries)
        log_.progress(id, Progress::Sending);
    batches_.push_back(
        {.dial = event.dial, .seq = event.seq, .turn = event.turn, .entries = std::move(entries)});
}

// The dial's number and the turn name a batch, whose first burst and full call differ in seq; a
// call that came in has its seq alone.
std::vector<CallTracker::Batch>::iterator CallTracker::batchOf(const engine::StationEvent& event) {
    return std::ranges::find_if(batches_, [&event](const Batch& batch) {
        return batch.dial == event.dial && batch.turn == event.turn &&
               (event.dial != 0 || batch.seq == event.seq);
    });
}

// The engine's receipts come one an item, in the batch's order.
void CallTracker::itemSent(const engine::StationEvent& event) {
    const auto batch = batchOf(event);
    if (batch == batches_.end()) return;
    log_.progress(batch->entries[batch->delivered++], Progress::Delivered);
    if (batch->delivered == batch->entries.size()) batches_.erase(batch);
}

// One of no batch of this station's is of what the other was sending.
void CallTracker::transferFailed(const engine::StationEvent& event) {
    const auto batch = batchOf(event);
    if (batch == batches_.end()) {
        notice("what " + shown(stationOf(event)) +
               " was sending did not arrive whole: " + reasonOf(event.transfer_end));
        return;
    }
    fail(*batch, reasonOf(event.transfer_end));
    batches_.erase(batch);
}

void CallTracker::fail(const Batch& batch, const std::string& why) {
    for (std::size_t k = batch.delivered; k < batch.entries.size(); ++k)
        log_.progress(batch.entries[k], Progress::Failed, why);
}

void CallTracker::heard(const engine::StationEvent& event) {
    // A descriptor is a frame of its own, accepted by its own checks.
    if (event.frame_kind != rx::RxEventKind::FrameDecoded &&
        event.frame_kind != rx::RxEventKind::DescriptorDecoded)
        return;
    if (std::isfinite(event.evidence.channel_snr_db))
        status_.snr_db = event.evidence.channel_snr_db;
    // A frame from before this station's request is no answer to it. From there on the receiver
    // accepts the called station's alone.
    const Dial* const placed = calling();
    if (std::isfinite(event.evidence.cfo_hz) && (up_ || placed == nullptr || placed->begun))
        status_.cfo_hz = event.evidence.cfo_hz;
}

// A sender's bytes are counted from its call's coming up; the burst that opens it is on its way
// before that.
void CallTracker::showTransfer(const engine::StationStatus& now) {
    status_.transfer = now.transfer;
    if (!status_.transfer && !batches_.empty())
        status_.transfer = engine::TransferProgress{.sending = true};
}

std::optional<double> CallTracker::heardSnrDb(const std::string& peer) const {
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(peer);
    if (!callsign) return std::nullopt;
    const auto heard = snr_db_.find(wire::hashCallsign(*callsign).value);
    return heard == snr_db_.end() ? std::nullopt : std::optional(heard->second);
}

void CallTracker::look(const engine::StationStatus& now) {
    if (now.call == session::CallState::Idle) return;
    if (now.heard_snr_db) snr_db_[now.peer.value] = *now.heard_snr_db;
    if (now.callsign) {
        const std::string name = callsignText(*now.callsign);
        names_[now.peer.value] = name;
        if (up_ && up_->peer == now.peer && up_->name.empty()) {
            up_->name = name;
            notice("connected to " + name);
            showCall();
        }
    }
    const Dial* const placed = calling();
    const bool ours = up_ ? up_->peer == now.peer : placed != nullptr && placed->to == now.peer;
    if (!ours) return;
    if (now.rung != kNoRung) status_.rung = now.rung;
    showTransfer(now);
}

void CallTracker::received(engine::ReceivedItem item) {
    LogEntry entry;
    entry.direction = Direction::Received;
    entry.peer = callsignText(item.from);
    entry.content = std::move(item.content.metadata);
    entry.bytes = std::move(item.content.bytes);
    entry.progress = Progress::Delivered;
    log_.add(std::move(entry));
}

void CallTracker::stationGone() {
    for (const Batch& batch : batches_)
        fail(batch, "the station stopped before the other one confirmed it");
    batches_.clear();
    dials_.clear();
    up_.reset();
    status_.duty_exceeded = false;
    showCall();
}

}  // namespace ultra::app
