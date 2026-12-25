#include "app/tnc/session.hpp"

#include <array>
#include <utility>

#include "app/files.hpp"
#include "app/received_files.hpp"
#include "app/words.hpp"

namespace ultra::app::tnc {

namespace {

// After DISCONNECT: bytes written just before it may come by the other connection a moment later.
constexpr double kLastBytes = 0.5;
// The station gives an ID it cannot send up within a minute, and says so.
constexpr double kIdentWait = 90.0;

}  // namespace

OperatorSettings hostSettings(OperatorSettings settings) {
    settings.keep_open = true;
    settings.answering = session::Answering::Off;
    return settings;
}

Session::Session(StationController& station, Monitoring& monitoring,
                 std::filesystem::path received_to, Note note)
    : station_(station),
      monitoring_(monitoring),
      received_to_(std::move(received_to)),
      note_(std::move(note)),
      events_(station.events()),
      bandwidth_(station.settings().band == Band::Narrow ? "500" : "2300") {}

void Session::hostCame(double now) {
    now_ = now;
    hosted_ = true;
    telemetry_.begin(now);
}

void Session::hostLeft() {
    if (!hosted_) return;
    hosted_ = false;
    if (inCall()) {
        note_("the host left its call: hanging up");
        hang_up_due_ = true;
    }
    const std::size_t lost = outgoing_.end();
    if (lost != 0) note_(std::to_string(lost) + " bytes of the host's were not confirmed");
    call_ = {};
    last_call_ = 0;
    offers_.clear();
    held_ = {};
    lines_ = {};
    received_.clear();
    static_cast<void>(replies_.take());
    standing_ = session::Answering::Off;
    listen_due_ = true;
    std::string error;
    if (monitoring_.on() && !monitoring_.stop(error)) note_(error);
}

bool Session::idle() const {
    return !inCall() && !aborted_ && !ident_until_ &&
           station_.snapshot().call.phase == CallPhase::Idle && outgoing_.clear();
}

void Session::data(std::span<const std::uint8_t> bytes, double now) {
    now_ = now;
    if (!call_.told) {
        note_(std::to_string(bytes.size()) + " bytes from the host outside a call: not sent");
        return;
    }
    outgoing_.write(bytes, now);
    call_.done_since.reset();
    telemetry_.backlog(outgoing_.backlog(), now);
}

void Session::update(double now) {
    now_ = now;
    while (!events_->empty()) {
        const Event event = std::move(events_->front());
        events_->pop_front();
        take(event);
    }
    if (const std::string why = station_.takeRefusal(); !why.empty()) note_(why);
    lookAtAnswer();
    lookAtAbort();
    if (hosted_) carryOut();
    if (const std::optional<Offer> offer = inCall() ? std::nullopt : offers_.next())
        replies_.say("INCOMING " + offer->caller);
    if (!outgoing_.update(now) && call_.number != 0) hang_up_due_ = true;
    telemetry_.backlog(outgoing_.backlog(), now);
    endWhatIsDone();
    hangUp();
    if (ident_until_ && now >= *ident_until_) {
        ident_until_.reset();
        listen_due_ = true;
    }
    applyListening();
    if (hosted_) {
        telemetry_.look(station_.snapshot(), now);
        monitor_lines_.look(monitoring_, replies_);
    } else {
        static_cast<void>(replies_.take());
    }
}

void Session::take(const Event& event) {
    switch (event.kind) {
        case EventKind::Offered:
            if (event.offer && hosted_) offers_.add(*event.offer);
            break;
        case EventKind::OfferGone:
            if (event.offer) offerGone(*event.offer);
            break;
        case EventKind::Connected:
            connected(event);
            break;
        case EventKind::Named:
            if (event.call != call_.number || call_.told) break;
            call_.peer = event.peer;
            tellConnected();
            break;
        case EventKind::Item:
            outgoing_.told(event);
            break;
        case EventKind::Received:
            if (event.call == call_.number && inCall() && !call_.told)
                call_.early.push_back(event.entry);
            else
                received(event.entry, event.call == call_.number || event.call == last_call_);
            break;
        case EventKind::Ended:
            ended(event);
            break;
        case EventKind::IdentSettled:
            if (!ident_until_) break;
            ident_until_.reset();
            listen_due_ = true;
            break;
        case EventKind::Keyed:
        case EventKind::Unkeyed:
            telemetry_.keyed(event.kind == EventKind::Keyed);
            break;
        case EventKind::Calling:
        case EventKind::Turn:
            break;
    }
}

void Session::connected(const Event& event) {
    if (!event.placed) {
        // Answered before the last word was not to.
        if (!hosted_ || (standing_ == session::Answering::Off && !call_.pending)) {
            hang_up_due_ = true;
            return;
        }
        if (call_.placed) finish();  // the other station called at the same moment: that call goes
        offers_.connected(event.peer);
        if (!call_.pending) replies_.say("PENDING");
        call_.pending = true;
        call_.number = event.call;
        call_.peer = event.peer;
    }
    if (event.call != call_.number) return;
    if (call_.leaves) hang_up_due_ = true;
    if (!call_.peer.empty()) tellConnected();
}

// The caller first, whoever tells it.
void Session::tellConnected() {
    call_.told = true;
    const std::optional<wire::Callsign> own = wire::makeCallsign(station_.settings().callsign);
    const std::string mine = own ? callsignText(*own) : station_.settings().callsign;
    replies_.say("CONNECTED " + (call_.placed ? mine : call_.peer) + " " +
                 (call_.placed ? call_.peer : mine) + " " + bandwidth_);
    outgoing_.begin(call_.peer);
    for (const std::uint64_t entry : std::exchange(call_.early, {}))
        received(entry, true);
}

void Session::offerGone(const Offer& offer) {
    const Offers::Was was = offers_.gone(offer);
    if (was == Offers::Was::Shown) replies_.say("CANCELINCOMING " + offer.caller);
}

// An answer under way, before there is a call: PENDING, and what becomes of it.
void Session::lookAtAnswer() {
    if (!hosted_ || call_.number != 0) return;
    const bool answers = station_.snapshot().call.answers;
    if (answers && !call_.pending && standing_ != session::Answering::Off) {
        replies_.say("PENDING");
        call_.pending = true;
    }
    if (call_.pending && !answers && !offers_.accepted()) finish();
}

void Session::ended(const Event& event) {
    if (event.call != call_.number || call_.number == 0) return;
    call_.aborted = call_.aborted || event.end == CallEnd::Aborted;
    finish();
}

// One last word on each call. An aborted one's bytes are off the queue before it, as the host
// asked; any other's stand until the call is said to be over, for a count of 0 in a call means that
// all has arrived.
void Session::finish() {
    const Call was = std::exchange(call_, {});
    last_call_ = was.number;
    std::string error;
    if (!was.early.empty() && station_.remove(was.early, error))
        note_("what a station sent that never gave its callsign was dropped");
    const std::size_t lost = outgoing_.end();
    if (was.aborted) telemetry_.backlog(0, now_);
    replies_.say(was.told || was.placed || was.leaves ? "DISCONNECTED" : "CANCELPENDING");
    telemetry_.backlog(0, now_);
    if (lost != 0)
        note_(std::to_string(lost) +
              " bytes of the host's were not confirmed: they may have arrived or not");
}

// Whoever aborted a call, the station still owes its callsign when they are gone.
void Session::lookAtAbort() {
    if (!aborted_ || inCall() || station_.snapshot().call.phase != CallPhase::Idle) return;
    aborted_ = false;
    std::string error;
    if (station_.settings().ident_after_abort && station_.sendOwedIdent(error))
        ident_until_ = now_ + kIdentWait;
    else
        listen_due_ = true;
}

void Session::endWhatIsDone() {
    if (!call_.told || !call_.leaves || call_.aborted || call_.hung_up) return;
    if (!outgoing_.empty()) {
        call_.done_since.reset();
        return;
    }
    if (!call_.done_since) call_.done_since = now_;
    if (now_ - *call_.done_since < kLastBytes) return;
    hang_up_due_ = call_.hung_up = true;
}

void Session::hangUp() {
    std::string error;
    if (!hang_up_due_) return;
    const StationSnapshot& now = station_.snapshot();
    if (now.power != Power::On || station_.hangUp(error)) hang_up_due_ = false;
}

void Session::applyListening() {
    std::string error;
    if (listen_due_ && !aborted_ && !ident_until_ && station_.setAnswering(standing_, error))
        listen_due_ = false;
}

void Session::received(std::uint64_t id, bool ours) {
    const LogEntry* const entry = station_.log().find(id);
    if (entry == nullptr) return;
    if (!hosted_ || !ours)
        note_("something received in a call of no host's was dropped");
    else if (entry->content.type == link::ContentType::Opaque)
        received_.insert(received_.end(), entry->bytes.begin(), entry->bytes.end());
    else if (entry->content.type == link::ContentType::Message)
        replies_.say("MSG RECEIVED " + entry->peer + " " +
                     summaryText(*entry, entry->bytes.size()));
    else if (entry->content.type == link::ContentType::File)
        saveFile(*entry);
    std::string error;
    static_cast<void>(station_.remove(std::array{id}, error));
}

void Session::saveFile(const LogEntry& entry) {
    const std::string size = std::to_string(entry.bytes.size());
    if (received_to_.empty()) {
        note_("a file of " + size + " bytes from " + entry.peer +
              " was not kept: received_folder is not set");
        return;
    }
    std::string error;
    const auto file = saveReceived(
        received_to_, {.metadata = entry.content, .bytes = entry.bytes, .end = 0}, error);
    if (file)
        replies_.say("FILE RECEIVED " + size + " " + pathText(*file));
    else
        note_("a file from " + entry.peer + " was not saved: " + error);
}

}  // namespace ultra::app::tnc
