#include "app/station_controller.hpp"

#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <system_error>
#include <utility>

#include "audio/playout.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "wire/data_frame.hpp"

namespace ultra::app {

namespace {

constexpr const char* kBusy = "the station is busy: try again";

// What an entry takes of its call's stream at most: its bytes, sent raw when compression saves
// none, and a header each for them and for its type and name (link::encodeItem). Batches within
// the stream's reach on this count always go whole, so the log knows what each call carries.
std::size_t mostStreamBytes(const LogEntry& entry) {
    constexpr std::size_t kTypeAndNameLength = 2;
    return entry.bytes.size() + 2 * link::kFileHeaderBytes + kTypeAndNameLength +
           std::numeric_limits<std::uint8_t>::max();
}

// Two seconds of the card's periods.
constexpr std::size_t kHeardBlocks = 200;

// From the last sample of its own signal the station gives the card to the first its radio hears.
SampleTime deafAfter(const StationPlan& plan) {
    const audio::KeyingTiming& keying = plan.station.keying;
    return keying.output_latency +
           audio::deafAfterBound(keying, static_cast<SampleTime>(plan.card.period_samples)) +
           keying.input_latency;
}

std::optional<wire::Callsign> stationNamed(const std::string& text, std::string& error) {
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(text);
    if (!callsign) error = "\"" + text + "\" is not a valid callsign";
    return callsign;
}

}  // namespace

// The card's callback is the station's.
class StationController::Station final : public audio::CardCallback {
   public:
    Station(const StationPlan& plan, HeardQueue& heard)
        : core(plan.station), tap_(heard, deafAfter(plan)) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool keyed = core.period(heard, played);
        tap_.period(heard, core.transmitting());
        return keyed;
    }
    engine::StationCore core;

   private:
    HeardTap tap_;
};

StationController::StationController(OperatorSettings settings, Machine machine)
    : settings_(std::move(settings)), machine_(std::move(machine)), heard_(kHeardBlocks) {}

// The card goes first and stops calling the station (the members' order).
StationController::~StationController() = default;

bool StationController::configure(const OperatorSettings& settings, std::string& error) {
    if (station_) {
        error = "stop the station before changing its settings";
        return false;
    }
    if (!planStation(settings, error)) return false;
    settings_ = settings;
    return true;
}

bool StationController::start(std::string& error) {
    if (station_) {
        error = "the station is already on";
        return false;
    }
    std::optional<StationPlan> plan = planStation(settings_, error);
    if (!plan) return false;
    plan->station.threading = machine_.threading;
    plan->station.seed = machine_.seed();
    station_ = std::make_unique<Station>(*plan, heard_);
    card_ = machine_.open(plan->card, *station_, error);
    bool runs = card_ != nullptr;
    if (runs) {
        try {
            station_->core.start();
            runs = card_->start(error);
        } catch (const std::system_error& refused) {
            error = std::string("the system refused the station its threads: ") + refused.what();
            runs = false;
        }
    }
    if (!runs) {
        card_.reset();
        station_.reset();
        return false;
    }
    snapshot_ = {};
    snapshot_.power = Power::On;
    snapshot_.capture = card_->captureName();
    snapshot_.playback = card_->playbackName();
    hung_up_ = false;
    refresh();
    return true;
}

void StationController::stop() {
    if (snapshot_.power != Power::On) return;
    snapshot_.power = Power::Stopping;
    update();
}

void StationController::stopAtOnce() {
    if (station_) turnOff();
}

bool StationController::queue(const std::string& to, LogEntry entry, std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (mostStreamBytes(entry) > wire::kStreamLimit) {
        error = "it is too large to send";
        return false;
    }
    entry.peer = callsignText(*peer);
    log_.add(std::move(entry));
    return true;
}

bool StationController::sendText(const std::string& to, const std::string& text,
                                 std::string& error) {
    if (text.empty()) {
        error = "the message is empty";
        return false;
    }
    LogEntry entry;
    entry.bytes.assign(text.begin(), text.end());
    return queue(to, std::move(entry), error);
}

bool StationController::sendFile(const std::string& to, const std::string& name,
                                 std::vector<std::uint8_t> bytes, std::string& error) {
    LogEntry entry;
    entry.content = {.type = link::ContentType::File, .name = name};
    entry.bytes = std::move(bytes);
    if (!link::encodeMetadata(entry.content)) {
        error = "\"" + name + "\" cannot be a file's name at the other station";
        return false;
    }
    return queue(to, std::move(entry), error);
}

bool StationController::underWay(const LogEntry& entry) const {
    return entry.progress == Progress::Sending ||
           (entry.progress == Progress::Queued && tracker_.carries(entry.id));
}

bool StationController::remove(std::span<const std::uint64_t> ids, std::string& error) {
    std::vector<std::uint64_t> queued;
    for (const std::uint64_t id : ids) {
        const LogEntry* const entry = log_.find(id);
        if (entry == nullptr || isFinished(*entry)) continue;
        if (underWay(*entry)) {
            error = ids.size() == 1 ? "the call under way carries it: hang up first"
                                    : "the call under way carries some of these: hang up first";
            return false;
        }
        queued.push_back(id);
    }
    if (!takeBack(queued)) {
        error = kBusy;
        return false;
    }
    for (const std::uint64_t id : ids)
        log_.remove(id);
    return true;
}

bool StationController::removeQueued(const std::string& to, std::string& error) {
    std::string peer;
    if (!to.empty()) {
        const std::optional<wire::Callsign> callsign = stationNamed(to, error);
        if (!callsign) return false;
        peer = callsignText(*callsign);
    }
    std::vector<std::uint64_t> ids;
    std::size_t stay = 0;
    for (const LogEntry& entry : log_.entries()) {
        if (isFinished(entry) || (!peer.empty() && entry.peer != peer)) continue;
        if (underWay(entry))
            ++stay;
        else
            ids.push_back(entry.id);
    }
    if (ids.empty()) {
        error =
            stay == 0 ? "nothing is queued" : "the call under way carries it all: hang up first";
        return false;
    }
    if (!remove(ids, error)) return false;
    std::string done = std::to_string(ids.size()) + " queued deleted";
    if (stay != 0)
        done += ", " + std::to_string(stay) + " kept for the call under way: hang up first";
    tracker_.notice(done);
    return true;
}

bool StationController::sendAgain(std::uint64_t id, std::string& error) {
    const LogEntry* const sent = log_.find(id);
    if (sent == nullptr || sent->direction != Direction::Sent || !isFinished(*sent)) {
        error = "only what was sent, or failed to be, can be sent again";
        return false;
    }
    LogEntry again;
    again.content = sent->content;
    again.bytes = sent->bytes;
    return queue(sent->peer, std::move(again), error);
}

// Entries of theirs that stay are handed anew at the next call, in the log's order.
bool StationController::takeBack(std::span<const std::uint64_t> ids) {
    std::set<std::string> peers;
    for (const std::uint64_t id : ids)
        if (handed_.contains(id)) peers.insert(log_.entry(id).peer);
    for (const std::string& peer : peers) {
        const std::optional<wire::Callsign> to = wire::makeCallsign(peer);
        if (!to || !station_->core.dropItems(*to)) return false;
        for (const std::uint64_t id : log_.queued(peer))
            handed_.erase(id);
    }
    return true;
}

// Those the core still holds from a call that never took them come first: they are the oldest.
std::vector<std::uint64_t> StationController::nextBatch(const wire::Callsign& to) const {
    std::vector<std::uint64_t> batch;
    std::size_t total = 0;
    for (const std::uint64_t id : log_.queued(callsignText(to))) {
        const LogEntry& entry = log_.entry(id);
        if (underWay(entry)) continue;
        total += mostStreamBytes(entry);
        if (total > wire::kStreamLimit) break;
        batch.push_back(id);
    }
    return batch;
}

// Gives the core what it does not hold yet of `to`'s batch, and returns what the call will carry.
// An entry the core has no room for now waits for the next call, and so does everything after it.
std::vector<std::uint64_t> StationController::handBatch(const wire::Callsign& to) {
    std::vector<std::uint64_t> batch = nextBatch(to);
    for (std::size_t k = 0; k < batch.size(); ++k) {
        if (handed_.contains(batch[k])) continue;
        const LogEntry& entry = log_.entry(batch[k]);
        if (!station_->core.queueItem(to, entry.content, entry.bytes)) {
            batch.resize(k);
            break;
        }
        handed_.insert(batch[k]);
    }
    return batch;
}

bool StationController::call(const std::string& to, std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (snapshot_.power != Power::On)
        error = "the station is off";
    else if (snapshot_.call.phase != CallPhase::Idle)
        error = "a call is already up";
    else if (*peer == wire::makeCallsign(settings_.callsign))
        error = "that is this station's own callsign";
    else {
        std::vector<std::uint64_t> batch = handBatch(*peer);
        if (station_->core.call(*peer)) {
            tracker_.dialled(*peer, std::move(batch));
            refresh();
            return true;
        }
        error = kBusy;
    }
    return false;
}

bool StationController::hangUp(std::string& error) {
    if (snapshot_.power != Power::On) {
        error = "the station is off";
        return false;
    }
    if (station_->core.hangUp()) {
        tracker_.hungUp();
        refresh();
        return true;
    }
    error = kBusy;
    return false;
}

bool StationController::takeCalls(bool on, std::string& error) {
    if (snapshot_.power == Power::Stopping) {
        error = "the station is stopping";
        return false;
    }
    if (station_ &&
        !station_->core.takeCalls(on ? session::Answering::Automatic : session::Answering::Off)) {
        error = kBusy;
        return false;
    }
    settings_.take_calls = on;
    return true;
}

void StationController::update() {
    if (!station_) return;
    collect();
    snapshot_.fault = card_->fault();
    if (!snapshot_.fault.empty()) {
        turnOff();
        return;
    }
    // The receiver never hears again, but the card still runs: the other station gets its
    // Disconnect.
    if (station_->core.droppedSamples() != 0) {
        snapshot_.fault = "this computer fell behind the sound card and can hear no more";
        snapshot_.power = Power::Stopping;
    }
    if (snapshot_.power == Power::Stopping) {
        hung_up_ = hung_up_ ||
                   (station_->core.takeCalls(session::Answering::Off) && station_->core.hangUp());
        if (hung_up_ && station_->core.settled()) {
            turnOff();
            return;
        }
    }
    refresh();
}

void StationController::collect() {
    std::array<engine::StationEvent, 64> events{};
    while (const std::size_t n = station_->core.poll(events))
        for (const engine::StationEvent& event : std::span(events).first(n)) {
            tracker_.take(event);
            constellation_.heard(event);
        }
    engine::ReceivedItem item;
    while (station_->core.takeItem(item))
        tracker_.received(std::move(item));
    if (engine::MemberPoints points; station_->core.takeConstellation(points))
        constellation_.add(points, station_->core.now());
    constellation_.advance(station_->core.now());
}

void StationController::turnOff() {
    card_->stop();
    station_->core.stop();
    collect();
    // A fault between the last look and the stop still counts.
    if (snapshot_.fault.empty()) snapshot_.fault = card_->fault();
    snapshot_.power = Power::Off;
    refresh();
    snapshot_.transmitting = false;
    card_.reset();
    station_.reset();
    handed_.clear();  // what the core held is queued still: the next station is handed it anew
    tracker_.stationGone();
    constellation_.clear();
    snapshot_.call = tracker_.status();
}

void StationController::refresh() {
    const engine::StationCore& core = station_->core;
    snapshot_.call = tracker_.status();
    snapshot_.transmitting = core.transmitting();
    snapshot_.duty = core.duty();
    snapshot_.underruns = core.underruns();
}

}  // namespace ultra::app
