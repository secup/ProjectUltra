#include "app/station_controller.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <span>
#include <system_error>
#include <utility>

#include "audio/playout.hpp"
#include "link/item_metadata.hpp"
#include "rig/radio_use.hpp"

namespace ultra::app {

namespace {

constexpr const char* kBusy = "the station is busy: try again";

// Two seconds of the card's periods.
constexpr std::size_t kHeardBlocks = 200;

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
        : core(plan.station),
          answering(plan.station.answering),
          tap_(heard, plan.card.period_samples) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const SampleTime first = core.now();
        tap_.listen(heard.size(), [this, first](std::size_t i) {
            return core.hears(first + static_cast<SampleTime>(i));
        });
        const bool keyed = core.period(heard, played);
        tap_.period(heard, played);
        return keyed;
    }
    // What its radio may be asked now, from any thread.
    rig::RadioUse use() const { return rig::radioUse(core, answering); }
    engine::StationCore core;
    std::atomic<session::Answering> answering;  // what `core` was last given

   private:
    HeardTap tap_;
};

StationController::StationController(OperatorSettings settings, Machine machine)
    : settings_(std::move(settings)), machine_(std::move(machine)), heard_(kHeardBlocks) {
    outbox_.setOwn(settings_.callsign);
}

// The card goes first and stops calling the station (the members' order).
StationController::~StationController() = default;

bool StationController::configure(const OperatorSettings& settings, std::string& error) {
    if (station_) {
        error = "stop the station before changing its settings";
        return false;
    }
    if (!planStation(settings, error)) return false;
    settings_ = settings;
    outbox_.setOwn(settings_.callsign);
    worked_ = {};
    return true;
}

bool StationController::start(std::string& error) {
    if (station_) {
        error = "the station is already on";
        return false;
    }
    if (snapshot_.may_transmit) {
        error = "the radio may still be transmitting: unkey it by hand, then confirm it";
        return false;
    }
    std::optional<StationPlan> plan = planStation(settings_, error);
    if (!plan) return false;
    plan->station.threading = machine_.threading;
    plan->station.seed = machine_.seed();
    station_ = std::make_unique<Station>(*plan, heard_);
    radio_ = Radio::open(machine_, *plan, *station_, error);
    bool runs =
        radio_ != nullptr &&
        radio_->connect(machine_, *plan, [&station = *station_] { return station.use(); }, error);
    if (runs) {
        try {
            station_->core.start();
            runs = radio_->start(error);
        } catch (const std::system_error& refused) {
            error = std::string("the system refused the station its threads: ") + refused.what();
            runs = false;
        }
    }
    if (!runs) {
        // Its switch was told to release the radio, whatever that was left at.
        if (radio_) {
            radio_->stop();
            snapshot_.may_transmit = radio_->mayTransmit();
        }
        radio_.reset();
        station_.reset();
        return false;
    }
    snapshot_ = {};
    snapshot_.power = Power::On;
    snapshot_.capture = radio_->captureName();
    snapshot_.playback = radio_->playbackName();
    hung_up_ = false;
    outbox_.hand(station_->core);
    refresh();
    return true;
}

engine::StationCore* StationController::core() {
    return station_ ? &station_->core : nullptr;
}

void StationController::stop() {
    if (snapshot_.power != Power::On) return;
    snapshot_.power = Power::Stopping;
    update();
}

void StationController::stopAtOnce() {
    if (station_) turnOff();
}

bool StationController::sendText(const std::string& to, const std::string& text,
                                 std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (text.empty()) {
        error = "the message is empty";
        return false;
    }
    LogEntry entry;
    entry.bytes.assign(text.begin(), text.end());
    return outbox_.queue(*peer, std::move(entry), error);
}

bool StationController::sendFile(const std::string& to, const std::string& name,
                                 std::vector<std::uint8_t> bytes, std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    LogEntry entry;
    entry.content = {.type = link::ContentType::File, .name = name};
    entry.bytes = std::move(bytes);
    if (!link::encodeMetadata(entry.content)) {
        error = "\"" + name + "\" cannot be a file's name at the other station";
        return false;
    }
    return outbox_.queue(*peer, std::move(entry), error);
}

bool StationController::remove(std::span<const std::uint64_t> ids, std::string& error) {
    return outbox_.remove(ids, core(), error);
}

bool StationController::removeQueued(const std::string& to, std::string& error) {
    if (to.empty()) return outbox_.removeQueued({}, core(), error);
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    return peer && outbox_.removeQueued(callsignText(*peer), core(), error);
}

Forecast StationController::forecast(const std::string& to) {
    const std::size_t bytes = outbox_.batchBytes(to);
    const std::optional<double> snr_db = tracker_.heardSnrDb(to);
    if (bytes == worked_.bytes && snr_db == worked_.forecast.snr_db) return worked_.forecast;
    worked_ = {.forecast = {.snr_db = snr_db}, .bytes = bytes};
    std::string ignored;
    const std::optional<StationPlan> plan = planStation(settings_, ignored);
    if (!snr_db || !plan) return worked_.forecast;
    const SampleTime deaf_after = audio::deafAfterBound(
        plan->station.keying, static_cast<SampleTime>(plan->card.period_samples));
    worked_.forecast.time =
        engine::expectedSend(settings_.band, *snr_db, bytes,
                             {.my_deaf_after = deaf_after, .peer_deaf_after = deaf_after});
    return worked_.forecast;
}

bool StationController::call(const std::string& to, std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (snapshot_.power != Power::On)
        error = "the station is off";
    else if (snapshot_.call.phase != CallPhase::Idle)
        error = "a call is already up";
    else if (const std::string refused = outbox_.refusalOf(callsignText(*peer)); !refused.empty())
        error = refused;
    else {
        const std::string name = callsignText(*peer);
        std::vector<std::uint64_t> batch = outbox_.nextBatch(name);
        outbox_.hand(station_->core);
        if (outbox_.handed(name) && station_->core.call(*peer, next_dial_, settings_.keep_open)) {
            tracker_.dialled(next_dial_++, *peer, std::move(batch));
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
        callers_.hungUp();
        refresh();
        return true;
    }
    error = kBusy;
    return false;
}

bool StationController::setAnswering(session::Answering answering, std::string& error) {
    if (snapshot_.power == Power::Stopping) {
        error = "the station is stopping";
        return false;
    }
    if (station_ && !station_->core.takeCalls(answering)) {
        error = kBusy;
        return false;
    }
    settings_.answering = answering;
    if (station_) station_->answering = answering;
    return true;
}

bool StationController::acceptCall(const std::string& caller, std::string& error) {
    const Caller* const waiting = callers_.find(caller);
    if (waiting == nullptr)
        error = caller + " is not calling any more";
    else if (!station_->core.acceptCall(waiting->callsign, waiting->seq, waiting->band))
        error = kBusy;
    else {
        callers_.accept(caller);
        return true;
    }
    return false;
}

bool StationController::refuseCall(const std::string& caller, std::string& error) {
    const Caller* const waiting = callers_.find(caller);
    if (waiting == nullptr)
        error = caller + " is not calling any more";
    else if (!station_->core.refuseCall(waiting->callsign, waiting->seq, waiting->band))
        error = kBusy;
    else {
        callers_.forget(caller);
        return true;
    }
    return false;
}

void StationController::update() {
    if (!station_) return;
    collect();
    if (!lookAtRadio()) return;
    // The receiver never hears again, but the card still runs: the other station gets its
    // Disconnect.
    if (station_->core.droppedSamples() != 0) {
        snapshot_.fault = "this computer fell behind the sound card and can hear no more";
        snapshot_.power = Power::Stopping;
    }
    if (snapshot_.power == Power::Stopping) {
        hung_up_ = hung_up_ ||
                   (station_->core.takeCalls(session::Answering::Off) && station_->core.hangUp());
        if (hung_up_ && station_->core.settled() && !snapshot_.may_transmit) {
            turnOff();
            return;
        }
    }
    if (snapshot_.power == Power::On) outbox_.hand(station_->core);
    refresh();
}

// False when its fault ended the station. A radio that does not answer its release keeps the
// station: its line goes on trying, which nothing else would.
bool StationController::lookAtRadio() {
    snapshot_.slowest_command_ms = radio_->slowestCommandMs();
    snapshot_.may_transmit = radio_->mayTransmit();
    if (snapshot_.may_transmit) {
        snapshot_.power = Power::Stopping;
        return true;
    }
    snapshot_.fault = radio_->fault();
    if (snapshot_.fault.empty()) return true;
    turnOff();
    return false;
}

void StationController::radioIsReleased() {
    if (!station_) snapshot_.may_transmit = false;
}

void StationController::collect() {
    std::array<engine::StationEvent, 64> events{};
    while (const std::size_t n = station_->core.poll(events))
        for (const engine::StationEvent& event : std::span(events).first(n)) {
            if (event.kind == engine::StationEventKind::ItemsTaken)
                tracker_.taken(event, outbox_.taken(event));
            else if (event.kind == engine::StationEventKind::ItemsDropped)
                outbox_.dropped(event.items);
            else
                tracker_.take(event);
            if (const std::string call = callers_.take(event); !call.empty()) tracker_.notice(call);
            constellation_.heard(event);
        }
    tracker_.look(station_->core.status());
    callers_.look(station_->core.now());
    engine::ReceivedItem item;
    while (station_->core.takeItem(item))
        tracker_.received(std::move(item));
    if (engine::MemberPoints points; station_->core.takeConstellation(points))
        constellation_.add(points, station_->core.now());
    constellation_.advance(station_->core.now());
}

void StationController::turnOff() {
    radio_->stop();
    snapshot_.may_transmit = radio_->mayTransmit();
    station_->core.stop();
    collect();
    // A fault between the last look and the stop still counts.
    if (snapshot_.fault.empty()) snapshot_.fault = radio_->fault();
    snapshot_.power = Power::Off;
    refresh();
    snapshot_.transmitting = false;
    snapshot_.recording = false;
    radio_.reset();
    station_.reset();
    outbox_.stationGone();
    callers_.clear();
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
    snapshot_.recording_failed = core.recordingFailed();
    snapshot_.recording = settings_.recording && !snapshot_.recording_failed;
    snapshot_.recording_lost_s = secondsFromSamples(static_cast<SampleTime>(core.recordingLost()));
}

}  // namespace ultra::app
