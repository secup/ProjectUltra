#include "app/station_controller.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <system_error>
#include <utility>

#include "app/station_on_card.hpp"
#include "audio/playout.hpp"
#include "engine/data_geometry.hpp"
#include "link/item_metadata.hpp"

namespace ultra::app {

namespace {

// From the end of the station's own signal until it hears again.
SampleTime deafAfter(const StationPlan& plan) {
    return audio::deafAfterBound(plan.station.keying,
                                 static_cast<SampleTime>(plan.card.period_samples));
}

// Two seconds of the card's periods.
constexpr std::size_t kHeardBlocks = 200;

}  // namespace

StationController::StationController(OperatorSettings settings, Machine machine)
    : settings_(std::move(settings)), machine_(std::move(machine)), heard_(kHeardBlocks) {
    outbox_.setOwn(settings_.callsign);
}

// The card goes first and stops calling the station (the members' order).
StationController::~StationController() = default;

bool StationController::configure(const OperatorSettings& settings, std::string& error) {
    if (snapshot_.power == Power::Testing) {
        error = kBeingTested;
        return false;
    }
    const bool holds =
        station_ ? planStation(settings, error).has_value() : checkSettings(settings, error);
    if (!holds || (station_ && !isIdle("changing settings", error))) return false;
    const bool on = station_ != nullptr;
    // An operator who stopped the station stays unanswering, unless these settings say otherwise.
    session::Answering answers = aside_ ? aside_->answering : answering();
    if (settings.answering != settings_.answering) answers = settings.answering;
    if (aside_) aside_->answering = answers;
    RadioConnection kept;
    if (on) kept = turnOff();
    if (settings.radio != settings_.radio) snapshot_.radio.reset();
    settings_ = settings;
    outbox_.setOwn(settings_.callsign);
    worked_ = {};
    return !on || open(answers, std::move(kept), error);
}

// Whether a restart cuts nothing short.
bool StationController::isIdle(const char* before, std::string& error) {
    if (snapshot_.power == Power::Connecting)
        error = kConnecting;
    else if (snapshot_.power != Power::On || snapshot_.call.phase != CallPhase::Idle)
        error = std::string("disconnect before ") + before;
    else if (core()->status().ident_owed)
        error = std::string("station ID pending: send it or turn the station off before ") + before;
    else if (!core()->settled())
        error = kStationBusy;
    else
        return true;
    return false;
}

bool StationController::standAside(std::string& error) {
    if (aside_) return true;
    if (snapshot_.power == Power::Testing) {
        error = kBeingTested;
        return false;
    }
    if (station_ && !isIdle("starting the monitor", error)) return false;
    const Aside was{.on = station_ != nullptr, .answering = answering()};
    if (was.on) turnOff();
    if (snapshot_.may_transmit) {
        error = kUnkeyFirst;
        return false;
    }
    aside_ = was;
    return true;
}

bool StationController::comeBack(std::string& error) {
    const std::optional<Aside> was = std::exchange(aside_, std::nullopt);
    return !was || !was->on || open(was->answering, {}, error);
}

bool StationController::start(std::string& error) {
    if (aside_) {
        error = kOnlyListens;
        return false;
    }
    return open(settings_.answering, {}, error);
}

bool StationController::open(session::Answering answering, RadioConnection kept,
                             std::string& error) {
    if (station_) {
        error = "station is already on";
        return false;
    }
    if (snapshot_.power == Power::Testing) {
        error = kBeingTested;
        return false;
    }
    if (snapshot_.may_transmit) {
        error = kUnkeyFirst;
        return false;
    }
    std::optional<StationPlan> plan = planStation(settings_, error);
    if (!plan) return false;
    plan->station.threading = machine_.threading;
    plan->station.seed = machine_.seed();
    plan->station.answering = answering;
    deaf_after_ = deafAfter(*plan);
    station_ = std::make_unique<Station>(*plan, heard_);
    radio_ = Radio::open(machine_, plan->card, *station_, error);
    if (!radio_ || !reachRadio(*plan, std::move(kept), error)) {
        radio_.reset();
        station_.reset();
        return false;
    }
    snapshot_ = {};
    snapshot_.power = Power::Connecting;
    snapshot_.capture = radio_->captureName();
    snapshot_.playback = radio_->playbackName();
    answering_ = answering;
    return begin(error);
}

engine::StationCore* StationController::core() {
    return begun_ ? &station_->core : nullptr;
}

void StationController::stop() {
    if (test_) test_->cancel();
    if (snapshot_.power != Power::On && snapshot_.power != Power::Connecting) return;
    snapshot_.power = Power::Stopping;
    update();
}

void StationController::stopAtOnce() {
    if (begun_)
        turnOff();
    else
        stop();  // nothing is keyed yet, or for a moment only
}

bool StationController::sendText(const std::string& to, const std::string& text,
                                 std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (text.empty()) {
        error = "message is empty";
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
        error = "invalid file name \"" + name + "\"";
        return false;
    }
    return outbox_.queue(*peer, std::move(entry), error);
}

bool StationController::sendData(const std::string& to, std::vector<std::uint8_t> bytes,
                                 std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    LogEntry entry;
    entry.content.type = link::ContentType::Opaque;
    entry.bytes = std::move(bytes);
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
    const SampleTime deaf_after = deafAfter(*plan);
    worked_.forecast.time =
        engine::expectedSend(settings_.band, *snr_db, bytes,
                             {.my_deaf_after = deaf_after, .peer_deaf_after = deaf_after});
    return worked_.forecast;
}

void StationController::update() {
    if (test_) lookAtTest();
    if (!station_) return;
    if (!begun_) {
        std::string error;
        if (!begin(error)) refusal_ = error;
        return;
    }
    collect();
    if (!lookAtRadio()) return;
    (void)radio_->followDial(station_->core);  // not taken: at the next look
    // The receiver never hears again, but the card still runs: the other station gets its
    // Disconnect.
    if (station_->core.droppedSamples() != 0) {
        snapshot_.fault = "computer too slow to process the audio";
        snapshot_.power = Power::Stopping;
    }
    if (snapshot_.power == Power::Stopping) {
        hung_up_ = hung_up_ ||
                   (station_->core.takeCalls(session::Answering::Off) && station_->core.hangUp());
        if (hung_up_ && station_->core.settled() && !radio_->mayTransmit()) {
            turnOff();
            return;
        }
    }
    placeWaiting();
    callAnywayOnceReady();
    giveUpUnderAlarm();
    sendWaitingIdent();
    if (snapshot_.power == Power::On) outbox_.hand(station_->core);
    refresh();
}

// The keying's edges are read after the events they led to, so each has its place before them.
void StationController::collect() {
    engine::StationCore& core = station_->core;
    std::array<engine::StationEvent, 64> events{};
    std::size_t count = core.poll(events);
    for (; count != 0; count = core.poll(events))
        for (const engine::StationEvent& event : std::span(events).first(count)) {
            tellKeying(event.at);
            take(event);
        }
    tellKeying(core.now());
    tracker_.look(core.status());
    callers_.look(core.now());
    if (engine::MemberPoints points; core.takeConstellation(points))
        constellation_.add(points, core.now());
    constellation_.advance(core.now());
}

void StationController::take(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    if (event.kind == Kind::ItemsTaken)
        tracker_.taken(event, outbox_.taken(event));
    else if (event.kind == Kind::ItemsDropped)
        outbox_.dropped(event.items);
    else if (event.kind == Kind::FileReceived)
        takeItem();  // one for each such event, whose place it takes
    else
        tracker_.take(event);
    if (const std::string call = callers_.take(event); !call.empty()) tracker_.notice(call);
    constellation_.heard(event);
}

void StationController::takeItem() {
    engine::ReceivedItem item;
    if (station_->core.takeItem(item)) tracker_.received(std::move(item));
}

void StationController::tellKeying(SampleTime latest) {
    while (const std::optional<KeyEdge> edge = station_->keying.take(latest)) {
        keyed_ = edge->keyed;
        feed_.tell({.kind = keyed_ ? EventKind::Keyed : EventKind::Unkeyed});
    }
}

RadioConnection StationController::turnOff() {
    radio_->stop();
    readRadio();
    station_->core.stop();
    collect();
    if (std::exchange(keyed_, false)) feed_.tell({.kind = EventKind::Unkeyed});
    if (snapshot_.ident_owed)
        tracker_.notice("station ID not sent before turn-off: identify by voice");
    // A fault between the last look and the stop still counts.
    if (snapshot_.fault.empty()) snapshot_.fault = radio_->fault();
    snapshot_.power = Power::Off;
    refresh();
    snapshot_.transmitting = false;
    snapshot_.recording = false;
    snapshot_.ident_owed = false;
    if (snapshot_.radio) snapshot_.radio->connected = snapshot_.radio->live = false;
    RadioConnection connection = radio_->takeConnection();
    radio_.reset();
    station_.reset();
    begun_ = false;
    waiting_.reset();
    anyway_waits_ = false;
    ident_waits_ = false;
    outbox_.stationGone();
    callers_.clear();
    tracker_.stationGone();
    constellation_.clear();
    snapshot_.call = tracker_.status();
    snapshot_.speed = {};
    snapshot_.frequency.reset();
    snapshot_.call_waits.reset();
    snapshot_.waits_for_radio = false;
    return connection;
}

void StationController::measure(SampleTime now) {
    const CallStatus& call = snapshot_.call;
    transfer_speed_.look(call.number, call.transfer, now);
    snapshot_.speed.measured_bps = transfer_speed_.bitsPerSecond();
    snapshot_.speed.rung_bps.reset();
    if (call.rung)
        snapshot_.speed.rung_bps =
            8.0 * engine::fullRate(settings_.band, *call.rung, deaf_after_, deaf_after_);
}

void StationController::refresh() {
    const engine::StationCore& core = station_->core;
    const engine::StationStatus now = core.status();
    answering_ = now.answering;
    snapshot_.ident_owed = now.ident_owed;
    snapshot_.transmitting = core.transmitting();
    snapshot_.frequency.reset();
    if (now.frequency) {
        const std::optional<SampleTime> since = now.frequency->waiting_since;
        Frequency frequency{.reading = now.frequency->reading};
        // The card keys a step before control's word that the wait is over.
        if (since && !snapshot_.transmitting)
            frequency.waiting_s = secondsFromSamples(core.now() - *since);
        snapshot_.frequency = frequency;
    }
    snapshot_.call_waits.reset();
    if (now.call_waits) {
        ClosingWait& wait = snapshot_.call_waits.emplace();
        if (const std::optional<SampleTime>& until = now.call_waits->until)
            wait.left_s = std::max(secondsFromSamples(*until - core.now()), 0.0);
    }
    snapshot_.call = tracker_.status();
    snapshot_.waits_for_radio = waiting_.has_value();
    if (!now.ident_owed || core.now() > ident_until_) {
        ident_waits_ = false;
        station_->keysSoon(false);
    }
    measure(core.now());
    snapshot_.duty = core.duty();
    snapshot_.underruns = core.underruns();
    snapshot_.recording_failed = core.recordingFailed();
    snapshot_.recording = settings_.recording && !snapshot_.recording_failed;
    snapshot_.recording_lost_s = secondsFromSamples(static_cast<SampleTime>(core.recordingLost()));
}

}  // namespace ultra::app
