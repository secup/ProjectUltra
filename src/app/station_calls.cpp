// The controller's commands on calls: placing and ending them, and who is answered.

#include <chrono>
#include <utility>

#include "app/station_on_card.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

// The slowest command a radio may be busy with, and what is asked of it after that.
constexpr auto kLongestWait = std::chrono::seconds(3);
// A wish to send the owed ident is spent by then, in the engine too.
constexpr SampleTime kIdentWish = samplesFromMs(60'000);

}  // namespace

bool StationController::call(const std::string& to, std::string& error) {
    const std::optional<wire::Callsign> peer = stationNamed(to, error);
    if (!peer) return false;
    if (snapshot_.power == Power::Connecting)
        error = kConnecting;
    else if (snapshot_.power != Power::On)
        error = "the station is off";
    else if (snapshot_.call.phase != CallPhase::Idle)
        error = "a call is already up";
    else if (snapshot_.may_transmit)
        error = kUnkeyFirst;
    else if (const std::string refused = outbox_.refusalOf(callsignText(*peer)); !refused.empty())
        error = refused;
    else {
        std::vector<std::uint64_t> batch = outbox_.nextBatch(callsignText(*peer));
        const std::uint32_t number = tracker_.newNumber();
        // The knob may have been turned since the last look, and the station judges what it hears
        // by where the radio is.
        if (rig::Radio* const cat = radio_->cat(); cat != nullptr && settings_.listen_first)
            (void)cat->refresh();
        const Placing placing = place(*peer, number, error);
        if (placing == Placing::Refused) return false;
        error.clear();
        if (placing == Placing::Waits)
            waiting_ = {.peer = *peer, .number = number, .until = Clock::now() + kLongestWait};
        tracker_.dialled(number, *peer, std::move(batch));
        refresh();
        return true;
    }
    return false;
}

StationController::Placing StationController::place(const wire::Callsign& peer,
                                                    std::uint32_t number, std::string& why) {
    const bool may_key = radioMayKey();
    if (snapshot_.may_transmit) {
        why = kUnkeyFirst;
        return Placing::Refused;
    }
    if (!may_key) {
        why = "the radio did not finish its last command";
        return Placing::Waits;
    }
    if (!radio_->followDial(*core())) {
        why = kStationBusy;
        return Placing::Waits;
    }
    outbox_.hand(*core());
    anyway_waits_ = false;
    station_->opens(true);
    if (outbox_.handed(callsignText(peer)) && core()->call(peer, number, settings_.keep_open))
        return Placing::Placed;
    why = kStationBusy;
    return Placing::Waits;
}

// Once the radio's last command is done, which the call would wait for as it keys.
void StationController::placeWaiting() {
    if (!waiting_ || snapshot_.power != Power::On) return;
    const Waiting call = *waiting_;
    std::string why;
    if (core()->status().call != session::CallState::Idle) {
        why = "another station's call came first";
    } else if (Clock::now() >= call.until) {
        why = "the radio did not finish its last command in time";
    } else {
        const Placing placing = place(call.peer, call.number, why);
        if (placing == Placing::Placed) waiting_.reset();
        if (placing != Placing::Refused) return;
    }
    refusal_ = callsignText(call.peer) + " was not called: " + why;
    dropWaiting(CallEnd::NotPlaced, why);
}

void StationController::dropWaiting(CallEnd end, const std::string& why) {
    if (!waiting_) return;
    tracker_.neverPlaced(waiting_->number, end, why);
    waiting_.reset();
}

bool StationController::hangUp(std::string& error) {
    if (snapshot_.power != Power::On) {
        error = "the station is off";
        return false;
    }
    if (waiting_) {
        dropWaiting(CallEnd::HungUp);
        refresh();
        return true;
    }
    if (core()->hangUp()) {
        tracker_.hungUp(CallEnd::HungUp);
        callers_.hungUp();
        refresh();
        return true;
    }
    error = kStationBusy;
    return false;
}

bool StationController::abort(std::string& error) {
    if (snapshot_.power == Power::Off) {
        error = "the station is off";
        return false;
    }
    // Its radio is being reached or tested: nothing goes out, or for a moment only.
    if (!begun_) {
        stop();
        return true;
    }
    // Nothing is left to wait for, or the station no longer takes a word: the card itself stops.
    if (snapshot_.power == Power::Stopping || !core()->abort()) {
        turnOff();
        return true;
    }
    dropWaiting(CallEnd::Aborted);
    ident_waits_ = false;
    tracker_.hungUp(CallEnd::Aborted);
    callers_.clear();
    refresh();
    answering_ = session::Answering::Off;
    return true;
}

bool StationController::sendOwedIdent(std::string& error) {
    if (snapshot_.power != Power::On) {
        error = "the station is off";
        return false;
    }
    ident_waits_ = true;
    ident_until_ = core()->now() + kIdentWish;
    sendWaitingIdent();
    tracker_.notice("the station ID goes out, if it is owed, once nobody is heard");
    return true;
}

void StationController::sendWaitingIdent() {
    if (!ident_waits_ || !radioMayKey()) return;
    station_->keysSoon(true);  // no command of the radio's may hold its key-up
    ident_waits_ = !core()->sendOwedIdent();
}

bool StationController::callAnyway(std::string& error) {
    if (snapshot_.call.phase != CallPhase::Calling)
        error = "no call is being placed";
    else if (waiting_)
        error = "the call waits for the radio, and not for the frequency";
    else {
        // The radio may be read while the call waits: that ends first, or the call loses its start.
        station_->opens(false);
        anyway_waits_ = true;
        callAnywayOnceReady();
        tracker_.notice("calling whatever is heard on the frequency");
        return true;
    }
    return false;
}

void StationController::callAnywayOnceReady() {
    if (snapshot_.call.phase != CallPhase::Calling) anyway_waits_ = false;
    if (anyway_waits_ && radioMayKey()) anyway_waits_ = !core()->callAnyway();
}

// A radio that turns out to transmit while a call waits for the frequency: it does not go out.
void StationController::giveUpUnderAlarm() {
    if (!snapshot_.may_transmit || (!anyway_waits_ && !station_->waitsToOpen())) return;
    if (snapshot_.call.phase != CallPhase::Calling || !core()->hangUp()) return;
    station_->opens(false);
    anyway_waits_ = false;
    refusal_ = snapshot_.call.peer + " was not called: " + kUnkeyFirst;
    tracker_.hungUp(CallEnd::NotPlaced, kUnkeyFirst);
}

bool StationController::setAnswering(session::Answering answering, std::string& error) {
    if (snapshot_.power == Power::Stopping) {
        error = "the station is stopping";
        return false;
    }
    if (begun_ && !core()->takeCalls(answering)) {
        error = kStationBusy;
        return false;
    }
    settings_.answering = answering;
    answering_ = answering;
    return true;
}

bool StationController::acceptCall(const Offer& offer, std::string& error) {
    const Caller* const waiting = callers_.find(offer);
    if (waiting == nullptr)
        error = offer.caller + " is not calling any more";
    else if (!core()->acceptCall(waiting->callsign, offer.seq, offer.band))
        error = kStationBusy;
    else {
        callers_.accept(offer.caller);
        return true;
    }
    return false;
}

bool StationController::refuseCall(const Offer& offer, std::string& error) {
    const Caller* const waiting = callers_.find(offer);
    if (waiting == nullptr)
        error = offer.caller + " is not calling any more";
    else if (!core()->refuseCall(waiting->callsign, offer.seq, offer.band))
        error = kStationBusy;
    else {
        callers_.forget(offer.caller);
        return true;
    }
    return false;
}

bool StationController::acceptCall(const std::string& caller, std::string& error) {
    return acceptCall(callers_.offerOf(caller), error);
}

bool StationController::refuseCall(const std::string& caller, std::string& error) {
    return refuseCall(callers_.offerOf(caller), error);
}

}  // namespace ultra::app
