// The controller's commands on calls: placing and ending them, and who is answered.

#include <utility>

#include "app/station_controller.hpp"

namespace ultra::app {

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
        outbox_.hand(*core());
        const std::uint32_t number = tracker_.newNumber();
        if (outbox_.handed(name) && core()->call(*peer, number, settings_.keep_open)) {
            tracker_.dialled(number, *peer, std::move(batch));
            refresh();
            return true;
        }
        error = kStationBusy;
    }
    return false;
}

bool StationController::hangUp(std::string& error) {
    if (snapshot_.power != Power::On) {
        error = "the station is off";
        return false;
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
    // Nothing is left to wait for, or the station no longer takes a word: the card itself stops.
    if (snapshot_.power == Power::Stopping || !core()->abort()) {
        turnOff();
        return true;
    }
    tracker_.hungUp(CallEnd::Aborted);
    callers_.clear();
    refresh();
    answering_ = session::Answering::Off;
    return true;
}

bool StationController::sendOwedIdent(std::string& error) {
    if (snapshot_.power != Power::On)
        error = "the station is off";
    else if (!core()->sendOwedIdent())
        error = kStationBusy;
    else {
        tracker_.notice("the station ID goes out, if it is owed, once nobody is heard");
        return true;
    }
    return false;
}

bool StationController::callAnyway(std::string& error) {
    if (snapshot_.call.phase != CallPhase::Calling)
        error = "no call is being placed";
    else if (!core()->callAnyway())
        error = kStationBusy;
    else {
        tracker_.notice("calling whatever is heard on the frequency");
        return true;
    }
    return false;
}

bool StationController::setAnswering(session::Answering answering, std::string& error) {
    if (snapshot_.power == Power::Stopping) {
        error = "the station is stopping";
        return false;
    }
    if (station_ && !core()->takeCalls(answering)) {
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
