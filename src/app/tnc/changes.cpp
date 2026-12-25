#include "app/tnc/changes.hpp"

#include <utility>

namespace ultra::app::tnc {

namespace {

constexpr double kTryEvery = 5.0;

}  // namespace

bool Changes::take(const OperatorSettings& wanted, std::string& error) {
    const bool holds = wanted.callsign.empty() ? checkSettings(wanted, error)
                                               : planStation(wanted, error).has_value();
    if (holds) taken_ = wanted;
    return holds;
}

bool Changes::waits() const {
    return taken_ || step_ != Step::None || power() == Power::Connecting;
}

bool Changes::up() {
    if (power() == Power::Off && step_ == Step::None && !ended_ &&
        !station_.settings().callsign.empty()) {
        start(Step::Returning);
        look();
    }
    return power() != Power::Off;
}

void Changes::update(bool idle, bool asleep, double now) {
    if (ended_) return;
    look();
    if (taken_ && idle && !asleep && step_ == Step::None && power() != Power::Connecting)
        make(OperatorSettings(*taken_));
    if (power() != Power::Off || asleep || taken_) {
        next_try_.reset();
        return;
    }
    if (next_try_ && now < *next_try_) return;
    if (next_try_) static_cast<void>(up());
    next_try_ = now + kTryEvery;
}

void Changes::make(const OperatorSettings& wanted) {
    std::string error;
    former_ = station_.settings();
    if (station_.configure(wanted, error)) {
        taken_.reset();
        refused_ = false;
        if (!station_.settings().callsign.empty()) start(Step::Changing);
    } else if (power() == Power::Off) {
        taken_.reset();
        step_ = Step::Changing;
        error_ = error;
    } else if (error != kStationBusy) {
        taken_.reset();
        refused_ = true;
        tell("settings refused: " + error);
    }
    look();
}

// On already when a change restarted it.
void Changes::start(Step step) {
    step_ = step;
    error_.clear();
    if (power() == Power::Off) static_cast<void>(station_.start(error_));
}

// Where the step has got to.
void Changes::look() {
    while (step_ != Step::None && power() != Power::Connecting) {
        if (power() == Power::Off) {
            std::string why = std::exchange(error_, {});
            if (why.empty()) why = station_.takeRefusal();
            failed(why);
            continue;
        }
        if (step_ == Step::Restoring) note_("former settings restored");
        if (step_ == Step::Returning) note_("station on");
        step_ = Step::None;
        told_.clear();
    }
}

void Changes::failed(const std::string& why) {
    if (step_ != Step::Changing) {
        step_ = Step::None;
        tell("station off: " + why);
        return;
    }
    tell("settings refused: " + why);
    refused_ = true;
    step_ = Step::None;
    std::string error;
    if (!station_.configure(former_, error))
        tell("former settings refused: " + error);
    else if (!former_.callsign.empty())
        start(Step::Restoring);
}

void Changes::tell(const std::string& what) {
    if (told_ != what) note_(what);
    told_ = what;
}

}  // namespace ultra::app::tnc
