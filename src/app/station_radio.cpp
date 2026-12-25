// StationController's part on the radio: reaching it, what it says, setting and testing it
// (docs/design/app.md, Keying).

#include <chrono>
#include <future>
#include <system_error>

#include "app/station_controller.hpp"
#include "app/station_on_card.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

// The slowest command a radio may be busy with, and what is asked of it after that.
constexpr auto kLongestWait = std::chrono::seconds(3);

}  // namespace

bool StationController::reachRadio(const StationPlan& plan, std::function<rig::RadioUse()> use,
                                   std::string& error) {
    const auto reach = [radio = radio_.get(), machine = machine_, plan = plan,
                        use = std::move(use)] {
        std::string why;
        const bool reached = radio->connect(machine, plan, use, why);
        return reached ? std::string{} : why;
    };
    try {
        // Only CAT may take seconds. What takes none is done by the time that begin() asks.
        reaching_ = std::async(plan.radio ? std::launch::async : std::launch::deferred, reach);
    } catch (const std::system_error& refused) {
        error = std::string("the system refused the station a thread: ") + refused.what();
        return false;
    }
    return true;
}

std::optional<std::string> StationController::radioReached() {
    if (reaching_.wait_for(std::chrono::seconds(0)) == std::future_status::timeout)
        return std::nullopt;
    return reaching_.get();
}

// Runs the station once its radio is reached. False, and it is off again, when it cannot, or was
// stopped meanwhile: `error` is then empty.
bool StationController::begin(std::string& error) {
    const std::optional<std::string> unreached = radioReached();
    if (!unreached) return true;
    error = *unreached;
    bool runs = error.empty() && snapshot_.power == Power::Connecting;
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
        radio_->stop();
        snapshot_ = {};
        snapshot_.may_transmit = radio_->mayTransmit();
        radio_.reset();
        station_.reset();
        return false;
    }
    begun_ = true;
    hung_up_ = false;
    snapshot_.power = Power::On;
    // Chosen while the radio was being reached.
    if (station_->answering != settings_.answering && station_->core.takeCalls(settings_.answering))
        station_->answering = settings_.answering;
    readRadio();
    if (snapshot_.radio && !snapshot_.radio->warning.empty())
        tracker_.notice(snapshot_.radio->warning);
    outbox_.hand(station_->core);
    refresh();
    return true;
}

// False when its fault ended the station. A radio that does not answer its release keeps the
// station: its line goes on trying, which nothing else would.
bool StationController::lookAtRadio() {
    snapshot_.slowest_command_ms = radio_->slowestCommandMs();
    readRadio();
    if (radio_->mayTransmit()) {
        snapshot_.power = Power::Stopping;
        return true;
    }
    snapshot_.fault = radio_->fault();
    if (snapshot_.fault.empty()) return true;
    turnOff();
    return false;
}

void StationController::readRadio() {
    snapshot_.radio.reset();
    if (const rig::Radio* const cat = radio_->cat()) snapshot_.radio = cat->state();
    snapshot_.alarm = snapshot_.radio ? snapshot_.radio->alarm : std::string{};
    snapshot_.may_transmit = radio_->mayTransmit() || !snapshot_.alarm.empty();
}

void StationController::radioIsReleased() {
    if (station_) return;
    snapshot_.may_transmit = false;
    snapshot_.alarm.clear();
}

// Once its last command is done, which a call would wait for in the middle of its first answer.
bool StationController::callWhenReady(const wire::Callsign& peer, std::string& error) {
    rig::Radio* const cat = radio_->cat();
    if (cat == nullptr || cat->readyToCall()) return place(peer, error);
    waiting_ = {.peer = peer, .until = Clock::now() + kLongestWait};
    refresh();
    return true;
}

void StationController::placeWaiting() {
    if (!waiting_) return;
    if (snapshot_.power != Power::On) {
        waiting_.reset();
        return;
    }
    const wire::Callsign peer = waiting_->peer;
    if (tracker_.status().phase != CallPhase::Idle) {
        waiting_.reset();
        refusal_ = "another station's call came first";
    } else if (radio_->cat()->readyToCall()) {
        waiting_.reset();
        std::string error;
        if (!place(peer, error)) refusal_ = error;
    } else if (Clock::now() >= waiting_->until) {
        waiting_.reset();
        refusal_ = "the radio did not finish its last command, so the call was not placed";
    }
}

bool StationController::tuneRadio(std::optional<std::int64_t> frequency_hz, const std::string& mode,
                                  std::string& error) {
    rig::Radio* const cat = begun_ ? radio_->cat() : nullptr;
    if (snapshot_.power != Power::On)
        error = "the radio can be tuned once the station is on";
    else if (cat == nullptr)
        error = "no radio is on CAT";
    else if (snapshot_.may_transmit)
        error = "the radio may be transmitting: unkey it by hand first";
    else if (snapshot_.call.phase != CallPhase::Idle || !cat->tune(frequency_hz, mode))
        error = "the radio can be tuned only while no call is up or coming in";
    else {
        readRadio();
        return true;
    }
    return false;
}

bool StationController::testRadio(const OperatorSettings& settings, std::string& error) {
    if (snapshot_.power != Power::Off)
        error = "turn the station off before testing its radio";
    else if (snapshot_.may_transmit)
        error = kUnkeyFirst;
    else if (settings.ptt.kind == audio::PttKind::Vox)
        error = "only sound keys a radio on VOX: there is no command to test";
    else if (const std::optional<StationPlan> plan = planStation(settings, error)) {
        try {
            test_ = std::make_unique<RadioTest>(machine_, *plan);
        } catch (const std::system_error& refused) {
            error = std::string("the system refused the test a thread: ") + refused.what();
            return false;
        }
        snapshot_.power = Power::Testing;
        snapshot_.fault.clear();
        test_result_.reset();
        return true;
    }
    return false;
}

void StationController::lookAtTest() {
    std::optional<RadioTestResult> result = test_->result();
    if (!result) return;
    test_.reset();
    snapshot_.power = Power::Off;
    snapshot_.may_transmit = result->may_transmit;
    snapshot_.alarm = result->alarm;
    test_result_ = std::move(result);
}

}  // namespace ultra::app
