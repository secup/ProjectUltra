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

}  // namespace

bool StationController::reachRadio(const StationPlan& plan, RadioConnection kept,
                                   std::string& error) {
    // Only CAT may take seconds to open. What takes none is done by the time that begin() asks.
    const bool slow = plan.radio && !kept.serves(plan);
    // One that is kept goes on asking whichever station runs: none changes while a line does.
    const auto use = [this] { return station_->use(); };
    const auto reach = [radio = radio_.get(), machine = machine_, plan = plan, use,
                        kept = std::move(kept)]() mutable {
        std::string why;
        const bool reached = radio->connect(machine, plan, use, std::move(kept), why);
        return reached ? std::string{} : why;
    };
    try {
        reaching_ = std::async(slow ? std::launch::async : std::launch::deferred, reach);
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
    const session::Answering chosen = answering_;
    if (chosen != station_->core.status().answering) (void)station_->core.takeCalls(chosen);
    readRadio();
    if (snapshot_.radio && !snapshot_.radio->warning.empty())
        tracker_.notice(snapshot_.radio->warning);
    outbox_.hand(station_->core);
    refresh();
    answering_ = chosen;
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

// Whether the station may key now: no command of the radio's is under way, none starts for a
// second, and what the last one told raises no alarm.
bool StationController::radioMayKey() {
    rig::Radio* const cat = radio_->cat();
    const bool ready = cat == nullptr || cat->readyToCall();
    readRadio();
    return ready && !snapshot_.may_transmit;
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
    else if (aside_)
        error = kOnlyListens;
    else if (snapshot_.may_transmit)
        error = kUnkeyFirst;
    else if (settings.ptt.kind == audio::PttKind::Vox)
        error = "only sound keys a radio on VOX: there is no command to test";
    else if (const std::optional<RadioPlan> plan = planRadio(settings, error)) {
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
