// The radio's transmit switch under a station: a switch of the test's own, never a real port.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/station_controller.hpp"
#include "app/words.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

// What the test sees of its radio, from another thread than the line's.
struct Rig {
    std::atomic<bool> keyed{false};
    std::atomic<int> key_ups{0};
    std::atomic<bool> answers{true};
};

class RigSwitch final : public audio::PttSwitch {
   public:
    explicit RigSwitch(std::shared_ptr<Rig> rig) : rig_(std::move(rig)) {}
    bool set(bool keyed) override {
        if (!rig_->answers) return false;
        if (keyed && !rig_->keyed) ++rig_->key_ups;
        rig_->keyed = keyed;
        return true;
    }

   private:
    std::shared_ptr<Rig> rig_;
};

// The keying line keeps real time, whatever the simulated card does.
template <typename Done>
bool within(double seconds, Done done) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done()) {
        if (std::chrono::steady_clock::now() > until) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return true;
}

struct KeyedStation {
    std::shared_ptr<Rig> rig = std::make_shared<Rig>();
    SimulatedComputer computer{1};
    StationController station{settingsOf(), machine()};
    std::string error;

    static OperatorSettings settingsOf() {
        OperatorSettings settings = operatorOf("VE2ABC");
        settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "the radio"};
        return settings;
    }
    Machine machine() {
        Machine machine = computer.machine();
        machine.open_ptt = [this](const audio::PttConfig& config,
                                  std::string& why) -> std::unique_ptr<audio::PttSwitch> {
            CHECK(config.kind != audio::PttKind::Vox);
            if (config.port != "the radio") {
                why = "no serial port is named " + config.port;
                return nullptr;
            }
            return std::make_unique<RigSwitch>(rig);
        };
        return machine;
    }
    // Off, and its radio still keyed: it answered no release.
    void leaveKeyed() {
        CHECK(station.start(error) && station.call("W1AW", error));
        CHECK(runUntilKeyed(true));
        rig->answers = false;
        station.stopAtOnce();
        CHECK(station.snapshot().power == Power::Off && station.snapshot().may_transmit);
    }
    // The card's periods until the station asks for `keyed`, and the radio has followed.
    bool runUntilKeyed(bool keyed) {
        const std::vector<float> quiet(480, 0.0F);
        std::vector<float> played(480);
        for (int k = 0; k < 3000; ++k) {
            const bool asked = computer.period(quiet, played);
            station.update();
            if (asked == keyed) return within(5.0, [&] { return rig->keyed == keyed; });
        }
        return false;
    }
};

}  // namespace

ULTRA_TEST(theRadioIsKeyedForATransmissionAndReleasedAfterIt) {
    KeyedStation on;
    const EventFeed::Reader events = on.station.events();
    CHECK(on.station.start(on.error) && on.station.call("W1AW", on.error));
    CHECK(on.runUntilKeyed(true) && on.runUntilKeyed(false));
    const auto told = [&events](EventKind kind) {
        return std::ranges::count(*events, kind, &Event::kind);
    };
    CHECK(told(EventKind::Keyed) == 1 && told(EventKind::Unkeyed) == 1);
    CHECK(on.rig->key_ups == 1 && on.station.snapshot().fault.empty());
    CHECK(on.station.snapshot().slowest_command_ms.has_value());
    CHECK(on.runUntilKeyed(true));
    on.station.stopAtOnce();
    CHECK(!on.rig->keyed && !on.station.snapshot().may_transmit);
    CHECK(told(EventKind::Keyed) == 2 && told(EventKind::Unkeyed) == 2);
}

ULTRA_TEST(aStopReleasesTheRadioAndTheStationStaysOn) {
    KeyedStation on;
    CHECK(on.station.start(on.error) && on.station.call("W1AW", on.error));
    CHECK(on.runUntilKeyed(true) && on.station.abort(on.error));
    CHECK(on.runUntilKeyed(false) && on.station.snapshot().power == Power::On);
}

// The radio hangs: nothing more is played into it, the operator is told, and a second stop turns
// the station off.
ULTRA_TEST(aStopThatTheRadioDoesNotFollowIsSaid) {
    KeyedStation on;
    CHECK(on.station.start(on.error) && on.station.call("W1AW", on.error));
    CHECK(on.runUntilKeyed(true));
    on.rig->answers = false;
    CHECK(on.station.abort(on.error));
    const std::vector<float> quiet(480, 0.0F);
    std::vector<float> played(480, 1.0F);
    const auto told = [&] {
        on.computer.period(quiet, played);
        CHECK(std::ranges::all_of(played, [](float sample) { return sample == 0.0F; }));
        on.station.update();
        return on.station.snapshot().may_transmit;
    };
    CHECK(within(5.0, told));
    CHECK(on.station.snapshot().power == Power::Stopping && on.rig->keyed);
    CHECK(on.station.abort(on.error));
    CHECK(on.station.snapshot().power == Power::Off && on.station.snapshot().may_transmit);
}

ULTRA_TEST(aSwitchThatCannotBeOpenedKeepsTheStationOff) {
    KeyedStation on;
    OperatorSettings settings = on.station.settings();
    settings.ptt.port = "gone";
    CHECK(on.station.configure(settings, on.error));
    CHECK(!on.station.start(on.error) && on.error == "no serial port is named gone");
    CHECK(on.station.snapshot().power == Power::Off);
}

// The radio stays keyed: the operator is told until it is released, by the station's own retries or
// by hand, and a station that is off cannot forget it.
ULTRA_TEST(aRadioThatIsNotReleasedIsSaidAboveAll) {
    KeyedStation on;
    CHECK(on.station.start(on.error) && on.station.call("W1AW", on.error));
    CHECK(on.runUntilKeyed(true));
    on.rig->answers = false;
    const std::vector<float> quiet(480, 0.0F);
    std::vector<float> played(480);
    while (on.computer.period(quiet, played))
        on.station.update();
    const auto told = [&on] {
        on.station.update();
        return on.station.snapshot().may_transmit;
    };
    CHECK(within(5.0, told));
    CHECK(on.station.snapshot().power == Power::Stopping && on.rig->keyed);
    CHECK(headlineOf(on.station.snapshot(), session::Answering::Off).state ==
          StationState::Stopping);
    // It answers again: released, and the station goes off with the reason.
    on.rig->answers = true;
    CHECK(within(5.0, [&] { return !told(); }));
    CHECK(!on.rig->keyed && on.station.snapshot().power == Power::Off);
    CHECK(on.station.snapshot().fault.starts_with("a keying command failed"));
}

ULTRA_TEST(aStationCutWhileItsRadioHangsStillSaysSo) {
    KeyedStation on;
    on.leaveKeyed();
    on.station.update();
    CHECK(on.station.snapshot().may_transmit);
    on.station.radioIsReleased();
    CHECK(!on.station.snapshot().may_transmit);
}

// Another station would key a second radio, or this one again. Only the operator knows of this one.
ULTRA_TEST(noStationStartsWhileARadioMayTransmit) {
    KeyedStation on;
    on.leaveKeyed();
    on.rig->answers = true;
    const OperatorSettings same = on.station.settings();
    OperatorSettings vox = same;
    vox.ptt = {};
    for (const OperatorSettings& settings : {vox, same}) {
        CHECK(on.station.configure(settings, on.error));
        CHECK(on.station.snapshot().may_transmit);
        CHECK(!on.station.start(on.error));
        CHECK(on.error == "the radio may still be transmitting: unkey it by hand, then confirm it");
        CHECK(on.station.snapshot().power == Power::Off && on.station.snapshot().may_transmit);
    }
    on.station.radioIsReleased();
    CHECK(on.station.start(on.error) && !on.station.snapshot().may_transmit);
}

// The switch was told to release the radio as it opened, whatever the radio was left at.
ULTRA_TEST(aStartThatFailsStillSaysThatItsRadioDoesNotAnswer) {
    KeyedStation on;
    on.computer.refusal = "the sound card does not start";
    CHECK(!on.station.start(on.error) && !on.station.snapshot().may_transmit);
    on.rig->answers = false;
    CHECK(!on.station.start(on.error) && on.error == on.computer.refusal);
    CHECK(on.station.snapshot().power == Power::Off && on.station.snapshot().may_transmit);
}

// However often it is closed: what the operator has not confirmed keeps the window open.
ULTRA_TEST(closingTheWindowConfirmsNothingAboutTheRadio) {
    KeyedStation on;
    gui::Desk desk(on.station, {});
    on.leaveKeyed();
    for (int k = 0; k < 4; ++k) {
        desk.close();
        desk.update();
        CHECK(!desk.closed() && on.station.snapshot().may_transmit);
    }
    desk.radioIsReleased();
    CHECK(desk.closed());
}

ULTRA_TEST(keyingSettingsThatCannotWorkAreRefused) {
    const auto refusal = [](const audio::PttConfig& ptt) {
        OperatorSettings settings = operatorOf("VE2ABC");
        settings.ptt = ptt;
        std::string error;
        CHECK(!planStation(settings, error));
        return error;
    };
    CHECK(refusal({.kind = audio::PttKind::SerialDtr}) == "no serial port is chosen for keying");
    CHECK(refusal({.kind = audio::PttKind::Rigctld, .host = ""}) ==
          "rigctld's computer and port are not set");
    CHECK(refusal({.kind = audio::PttKind::Rigctld, .tcp_port = 0}) ==
          "rigctld's computer and port are not set");
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt.kind = audio::PttKind::Rigctld;
    std::string error;
    const auto plan = planStation(settings, error);
    CHECK(plan && plan->station.keying.method == audio::KeyingMethod::Ptt);
    CHECK(plan && plan->station.keying.command_latency == samplesFromMs(200));
    settings.command_latency_ms = 80.0;
    const auto measured = planStation(settings, error);
    CHECK(measured && measured->station.keying.command_latency == samplesFromMs(80));
}

}  // namespace ultra::app
