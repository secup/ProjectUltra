// The Test button's key-up: short, without sound, always released, and what it tells.

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "cat_station.hpp"
#include "check.hpp"
#include "rig/dummy_radio.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

const RadioTestResult& finished(StationController& station) {
    CHECK(within(20.0, [&station] {
        station.update();
        return station.snapshot().power == Power::Off;
    }));
    static const RadioTestResult none;
    CHECK(station.testResult().has_value());
    return station.testResult() ? *station.testResult() : none;
}

bool says(const std::string& text, const char* what) {
    return text.find(what) != std::string::npos;
}

// A line of a serial port, in the test's hands.
class Line final : public audio::PttSwitch {
   public:
    explicit Line(std::function<void(bool)> moved) : moved_(std::move(moved)) {}
    bool set(bool keyed) override {
        moved_(keyed);
        return true;
    }

   private:
    std::function<void(bool)> moved_;
};

}  // namespace

ULTRA_TEST(theTestKeysTheRadioForAMomentAndTellsWhatItSays) {
    CatStation on;
    const OperatorSettings settings = on.station.settings();
    CHECK(on.station.testRadio(settings, on.error));
    CHECK(on.station.snapshot().power == Power::Testing);
    CHECK(!on.station.start(on.error) && !on.station.testRadio(settings, on.error));
    CHECK(!on.station.configure(settings, on.error));
    CHECK(within(10.0, [&on] { return on.rigctld.keyed.load(); }));
    const auto keyed = Clock::now();
    CHECK(within(10.0, [&on] { return !on.rigctld.keyed; }));
    CHECK(Clock::now() - keyed < std::chrono::seconds(1));
    const RadioTestResult& result = finished(on.station);
    CHECK(result.verdict == RadioTestVerdict::Passed && !result.may_transmit);
    CHECK(says(result.text, "The radio says it transmitted") && says(result.text, "7.074.000 MHz"));
    CHECK(!on.rigctld.keyed && on.station.snapshot().power == Power::Off);
    CHECK(on.turnOn());
}

ULTRA_TEST(aRadioThatStaysOnTheAirAfterItsTestIsSaid) {
    CatStation on;
    on.rigctld.stuck = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    const RadioTestResult& result = finished(on.station);
    CHECK(result.verdict == RadioTestVerdict::Failed && result.alarm == rig::kStuckOnAir);
    CHECK(on.station.snapshot().may_transmit && !on.station.snapshot().alarm.empty());
    CHECK(!on.station.testRadio(on.station.settings(), on.error));
    on.station.radioIsReleased();
    CHECK(!on.station.snapshot().may_transmit);
}

// It received before, and one answer after the test is no alarm yet.
ULTRA_TEST(aRadioThatSticksInItsTestIsNotSaidToReceive) {
    CatStation on;
    on.rigctld.sticks_at_key = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    const RadioTestResult& result = finished(on.station);
    CHECK(result.verdict == RadioTestVerdict::Failed && result.alarm == rig::kStuckOnAir);
    CHECK(result.may_transmit && !says(result.text, "receives"));
}

// Its USB SEND menu, its mode, an inhibit: the command is taken, and nothing goes out.
ULTRA_TEST(aRadioThatTakesTheCommandAndDoesNotTransmitIsSaid) {
    CatStation on;
    on.rigctld.muted = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    const RadioTestResult& result = finished(on.station);
    CHECK(result.verdict == RadioTestVerdict::Unsure && !result.may_transmit);
    CHECK(says(result.text, "says it did not transmit") && says(result.text, "USB SEND"));
    CHECK(!on.rigctld.keyed);
}

// Its relays may follow the command late.
ULTRA_TEST(aRadioThatTransmitsALittleLaterPasses) {
    CatStation on;
    on.rigctld.muted = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    CHECK(within(10.0, [&on] { return on.rigctld.keyed.load(); }));
    on.rigctld.muted = false;
    CHECK(finished(on.station).verdict == RadioTestVerdict::Passed);
}

// The release comes in its time all the same.
ULTRA_TEST(aRadioThatDoesNotAnswerWhileKeyedIsReleasedInTime) {
    CatStation on;
    on.rigctld.hangs_keyed = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    CHECK(within(10.0, [&on] { return on.rigctld.keyed.load(); }));
    const auto keyed = Clock::now();
    CHECK(within(10.0, [&on] { return !on.rigctld.keyed; }));
    CHECK(Clock::now() - keyed < std::chrono::seconds(1));
    const RadioTestResult& result = finished(on.station);
    CHECK(result.verdict == RadioTestVerdict::Unsure && !result.may_transmit);
    CHECK(says(result.text, "did not say in time") && says(result.text, "watch the radio"));
}

ULTRA_TEST(aTestThatCannotKeySaysWhy) {
    CatStation on;
    const auto failed = [&on] {
        CHECK(on.station.testRadio(on.station.settings(), on.error));
        const RadioTestResult& result = finished(on.station);
        return result.verdict == RadioTestVerdict::Failed && !result.text.empty();
    };
    on.rigctld.refuses_key = true;
    CHECK(failed());
    on.rigctld.silent = true;
    CHECK(failed());
    CHECK(!on.rigctld.keyed);
}

ULTRA_TEST(aTestStoppedBeforeTheRadioAnswersNeverKeysIt) {
    CatStation on;
    on.rigctld.delay_ms = 100;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    on.station.stopAtOnce();
    bool up = false;
    CHECK(within(20.0, [&] {
        up = up || on.rigctld.keyed;
        on.station.update();
        return on.station.snapshot().power == Power::Off;
    }));
    CHECK(!up && finished(on.station).verdict == RadioTestVerdict::Failed);
}

ULTRA_TEST(voxHasNothingToTestAndARunningStationNone) {
    CatStation on;
    OperatorSettings settings = on.station.settings();
    settings.ptt.kind = audio::PttKind::Vox;
    CHECK(!on.station.testRadio(settings, on.error) && !on.error.empty());
    CHECK(on.turnOn());
    CHECK(!on.station.testRadio(on.station.settings(), on.error));
}

// An operator may set the radio up before anything else: only what keys it is looked at.
ULTRA_TEST(theTestAsksForNothingButWhatKeysTheRadio) {
    CatStation on;
    OperatorSettings settings;
    settings.ptt = on.station.settings().ptt;
    settings.radio = on.station.settings().radio;
    settings.tx_level = 7.0;
    CHECK(settings.callsign.empty() && settings.capture.empty() && settings.playback.empty());
    CHECK(on.station.testRadio(settings, on.error));
    CHECK(finished(on.station).verdict == RadioTestVerdict::Passed);
    settings.radio.clear();
    CHECK(!on.station.testRadio(settings, on.error));
    CHECK(on.error == "no radio is chosen, and CAT needs to know which it is");
}

ULTRA_TEST(hamlibsDummyRadioPassesTheTest) {
    SimulatedComputer computer(1);
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt.kind = audio::PttKind::Cat;
    settings.radio = std::to_string(rig::dummyRadio());
    StationController station(settings, computer.machine());
    std::string error;
    CHECK(station.testRadio(settings, error));
    const RadioTestResult& result = finished(station);
    CHECK(result.verdict == RadioTestVerdict::Passed && says(result.text, "MHz"));
}

// A serial line cannot tell whether the radio followed it, and the test does not claim so.
ULTRA_TEST(aLinesTestLeavesTheRadioToTheOperator) {
    std::atomic<int> ups{0};
    SimulatedComputer computer(1);
    Machine machine = computer.machine();
    machine.open_ptt = [&ups](const audio::PttConfig&, std::string&) {
        return std::unique_ptr<audio::PttSwitch>(
            std::make_unique<Line>([&ups](bool keyed) { ups += keyed ? 1 : 0; }));
    };
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "a line"};
    StationController station(settings, machine);
    std::string error;
    CHECK(station.testRadio(settings, error));
    const RadioTestResult& result = finished(station);
    CHECK(result.verdict == RadioTestVerdict::Passed && ups == 1);
    CHECK(says(result.text, "Only the radio shows") && says(result.text, "watch the radio"));
}

// A keying interface on a port of its own, and the radio's CAT on another: the line keys it, and
// CAT says whether it transmits.
ULTRA_TEST(aRadioKeyedByALineOfAnotherPortIsAskedByCat) {
    rig::FakeRigctld rigctld;
    SimulatedComputer computer(1);
    Machine machine = computer.machine();
    std::string opened;
    machine.open_ptt = [&](const audio::PttConfig& line, std::string&) {
        opened = line.port;
        return std::unique_ptr<audio::PttSwitch>(
            std::make_unique<Line>([&rigctld](bool keyed) { rigctld.keyed = keyed; }));
    };
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "a line"};
    settings.radio = std::to_string(rig::kRigctld);
    settings.cat_port = "127.0.0.1:" + std::to_string(rigctld.port());
    StationController station(settings, machine);
    std::string error;
    CHECK(station.testRadio(settings, error));
    CHECK(finished(station).verdict == RadioTestVerdict::Passed && opened == "a line");
    CHECK(says(finished(station).text, "The radio says it transmitted"));
    rigctld.muted = true;
    CHECK(station.testRadio(settings, error));
    CHECK(finished(station).verdict == RadioTestVerdict::Unsure);
    CHECK(says(finished(station).text, "The line was raised, but"));
    CHECK(!rigctld.keyed && rigctld.key_commands == 0);
}

}  // namespace ultra::app
