// The Test button's key-up: short, without sound, always released, and what it tells.

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include "cat_station.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

const RadioTestResult& finished(StationController& station) {
    CHECK(within(20.0, [&station] {
        station.update();
        return station.snapshot().power == Power::Off;
    }));
    static const RadioTestResult kNone;
    CHECK(station.testResult().has_value());
    return station.testResult() ? *station.testResult() : kNone;
}

bool says(const std::string& text, const char* what) {
    return text.find(what) != std::string::npos;
}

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
    CHECK(result.good && !result.may_transmit && !result.says_it_transmits);
    CHECK(says(result.text, "keyed and released") && says(result.text, "7.074.000 MHz"));
    CHECK(!on.rigctld.keyed && on.station.snapshot().power == Power::Off);
    CHECK(on.turnOn());
}

ULTRA_TEST(aRadioThatStaysOnTheAirAfterItsTestIsSaid) {
    CatStation on;
    on.rigctld.stuck = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    const RadioTestResult& result = finished(on.station);
    CHECK(!result.good && result.says_it_transmits);
    CHECK(on.station.snapshot().may_transmit && on.station.snapshot().says_it_transmits);
    CHECK(!on.station.testRadio(on.station.settings(), on.error));
    on.station.radioIsReleased();
    CHECK(!on.station.snapshot().may_transmit);
}

ULTRA_TEST(aTestThatCannotKeySaysWhy) {
    CatStation on;
    on.rigctld.refuses_key = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    CHECK(!finished(on.station).good && !on.station.testResult()->text.empty());
    on.rigctld.silent = true;
    CHECK(on.station.testRadio(on.station.settings(), on.error));
    CHECK(!finished(on.station).good && !on.station.testResult()->text.empty());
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
    CHECK(!up && !finished(on.station).good);
}

ULTRA_TEST(voxHasNothingToTestAndARunningStationNone) {
    CatStation on;
    OperatorSettings settings = on.station.settings();
    settings.ptt.kind = audio::PttKind::Vox;
    CHECK(!on.station.testRadio(settings, on.error) && !on.error.empty());
    CHECK(on.turnOn());
    CHECK(!on.station.testRadio(on.station.settings(), on.error));
}

ULTRA_TEST(hamlibsDummyRadioPassesTheTest) {
    SimulatedComputer computer(1);
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt.kind = audio::PttKind::Cat;
    settings.radio = std::to_string(rig::kDummyRadio);
    StationController station(settings, computer.machine());
    std::string error;
    CHECK(station.testRadio(settings, error));
    const RadioTestResult& result = finished(station);
    CHECK(result.good && says(result.text, "MHz"));
}

// A serial line cannot tell whether the radio followed it, and the test does not claim so.
ULTRA_TEST(aLinesTestLeavesTheRadioToTheOperator) {
    struct Line final : audio::PttSwitch {
        explicit Line(std::atomic<int>& ups) : ups_(ups) {}
        bool set(bool keyed) override {
            ups_ += keyed ? 1 : 0;
            up_ = keyed;
            return true;
        }
        std::atomic<int>& ups_;
        bool up_ = false;
    };
    std::atomic<int> ups{0};
    SimulatedComputer computer(1);
    Machine machine = computer.machine();
    machine.open_ptt = [&ups](const audio::PttConfig&, std::string&) {
        return std::unique_ptr<audio::PttSwitch>(std::make_unique<Line>(ups));
    };
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "a line"};
    StationController station(settings, machine);
    std::string error;
    CHECK(station.testRadio(settings, error));
    const RadioTestResult& result = finished(station);
    CHECK(result.good && ups == 1 && says(result.text, "Only the radio shows"));
}

}  // namespace ultra::app
