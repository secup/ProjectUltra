// The radio's switch driven from the station's PTT (audio.md, PTT): whatever fails, the
// transmitter comes down, and stays down.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "audio/ptt.hpp"
#include "audio/ptt_line.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

constexpr PttLimits kLimits{.longest = 960'000, .stall = 6'000};

// A radio that takes a command, or refuses it: a refused one may still have reached it.
class FakeRadio : public PttSwitch {
   public:
    bool set(bool keyed) override {
        commands.push_back(keyed);
        if (refusals > 0) {
            --refusals;
            return false;
        }
        on = keyed;
        return true;
    }
    std::vector<bool> commands;
    int refusals = 0;
    bool on = true;  // as a crashed program may have left it
};

}  // namespace

ULTRA_TEST(theKeyingMethodFollowsFromThePttChoice) {
    const KeyingTiming vox{.method = KeyingMethod::Vox};
    const KeyingTiming line{.method = KeyingMethod::Ptt};
    CHECK(keyingAgrees({.kind = PttKind::Vox}, vox) && !keyingAgrees({.kind = PttKind::Vox}, line));
    for (const PttKind kind : {PttKind::SerialRts, PttKind::SerialDtr, PttKind::Rigctld}) {
        CHECK(keyingAgrees({.kind = kind}, line) && !keyingAgrees({.kind = kind}, vox));
        CHECK(firstCommandLatency(kind) > 0);
    }
    std::string error;
    CHECK(!openPtt({.kind = PttKind::Vox}, error) && !error.empty());
}

ULTRA_TEST(aPortThatIsNotThereIsRefusedWithItsName) {
    std::string error;
    CHECK(!openPtt({.kind = PttKind::SerialRts, .port = "no-such-port"}, error));
    CHECK(error.find("no-such-port") != std::string::npos);
}

ULTRA_TEST(theRadioIsReleasedFirstAndToldOnlyWhatChanged) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    std::uint64_t periods = 0;
    SampleTime now = 0;
    const auto steps = [&](bool asked, int count) {
        for (int i = 0; i < count; ++i)
            driver.step(asked, ++periods, now += 480);
    };
    steps(false, 3);
    CHECK(!radio.on);
    steps(true, 100);
    CHECK(radio.on && driver.keyed());
    steps(false, 3);
    CHECK(!radio.on && !driver.keyed() && driver.fault() == PttFault::None);
    CHECK(radio.commands == std::vector<bool>({false, true, false}));
}

// The callback stopped with the station still asking: nothing inside it can release the radio.
ULTRA_TEST(aStalledCardReleasesTheRadioForGood) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    driver.step(true, 1, 480);
    driver.step(true, 1, 480 + kLimits.stall);
    CHECK(radio.on && driver.fault() == PttFault::None);
    driver.step(true, 1, 481 + kLimits.stall);
    CHECK(!radio.on && driver.fault() == PttFault::CardStalled);
    driver.step(false, 2, 20'000);
    driver.step(true, 3, 20'480);
    CHECK(!radio.on && driver.fault() == PttFault::CardStalled);
}

ULTRA_TEST(aKeyDownPastTheLongestReleasesTheRadioForGood) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    std::uint64_t periods = 0;
    SampleTime now = 0;
    for (; now <= kLimits.longest; now += 4'800)
        driver.step(true, ++periods, now);
    CHECK(radio.on && driver.fault() == PttFault::None);
    driver.step(true, ++periods, now);
    CHECK(!radio.on && driver.fault() == PttFault::HeldTooLong);
    // Two key-downs with a release between are each timed alone.
    FakeRadio second;
    PttDriver again(second, kLimits);
    for (SampleTime at = 0; at < 2 * kLimits.longest; at += 4'800)
        again.step(at != kLimits.longest, ++periods, at);
    CHECK(second.on && again.fault() == PttFault::None);
}

// Its answer lost, a key-up may have keyed the radio.
ULTRA_TEST(aRefusedKeyUpIsReleasedAndNotTriedAgain) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    driver.step(false, 1, 480);
    radio.refusals = 1;
    driver.step(true, 2, 960);
    driver.step(true, 3, 1'440);
    CHECK(radio.commands == std::vector<bool>({false, true, false}));
    CHECK(!radio.on && driver.fault() == PttFault::CommandFailed);
}

ULTRA_TEST(aFailedReleaseIsRetriedAndSaidUntilItGetsThrough) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    driver.step(true, 1, 480);
    radio.refusals = 3;
    for (std::uint64_t i = 2; i < 5; ++i) {
        driver.step(false, i, static_cast<SampleTime>(i) * 480);
        CHECK(radio.on && driver.fault() == PttFault::ReleaseFailed);
    }
    driver.step(true, 5, 2'400);  // still asked to: a radio in an unknown state is only released
    CHECK(!radio.on && driver.fault() == PttFault::CommandFailed);
}

// The thread, on the wall clock: only what holds however late it runs.
ULTRA_TEST(theLineFollowsThePttAndReleasesAtItsEnd) {
    std::atomic<bool> ptt{false};
    std::atomic<std::uint64_t> periods{0};
    auto owned = std::make_unique<FakeRadio>();
    const FakeRadio& radio = *owned;
    PttLine line(std::move(owned),
                 {.ptt = [&] { return ptt.load(); }, .periods = [&] { return ++periods; }},
                 {.longest = samplesFromMs(60'000), .stall = samplesFromMs(60'000)});
    const auto until = [&](bool keyed) {
        for (int i = 0; i < 5'000 && line.keyed() != keyed; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return line.keyed() == keyed;
    };
    ptt = true;
    CHECK(until(true));
    ptt = false;
    CHECK(until(false));
    ptt = true;
    CHECK(until(true) && line.slowestCommand() > 0);
    CHECK(line.close() && !radio.on && !line.keyed());
    CHECK(radio.commands == std::vector<bool>({false, true, false, true, false}));
}

ULTRA_TEST(aLineThatCannotReleaseItsRadioSaysSoAtTheEnd) {
    auto owned = std::make_unique<FakeRadio>();
    owned->refusals = 1'000'000;
    PttLine line(std::move(owned), {.ptt = [] { return false; }, .periods = [] { return 0U; }},
                 kLimits);
    CHECK(!line.close() && line.fault() == PttFault::ReleaseFailed);
}

}  // namespace ultra::audio
