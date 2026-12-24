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

// The driver, told the station's PTT as a level.
struct Asked {
    explicit Asked(FakeRadio& radio) : line(radio, kLimits) {}
    void step(bool up, std::uint64_t periods, SampleTime now) {
        if (up != ((edges & 1U) != 0)) ++edges;
        line.step(edges, periods, now);
    }
    bool keyed() const { return line.keyed(); }
    PttFault fault() const { return line.fault(); }
    PttDriver line;
    std::uint64_t edges = 0;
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
    const KeyingTiming real = keyedThrough(PttKind::SerialRts, 960, {.ptt_tail = 100});
    CHECK(real.command_latency == 960 && real.command_spread == 960 && real.ptt_tail == 100);
    CHECK(keyedThrough(PttKind::Vox, 960, {}).command_latency == 0);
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
    Asked driver(radio);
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
    Asked driver(radio);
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
    Asked driver(radio);
    std::uint64_t periods = 0;
    SampleTime now = 0;
    for (; now <= kLimits.longest; now += 4'800)
        driver.step(true, ++periods, now);
    CHECK(radio.on && driver.fault() == PttFault::None);
    driver.step(true, ++periods, now);
    CHECK(!radio.on && driver.fault() == PttFault::HeldTooLong);
    // Two key-downs with a release between are each timed alone.
    FakeRadio second;
    Asked again(second);
    for (SampleTime at = 0; at < 2 * kLimits.longest; at += 4'800)
        again.step(at != kLimits.longest, ++periods, at);
    CHECK(second.on && again.fault() == PttFault::None);
}

// A release over before the line looked again is still given to the radio, and starts the longest
// key-down anew.
ULTRA_TEST(aReleaseBetweenTwoLooksReachesTheRadio) {
    FakeRadio radio;
    PttDriver driver(radio, kLimits);
    CHECK(driver.release());  // as the line's thread first does
    driver.step(1, 1, 480);
    CHECK(driver.answered() == 2);
    driver.step(3, 2, kLimits.longest);
    CHECK(driver.answered() == 4);  // keyed before and after: two commands to time all the same
    CHECK(radio.commands == std::vector<bool>({false, true, false, true}));
    driver.step(3, 3, kLimits.longest + 960);
    CHECK(driver.answered() == 4);
    CHECK(radio.on && driver.fault() == PttFault::None);
    // A whole key-down missed: nothing to send but the release.
    driver.step(6, 4, kLimits.longest + 1'440);
    CHECK(!radio.on && radio.commands.size() == 5);
}

// Its answer lost, a key-up may have keyed the radio.
ULTRA_TEST(aRefusedKeyUpIsReleasedAndNotTriedAgain) {
    FakeRadio radio;
    Asked driver(radio);
    driver.step(false, 1, 480);
    radio.refusals = 1;
    driver.step(true, 2, 960);
    driver.step(true, 3, 1'440);
    CHECK(radio.commands == std::vector<bool>({false, true, false}));
    CHECK(!radio.on && driver.fault() == PttFault::CommandFailed);
}

ULTRA_TEST(aFailedReleaseIsRetriedAndSaidUntilItGetsThrough) {
    FakeRadio radio;
    Asked driver(radio);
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
    std::atomic<std::uint64_t> edges{0};
    std::atomic<std::uint64_t> periods{0};
    auto owned = std::make_unique<FakeRadio>();
    const FakeRadio& radio = *owned;
    edges = 1;  // up already: the radio is still released first
    PttLine line(std::move(owned),
                 {.edges = [&] { return edges.load(); }, .periods = [&] { return ++periods; }},
                 {.longest = samplesFromMs(60'000), .stall = samplesFromMs(60'000)});
    const auto until = [&](bool keyed) {
        for (int i = 0; i < 5'000 && line.keyed() != keyed; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return line.keyed() == keyed;
    };
    CHECK(until(true));
    ++edges;
    CHECK(until(false));
    ++edges;
    CHECK(until(true) && line.slowestCommand() > 0);
    CHECK(line.close() && !radio.on && !line.keyed());
    CHECK(radio.commands == std::vector<bool>({false, true, false, true, false}));
}

ULTRA_TEST(aLineThatCannotReleaseItsRadioSaysSoAtTheEnd) {
    auto owned = std::make_unique<FakeRadio>();
    owned->refusals = 1'000'000;
    PttLine line(std::move(owned), {.edges = [] { return 0U; }, .periods = [] { return 0U; }},
                 kLimits);
    CHECK(!line.close() && line.fault() == PttFault::ReleaseFailed);
}

// A command that does not come back is told while it hangs, and the warning stands, whatever is
// under way, until a release has got through.
ULTRA_TEST(aCommandThatHangsIsToldUntilTheRadioIsReleased) {
    struct Gates {
        std::atomic<bool> key{false};
        std::atomic<bool> release{false};  // the line's first command passes it
        std::atomic<int> releases{0};
        std::atomic<int> keys{0};
    };
    class GatedRadio : public PttSwitch {
       public:
        explicit GatedRadio(Gates& gates) : gates_(gates) {}
        bool set(bool keyed) override {
            const bool first = ++(keyed ? gates_.keys : gates_.releases) == 1 && !keyed;
            while (!first && !(keyed ? gates_.key : gates_.release).load())
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            return true;
        }

       private:
        Gates& gates_;
    };
    Gates gates;
    std::atomic<std::uint64_t> edges{0};
    std::atomic<std::uint64_t> periods{0};
    const auto until = [](const auto& holds) {
        for (int ms = 0; ms < 10'000 && !holds(); ++ms)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return holds();
    };
    PttLine line(std::make_unique<GatedRadio>(gates),
                 {.edges = [&] { return edges.load(); }, .periods = [&] { return ++periods; }},
                 kLimits, samplesFromMs(300));
    edges = 1;
    CHECK(until([&] { return gates.keys == 1; }) && gates.releases == 1);
    CHECK(until([&] { return line.fault() == PttFault::CommandHangs; }) && !line.keyed());
    gates.key = true;  // it answers, late: the release that follows is out, inside its own bound
    CHECK(until([&] { return gates.releases == 2; }));
    const PttFault between = line.fault();
    CHECK(between == PttFault::ReleaseFailed || between == PttFault::CommandHangs);
    gates.release = true;
    CHECK(until([&] { return line.fault() == PttFault::CommandFailed; }));
    edges = 3;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK(gates.keys == 1 && !line.keyed() && line.close());
}

// A reader held up between its two looks accuses no command that has answered since, and one it
// does accuse has failed.
ULTRA_TEST(onlyACommandStillOutIsCalledHung) {
    class LookedAt : public PttSwitch {
       public:
        bool set(bool /*keyed*/) override {
            seen = timed->sentAt();
            if (late > 0) accused = timed->hangs(seen, seen + late);
            return true;
        }
        TimedSwitch* timed = nullptr;
        SampleTime late = 0;
        bool accused = false;
        SampleTime seen = 0;
    };
    LookedAt radio;
    // The bound is a minute, so that no slow computer passes it; the looks name their own time.
    constexpr SampleTime kMinute = samplesFromMs(60'000);
    TimedSwitch timed(radio, kMinute);
    radio.timed = &timed;
    CHECK(timed.set(true) && radio.seen > 0 && timed.sentAt() == 0);
    CHECK(!timed.hangs(radio.seen, radio.seen + kMinute + 1) && !timed.unsettled());
    radio.late = kMinute;
    CHECK(timed.set(true) && !radio.accused);  // at the bound, not past it
    radio.late = kMinute + 1;
    CHECK(!timed.set(true) && radio.accused && timed.unsettled() && !timed.overdue());
    radio.late = 0;
    CHECK(timed.set(false) && timed.unsettled());
    timed.settled();
    CHECK(!timed.unsettled());
}

}  // namespace ultra::audio
