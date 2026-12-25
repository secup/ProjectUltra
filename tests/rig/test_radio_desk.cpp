// When the radio is asked by itself while callers are answered at once, on a clock of the test's.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "check.hpp"
#include "rig/radio_desk.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

namespace {

using namespace std::chrono_literals;
using Kind = RadioStep::Kind;

// How the far end takes a command: a serial radio that is silent keeps its port open.
enum class Far : std::uint8_t { Answers, Silent, Gone };

struct Asked {
    explicit Asked(bool keys = true) : desk([this] { return use; }, keys, {}) {
        desk.keyed({.done = true, .connected = true});
    }

    // Carries out every step of `span`, each in `takes`; the reads among them. An opening succeeds.
    int readsIn(std::chrono::milliseconds span, std::chrono::milliseconds takes, Far far) {
        int reads = 0;
        for (const auto until = now + span; now < until; now += 10ms) {
            const std::optional<RadioStep> step = desk.next(now);
            if (!step) continue;
            sent.push_back({.kind = step->kind, .at = now});
            const bool opens = step->kind == Kind::Connect;
            const bool releases = step->kind == Kind::Release;
            reads += !opens && !releases;
            const bool done = opens || (far == Far::Answers && !(releases && deaf_to_release));
            now += takes;
            RadioAnswer got{.done = done,
                            .answered = done,
                            .connected = done || far != Far::Gone,
                            .error = done ? "" : "no answer",
                            .took = takes};
            if (done && step->kind == Kind::ReadFrequency) got.frequency_hz = 7'074'000;
            if (done && step->kind == Kind::ReadPtt) {
                got.done = can_tell;
                if (can_tell) got.transmitting = on_air;
            }
            desk.answer(*step, got, now);
        }
        return reads;
    }

    int count(Kind kind) const {
        return static_cast<int>(std::ranges::count(sent, kind, &Sent::kind));
    }

    struct Sent {
        Kind kind = Kind::Connect;
        RadioDesk::Clock::time_point at{};
    };
    std::vector<Sent> sent;
    bool on_air = false;
    bool deaf_to_release = false;
    bool can_tell = true;  // whether it transmits
    RadioUse use = RadioUse::Soon;
    RadioDesk::Clock::time_point now{1h};
    RadioDesk desk;
};

}  // namespace

// A healthy radio is read twice a second and its reading is live. The first read that fails, or
// takes over half the room before an answer, is the last for two minutes, and the reading goes
// stale. Then one more is tried.
ULTRA_TEST(oneBadReadStopsTheReadsWhereACallerMayWait) {
    for (const Far far : {Far::Silent, Far::Answers}) {
        Asked radio;
        CHECK(radio.readsIn(10s, 150ms, Far::Answers) >= 18 && radio.desk.state(radio.now).live);
        CHECK(radio.readsIn(110s, 460ms, far) == 1);
        CHECK(!radio.desk.state(radio.now).live && radio.desk.state(radio.now).age_s > 100.0);
        CHECK(radio.desk.state(radio.now).connected);
        CHECK(radio.readsIn(120s, 460ms, far) == 1);
        CHECK(radio.readsIn(130s, 20ms, Far::Answers) > 10 && radio.desk.state(radio.now).live);
        CHECK(radio.count(Kind::Connect) == 0);
    }
}

// Opening a serial port again moves its lines: one missed answer is told, and the next read uses
// the port as it is.
ULTRA_TEST(aMissedAnswerOpensNoOpenPortAgain) {
    for (const bool asked : {false, true}) {
        Asked radio;
        CHECK(radio.readsIn(10s, 400ms, Far::Silent) == 1 && radio.sent.size() == 1);
        CHECK(radio.desk.state(radio.now).connected);
        CHECK(radio.desk.state(radio.now).error == "no answer");
        if (asked) CHECK(radio.desk.ask({{.kind = Kind::ReadFrequency}}));
        CHECK(radio.readsIn(asked ? 5s : 120s, 20ms, Far::Answers) > 5);
        CHECK(radio.desk.state(radio.now).error.empty() && radio.count(Kind::Connect) == 0);
    }
}

ULTRA_TEST(theOperatorsRefreshStartsTheReadsAgain) {
    Asked radio;
    CHECK(radio.readsIn(5s, 400ms, Far::Silent) == 1);
    CHECK(radio.desk.ask({{.kind = Kind::ReadFrequency}}));
    CHECK(radio.readsIn(10s, 20ms, Far::Answers) > 15 && radio.desk.state(radio.now).live);
}

// No caller waits for a station whose operator accepts first: a radio that is slow is still read.
ULTRA_TEST(aSlowRadioIsReadWhileNoCallerIsAnsweredAtOnce) {
    Asked radio;
    radio.use = RadioUse::Free;
    CHECK(radio.readsIn(10s, 460ms, Far::Answers) > 8);
}

// Beside VOX a lost connection costs no answer, so it is not tried again until the pause is over;
// one that keys the radio is.
ULTRA_TEST(aLostConnectionIsTriedAgainSoonOnlyWhereItKeys) {
    for (const bool keys : {true, false}) {
        Asked radio(keys);
        CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
        CHECK(!radio.desk.state(radio.now).connected);
        (void)radio.readsIn(5s, 20ms, Far::Answers);
        CHECK(radio.count(Kind::Connect) == (keys ? 1 : 0));
        CHECK(radio.desk.state(radio.now).connected == keys);
    }
}

// The opening may have keyed the radio: it is released first and asked twice whether it transmits,
// a VOX radio's hang apart, though the reads by themselves are paused.
ULTRA_TEST(aConnectionOpenedAgainIsReleasedAndLookedAt) {
    for (const bool keys : {true, false}) {
        Asked radio(keys);
        radio.use = keys ? RadioUse::Soon : RadioUse::Free;
        CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
        radio.sent.clear();
        radio.on_air = true;
        (void)radio.readsIn(400ms, 20ms, Far::Answers);
        std::erase_if(radio.sent, [](const Asked::Sent& step) {
            return step.kind == Kind::ReadFrequency || step.kind == Kind::ReadMode;
        });
        std::vector<Kind> kinds;
        std::ranges::transform(radio.sent, std::back_inserter(kinds), &Asked::Sent::kind);
        const std::vector<Kind> released{Kind::Connect, Kind::Release, Kind::ReadPtt,
                                         Kind::ReadPtt};
        const std::vector<Kind> only_seen{Kind::Connect, Kind::ReadPtt, Kind::ReadPtt};
        CHECK(kinds == (keys ? released : only_seen));
        CHECK(radio.sent.back().at - radio.sent[radio.sent.size() - 2].at >= 300ms);
        CHECK(radio.desk.state(radio.now).alarm == kStuckOnAir);
        if (keys) CHECK(radio.readsIn(100s, 20ms, Far::Answers) == 0);
    }
}

// One answer that it transmits is no alarm yet, and no leave to call.
ULTRA_TEST(aRadioInDoubtIsAskedAgainBeforeACall) {
    for (const bool stuck : {false, true}) {
        Asked radio;
        radio.use = RadioUse::Free;
        const auto ptt_read = [&radio] {
            const int before = radio.count(Kind::ReadPtt);
            const auto from = radio.now;
            while (radio.count(Kind::ReadPtt) == before && radio.now < from + 10s)
                (void)radio.readsIn(10ms, 0ms, Far::Answers);
            return radio.now - from;
        };
        (void)ptt_read();
        CHECK(radio.desk.holdForCall(radio.now));
        radio.on_air = true;
        (void)ptt_read();
        CHECK(!radio.desk.holdForCall(radio.now) && radio.desk.state(radio.now).alarm.empty());
        radio.on_air = stuck;
        const auto again = ptt_read();
        CHECK(again >= 300ms && again <= 320ms);
        CHECK(radio.desk.holdForCall(radio.now));
        CHECK(radio.desk.state(radio.now).alarm.empty() == !stuck);
    }
}

// Whatever the station does by then: a radio left transmitting hears nobody.
ULTRA_TEST(theReleaseAfterAnOpeningIsRepeatedUntilItIsTaken) {
    Asked radio;
    CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
    const auto opening = radio.desk.next(radio.now);
    CHECK(opening && opening->kind == Kind::Connect);
    radio.desk.answer({.kind = Kind::Connect}, {.done = true, .answered = true, .connected = true},
                      radio.now);
    radio.use = RadioUse::Station;
    CHECK(radio.readsIn(11s, 400ms, Far::Silent) == 0);
    CHECK(radio.count(Kind::Release) == 3 && radio.count(Kind::Connect) == 0);
    CHECK(radio.desk.state(radio.now).error == "no answer");
    (void)radio.readsIn(20s, 20ms, Far::Answers);
    CHECK(radio.count(Kind::Release) == 4 && radio.desk.state(radio.now).error.empty());
}

// Nothing else the radio does well says that it was released.
ULTRA_TEST(anUnconfirmedReleaseIsToldUntilItIsConfirmed) {
    for (const bool by_looks : {false, true}) {
        Asked radio;
        radio.use = RadioUse::Free;
        CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
        radio.deaf_to_release = true;
        radio.can_tell = by_looks;
        radio.on_air = true;
        CHECK(radio.desk.ask({{.kind = Kind::SetFrequency, .frequency_hz = 3'590'000}}));
        const auto told = [&radio] {
            const RadioState now = radio.desk.state(radio.now);
            return !now.alarm.empty() && !now.error.empty();
        };
        (void)radio.readsIn(100ms, 20ms, Far::Answers);
        CHECK(radio.count(Kind::Release) == 1 && told());
        (void)radio.readsIn(3s, 20ms, Far::Answers);
        CHECK(radio.count(Kind::ReadFrequency) > 1 && radio.count(Kind::Release) == 1 && told());
        CHECK(radio.count(Kind::SetFrequency) == 0 && !radio.desk.state(radio.now).busy);
        CHECK(!radio.desk.ask({{.kind = Kind::SetFrequency, .frequency_hz = 3'590'000}}));
        (by_looks ? radio.on_air : radio.deaf_to_release) = false;
        (void)radio.readsIn(6s, 20ms, Far::Answers);
        CHECK(radio.desk.state(radio.now).alarm.empty());
        CHECK(radio.desk.ask({{.kind = Kind::SetFrequency, .frequency_hz = 3'590'000}}));
        (void)radio.readsIn(100ms, 20ms, Far::Answers);
        CHECK(radio.count(Kind::SetFrequency) == 1 && radio.desk.state(radio.now).error.empty());
    }
}

// What the reads say is no answer to a key command, nor one key command's to the other.
ULTRA_TEST(aFailedKeyCommandIsToldUntilOneLikeItWorks) {
    Asked radio;
    const auto told = [&radio] { return !radio.desk.state(radio.now).error.empty(); };
    radio.desk.keyed({.keyed = true, .connected = true, .error = "refused"});
    radio.desk.keyed({.done = true, .connected = true});
    (void)radio.readsIn(3s, 20ms, Far::Answers);
    CHECK(told() && radio.desk.state(radio.now).alarm.empty());
    radio.desk.keyed({.keyed = true, .done = true, .connected = true});
    CHECK(!told());
    radio.desk.keyed({.connected = true, .error = "refused"});
    CHECK(told() && radio.desk.state(radio.now).alarm == kReleaseUnconfirmed);
    radio.desk.keyed({.done = true, .connected = true});
    CHECK(!told() && radio.desk.state(radio.now).alarm.empty());
}

// A radio that cannot be asked is taken neither for released nor for silent.
ULTRA_TEST(aRadioThatCannotTellConfirmsNothing) {
    Asked radio;
    radio.use = RadioUse::Free;
    radio.can_tell = false;
    CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
    radio.deaf_to_release = true;
    (void)radio.readsIn(30s, 20ms, Far::Answers);
    CHECK(radio.count(Kind::ReadPtt) > 2 && radio.count(Kind::Release) > 3);
    CHECK(radio.desk.state(radio.now).alarm == kReleaseUnconfirmed);
}

// The line releases what a key command opened; whether it worked is looked at all the same.
ULTRA_TEST(aConnectionAKeyCommandOpenedIsLookedAt) {
    Asked radio;
    CHECK(radio.readsIn(5s, 400ms, Far::Silent) == 1);
    radio.desk.keyed({.done = true, .connected = true, .opened = true});
    radio.on_air = true;
    CHECK(radio.readsIn(5s, 20ms, Far::Answers) == 2 && radio.count(Kind::Release) == 0);
    CHECK(radio.desk.state(radio.now).alarm == kStuckOnAir);
}

// A connection that opens and is lost at the first command ends the wish it was opened for.
ULTRA_TEST(aWishIsNotTriedForEver) {
    Asked radio;
    CHECK(radio.readsIn(100ms, 620ms, Far::Gone) == 1);
    CHECK(radio.desk.ask({{.kind = Kind::ReadFrequency}}));
    (void)radio.readsIn(4s, 220ms, Far::Gone);
    CHECK(!radio.desk.state(radio.now).busy && radio.count(Kind::Connect) == 1);
}

ULTRA_TEST(aCommandOutOverASecondIsTold) {
    Asked radio;
    CHECK(radio.desk.next(radio.now).has_value());
    CHECK(radio.desk.state(radio.now + 900ms).error.empty());
    CHECK(radio.desk.state(radio.now + 1100ms).error.find("PTT not available") !=
          std::string::npos);
}

}  // namespace ultra::rig
