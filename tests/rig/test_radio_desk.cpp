// When the radio is asked by itself while callers are answered at once, on a clock of the test's.

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "check.hpp"
#include "rig/radio_desk.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

namespace {

using namespace std::chrono_literals;
using Kind = RadioStep::Kind;

struct Asked {
    explicit Asked(bool keys = true) : desk([this] { return use; }, keys, {}) {
        desk.keyed(true, {});
    }

    // Answers every step of `span`, each after `takes`, or lets it fail with the connection; the
    // reads among them.
    int readsIn(std::chrono::milliseconds span, std::chrono::milliseconds takes, bool answers) {
        int reads = 0;
        for (const auto until = now + span; now < until; now += 10ms) {
            const std::optional<RadioStep> step = desk.next(now);
            if (!step) continue;
            const bool connects = step->kind == Kind::Connect;
            reads += !connects;
            const bool done = answers || connects;
            now += takes;
            desk.answer(*step,
                        {.done = done,
                         .answered = done,
                         .connected = done,
                         .error = done ? "" : "no answer",
                         .frequency_hz = step->kind == Kind::ReadFrequency && done
                                             ? std::optional<std::int64_t>(7'074'000)
                                             : std::nullopt,
                         .took = takes},
                        now);
        }
        return reads;
    }

    RadioUse use = RadioUse::Soon;
    RadioDesk::Clock::time_point now{1h};
    RadioDesk desk;
};

}  // namespace

// A healthy radio is read twice a second and its reading is live. The first read that fails, or
// takes over half the room before an answer, is the last for two minutes, and the reading goes
// stale. Then one more is tried.
ULTRA_TEST(oneBadReadStopsTheReadsWhereACallerMayWait) {
    for (const bool fails : {true, false}) {
        Asked radio;
        CHECK(radio.readsIn(10s, 150ms, true) >= 18 && radio.desk.state(radio.now).live);
        const auto bad = fails ? 620ms : 460ms;
        CHECK(radio.readsIn(110s, bad, !fails) == 1);
        CHECK(!radio.desk.state(radio.now).live && radio.desk.state(radio.now).age_s > 100.0);
        CHECK(radio.desk.state(radio.now).connected);
        CHECK(radio.readsIn(120s, bad, !fails) == 1);
        CHECK(radio.readsIn(130s, 20ms, true) > 10 && radio.desk.state(radio.now).live);
    }
}

ULTRA_TEST(theOperatorsRefreshStartsTheReadsAgain) {
    Asked radio;
    CHECK(radio.readsIn(5s, 620ms, false) == 1);
    CHECK(radio.desk.ask({{.kind = Kind::ReadFrequency}}));
    CHECK(radio.readsIn(10s, 20ms, true) > 15 && radio.desk.state(radio.now).live);
}

// No caller waits for a station whose operator accepts first: a radio that is slow is still read.
ULTRA_TEST(aSlowRadioIsReadWhileNoCallerIsAnsweredAtOnce) {
    Asked radio;
    radio.use = RadioUse::Free;
    CHECK(radio.readsIn(10s, 460ms, true) > 8);
}

// Beside VOX a lost connection costs no answer, so it is not tried again until the pause is over;
// one that keys the radio is.
ULTRA_TEST(aLostConnectionIsTriedAgainSoonOnlyWhereItKeys) {
    for (const bool keys : {true, false}) {
        Asked radio(keys);
        CHECK(radio.readsIn(5s, 620ms, false) == 1);
        CHECK(radio.desk.state(radio.now).connected == keys);
    }
}

ULTRA_TEST(aCommandOutOverASecondIsTold) {
    Asked radio;
    CHECK(radio.desk.next(radio.now).has_value());
    CHECK(radio.desk.state(radio.now + 900ms).error.empty());
    CHECK(radio.desk.state(radio.now + 1100ms).error.find("cannot be keyed") != std::string::npos);
}

}  // namespace ultra::rig
