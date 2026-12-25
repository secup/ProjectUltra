// What one command to the radio costs, whatever the other end does: what is asked and the time
// given everywhere, the clock where this computer keeps time.

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <utility>

#include "audio/ptt.hpp"
#include "audio/ptt_line.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "on_time.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/hamlib_link.hpp"
#include "rig/opened_radio.hpp"

namespace ultra::rig {

namespace {

constexpr std::chrono::milliseconds kLongest(audio::kLongestCommand / kSamplesPerMs);
// The most Hamlib asks a rigctld before a new connection's first command: 4.7 asks five questions
// and waits some 170 ms by itself (kReopening); 4.5.5 asks eight and waits 50 ms.
constexpr int kAskedAtOpening = 5;
constexpr int kAskedAtOpeningBefore = 8;
constexpr std::chrono::milliseconds kReopeningBefore{100};

// What one turn of the line asked, and the time that takes a computer that adds none: each answer's
// delay, and the whole of `answer` for one that does not come. The goodbye is not waited for.
struct Asked {
    int questions = 0;
    int key_commands = 0;
    std::chrono::milliseconds given{0};
};

Asked askedOf(FakeRigctld& rigctld, std::chrono::milliseconds answer) {
    Asked all;
    for (const FakeRigctld::Asked& one : rigctld.takeAsked()) {
        if (one.line == "q") continue;
        ++all.questions;
        all.key_commands += one.line.starts_with("T") ? 1 : 0;
        all.given += one.answered ? std::chrono::milliseconds(rigctld.delay_ms) : answer;
    }
    return all;
}

struct Command {
    const char* what;
    bool keyed;
    bool expected;  // that it gets through
};

// Gives it, and holds it to the second. No `rigctld`: nothing listens there.
void oneCommand(const Opened& net, FakeRigctld* rigctld, test::OnTime& on_time,
                const Command& command) {
    const bool open = net.radio().state().connected;
    if (rigctld != nullptr) (void)rigctld->takeAsked();
    bool done = false;
    const double ms = msOf([&] { done = net.keying().set(command.keyed); });
    const Asked asked =
        rigctld != nullptr ? askedOf(*rigctld, open ? kAnswer : kAnswerConnecting) : Asked{};
    std::printf("  %-34s %4.0f ms, %s, %d asked\n", command.what, ms, done ? "done" : "failed",
                asked.questions);
    CHECK(asked.key_commands <= 1 && asked.questions <= 1 + (open ? 0 : kAskedAtOpeningBefore));
    const auto reopening = asked.questions > 1 + kAskedAtOpening ? kReopeningBefore : kReopening;
    CHECK(asked.given + (open ? kClosing : reopening) < kLongest);
    CHECK(command.expected || !done);
    CHECK_ON_TIME(on_time, done == command.expected && ms < kLongest.count());
    // A slow computer may not get to the command in the turn that connects.
    for (int turn = 0; command.expected && !done && turn < 20; ++turn)
        done = net.keying().set(command.keyed);
    CHECK(done == command.expected);
}

}  // namespace

// The bound audio::PttSwitch promises, whatever the other end does, in what each case takes here.
ULTRA_ISOLATED_TEST(noCommandTakesASecond) {
    test::OnTime on_time;
    auto rigctld = std::make_unique<FakeRigctld>();
    const std::uint16_t port = rigctld->port();
    const Opened net(rigctldAt(port));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    const auto within = [&](const char* what, bool keyed, bool expected) {
        oneCommand(net, rigctld.get(), on_time, {what, keyed, expected});
    };
    within("answers", true, true);
    rigctld->delay_ms = 150;
    within("answers after 150 ms", false, true);
    rigctld->delay_ms = 0;
    rigctld->silent = true;
    within("silent, connected", true, false);
    within("silent, connecting again", false, false);
    rigctld->silent = false;
    within("answers again", false, true);
    rigctld->silent = true;
    within("silent again", true, false);
    rigctld->silent = false;
    rigctld->delay_ms = 100;  // the connection takes the turn, the command goes in the next
    within("connecting, 100 ms an answer", false, false);
    within("connected so", false, true);
    rigctld->delay_ms = 0;
    rigctld->dies_at_key = true;
    within("dies at the command", true, false);
    CHECK(rigctld->keyed);  // it took the command: the radio is up
    rigctld->dies_at_key = false;
    within("the release, connecting again", false, true);
    CHECK(!rigctld->keyed);
    CHECK(net.keying().set(true));
    rigctld.reset();
    within("gone, connected", false, false);
    within("gone, connecting again", false, false);
    rigctld = std::make_unique<FakeRigctld>(port);
    rigctld->keyed = true;
    within("back", false, true);
    CHECK(!rigctld->keyed);
}

ULTRA_ISOLATED_TEST(settingTheModeTakesUnderASecond) {
    test::OnTime on_time;
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    // `unsaid`: what Hamlib waits for beside its questions' answers.
    const auto within = [&](const char* what, const char* mode, std::chrono::milliseconds unsaid) {
        CHECK(net.radio().tune(std::nullopt, mode));
        (void)rigctld.takeAsked();
        const double ms = msOf([&net] { net.keying().rest(); });
        const Asked asked = askedOf(rigctld, kAnswer);
        std::printf("  %-34s %4.0f ms, %d asked\n", what, ms, asked.questions);
        CHECK(asked.questions >= 1 && asked.questions <= 5);
        CHECK(asked.given + unsaid + kClosing < kLongest);
        CHECK_ON_TIME(on_time, ms < kLongest.count());
        while (net.radio().state().busy)
            net.keying().rest();
    };
    constexpr std::chrono::milliseconds kNothing{0};
    rigctld.delay_ms = 50;
    within("50 ms an answer", "LSB", kNothing);
    CHECK(net.radio().state().mode == "LSB");
    rigctld.delay_ms = 0;
    rigctld.knows_lock = false;
    within("its lock unknown", "USB", kAnswer);  // a second line after the refusal
    rigctld.silent = true;
    within("silent", "LSB", kNothing);
}

// The time a read takes is not a command's: the timing an app sets by slowestCommand would pay for
// it at every turn.
ULTRA_ISOLATED_TEST(aReadIsNotCountedAsAKeyCommand) {
    test::OnTime on_time;
    FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.delay_ms = 300;
    (void)rigctld.takeAsked();
    Line radio(std::move(net.opened.keying));
    CHECK(until([&] { return !rigctld.takeAsked().empty(); }));  // the answer is still on its way
    rigctld.delay_ms = 0;
    ++radio.edges;
    const auto keyed = [&] { return radio.line.keyed(); };
    const auto over = [&] { return keyed() || radio.line.fault() != audio::PttFault::None; };
    CHECK(until(over));
    if (!keyed()) {  // the read took longer than a slow computer had: refused, and let go
        CHECK_ON_TIME(on_time, keyed());
        CHECK(until([&] { return radio.line.fault() == audio::PttFault::CommandFailed; }));
        CHECK(!rigctld.keyed);
        return;
    }
    ++radio.edges;
    CHECK(until([&] { return !radio.line.keyed(); }) && radio.line.close());
    CHECK(radio.line.slowestCommand() > 0);
    CHECK_ON_TIME(on_time, radio.line.slowestCommand() < samplesFromMs(250));
}

}  // namespace ultra::rig
