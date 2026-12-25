// What the operator asks of the radio: done whole, or told.

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <thread>

#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
#include "rig/radio.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

namespace {

bool says(const Opened& net, const char* words) {
    return net.radio().state().error.find(words) != std::string::npos;
}

}  // namespace

// Hamlib says that both were set.
ULTRA_TEST(aModeTheRadioDidNotTakeIsSaid) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    const auto tune_to = [&net](const char* mode) {
        CHECK(net.radio().tune(std::nullopt, mode));
        finishWish(net);
    };
    rigctld.mode_locked = true;
    tune_to("LSB");
    CHECK(!rigctld.lsb && net.radio().state().mode == "USB");
    CHECK(net.radio().state().error.find("does not take LSB") != std::string::npos);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    const int before = rigctld.reads;
    net.keying().rest();  // the next reading by itself leaves the refusal standing
    CHECK(rigctld.reads == before + 1 && !net.radio().state().error.empty());

    rigctld.knows_lock = false;
    tune_to("LSB");
    CHECK(net.radio().state().connected && net.radio().state().error.empty() == rigctld.lsb);
}

ULTRA_TEST(aWishTheStationCutsShortIsDroppedAndSaid) {
    const FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().tune(3'590'000, "LSB") && !net.radio().refresh());
    net.keying().rest();
    net.use = RadioUse::Station;
    net.keying().rest();
    const RadioState now = net.radio().state();
    CHECK(rigctld.hz == 3'590'000 && !rigctld.lsb && !now.busy && !now.error.empty());
}

// A frontend that asks again and again until it may call holds nothing off, and calls on both the
// new frequency and the new mode.
ULTRA_TEST(aCallWaitsForTheWholeTune) {
    const FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().tune(3'590'000, "LSB"));
    int steps = 0;
    for (; net.radio().state().busy && steps < 20; ++steps) {
        CHECK(!net.radio().readyToCall());
        net.keying().rest();
    }
    CHECK(steps == 4 && rigctld.lsb && rigctld.hz == 3'590'000);
    CHECK(net.radio().readyToCall());
}

ULTRA_TEST(aRefusedModeStandsBeforeACall) {
    FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.mode_locked = true;
    CHECK(net.radio().tune(3'590'000, "LSB"));
    finishWish(net);
    CHECK(net.radio().readyToCall());
    CHECK(says(net, "does not take LSB"));
    // Nor does a call that cuts the look afterwards short hide it.
    CHECK(net.radio().tune(std::nullopt, "LSB"));
    std::this_thread::sleep_for(std::chrono::milliseconds(1'050));
    net.keying().rest();
    net.use = RadioUse::Station;
    net.keying().rest();
    CHECK(!net.radio().state().busy && says(net, "does not take LSB"));
}

// The frequency is set and the mode is not: the operator hears of both, until the next wish.
ULTRA_TEST(aTuneThatACallCutsInTwoSaysWhatIsMissing) {
    const FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().tune(3'590'000, "LSB"));
    net.keying().rest();
    net.use = RadioUse::Station;
    net.keying().rest();
    CHECK(rigctld.hz == 3'590'000 && !rigctld.lsb && !net.radio().state().busy);
    CHECK(says(net, "the mode LSB was not set"));
    net.use = RadioUse::Free;
    for (int i = 0; i < 4; ++i) {
        std::this_thread::sleep_for(kReadEvery);
        net.keying().rest();
    }
    CHECK(net.radio().state().frequency_hz == 3'590'000);
    CHECK(says(net, "the mode LSB was not set"));
}

ULTRA_TEST(aModeTheRadioCannotTellIsNotCalledSet) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.tells_mode = false;
    CHECK(net.radio().tune(std::nullopt, "LSB"));
    finishWish(net);
    CHECK(rigctld.lsb && says(net, "not confirmed"));
}

// While a wish's last reading is out the radio still belongs to it: no other is taken, whose steps
// that reading's failure would clear and whose name its error would bear.
ULTRA_TEST(aWishIsOneUntilItsLastAnswer) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().tune(3'590'000, ""));
    net.keying().rest();
    net.keying().rest();
    rigctld.silent = true;
    std::thread line([&net] { net.keying().rest(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(net.radio().state().busy && !net.radio().tune(7'100'000, "LSB"));
    line.join();
    CHECK(!net.radio().state().busy && says(net, "does not answer"));
    rigctld.silent = false;
    net.keying().rest();  // it connects again: what the wish lacks is still told
    CHECK(net.radio().state().connected && says(net, "does not answer"));
}

// Over the wire: the connection lost at a read is made once, released and looked at, with callers
// answered at once and nobody asking for anything.
ULTRA_TEST(aConnectionMadeAgainIsReleasedOverTheWire) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()), RadioUse::Soon);
    CHECK(net && rigctld.openings == 1 && rigctld.key_commands == 1);
    if (!net) return;
    const auto rest_until = [&net](const auto& holds) {
        return until([&] {
            net.keying().rest();
            return holds();
        });
    };
    rigctld.silent = true;
    CHECK(rest_until([&] { return !net.radio().state().connected; }));
    rigctld.silent = false;
    rigctld.stuck = true;
    CHECK(rest_until([&] { return !net.radio().state().alarm.empty(); }));
    CHECK(rigctld.openings == 2 && rigctld.key_commands == 2 && !rigctld.keyed);
}

// A reading nobody asked for fails while a wish waits: the wish is carried out all the same.
ULTRA_TEST(aFailedReadingOfItsOwnDropsNoWish) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.silent = true;
    std::thread line([&net] { net.keying().rest(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(net.radio().tune(3'590'000, "LSB"));
    line.join();
    rigctld.silent = false;
    CHECK(net.radio().state().busy);
    finishWish(net);
    CHECK(rigctld.hz == 3'590'000 && rigctld.lsb && net.radio().state().error.empty());
}

}  // namespace ultra::rig
