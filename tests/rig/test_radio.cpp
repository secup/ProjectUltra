// The radio through Hamlib (docs/design/rig.md): its dummy radio, and its network model against a
// rigctld that answers, is slow, is silent and dies. No test opens a serial port.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "audio/ptt.hpp"
#include "audio/ptt_line.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "rig/dummy_radio.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
#include "rig/radio.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

ULTRA_TEST(everyRadioOfHamlibIsListedWithHowItIsReached) {
    const auto& models = radioModels();
    CHECK(models.size() > 200);
    CHECK(std::ranges::none_of(models, [](const RadioModel& model) { return model.name.empty(); }));
    const RadioModel* dummy = findRadioModel(dummyRadio());
    const RadioModel* net = findRadioModel(kRigctld);
    CHECK(dummy != nullptr);
    CHECK(net != nullptr && net->port == RadioPort::Network && net->status == "Stable");
    CHECK(std::ranges::any_of(models,
                              [](const RadioModel& m) { return m.port == RadioPort::Serial; }));
    CHECK(findRadioModel(-5) == nullptr);
    // Hamlib answers for a radio it cannot ask: that has to be known from the list.
    CHECK(dummy != nullptr && dummy->tells_ptt && net != nullptr && net->tells_ptt);
    const auto mute = std::ranges::count_if(
        models, [](const RadioModel& m) { return m.keys_by_cat && !m.tells_ptt; });
    std::printf("  %d radios are keyed by CAT and cannot be asked\n", static_cast<int>(mute));
    CHECK(mute > 0);
}

ULTRA_TEST(settingsThatCannotWorkAreRefusedInPlainWords) {
    const auto& models = radioModels();
    const auto serial = std::ranges::find_if(
        models, [](const RadioModel& m) { return m.port == RadioPort::Serial && m.keys_by_cat; });
    const auto deaf = std::ranges::find_if(
        models, [](const RadioModel& m) { return m.port == RadioPort::Serial && !m.keys_by_cat; });
    CHECK(serial != models.end() && deaf != models.end());
    const Opened unknown({.model = -5});
    CHECK(!unknown && unknown.error.find("does not know") != std::string::npos);
    const Opened portless({.model = serial->number});
    CHECK(!portless && portless.error.find("no serial port") != std::string::npos);
    const Opened mute({.model = deaf->number, .port = "no-such-port"});
    CHECK(!mute && mute.error.find("cannot key") != std::string::npos);
    const Opened lineless({.model = kRigctld, .keying = RadioKeying::Rts});
    CHECK(!lineless && lineless.error.find("no serial port") != std::string::npos);
}

// UDP tells nobody whether anything listens: such a radio is listed with why it cannot be used.
ULTRA_TEST(aRadioReachedByUdpIsRefusedWithItsReason) {
    for (const int number : {23004, 25014}) {
        const RadioModel* model = findRadioModel(number);
        CHECK(model != nullptr);
        if (model == nullptr) continue;
        CHECK(model->unusable.find("UDP") != std::string::npos);
        const Opened udp({.model = number});
        CHECK(!udp && udp.error.find("UDP") != std::string::npos);
    }
    CHECK(findRadioModel(kRigctld)->unusable.empty());
}

ULTRA_TEST(theDummyRadioIsKeyedAndRead) {
    const Opened dummy({.model = dummyRadio()});
    CHECK(static_cast<bool>(dummy));
    if (!dummy) return;
    CHECK(dummy.radio().state().connected && dummy.radio().state().frequency_hz.has_value());
    CHECK(dummy.keying().set(true) && dummy.keying().set(false));
}

ULTRA_TEST(aDummyRadioIsTuned) {
    Opened dummy({.model = kTunedDummyRadio, .keying = RadioKeying::Elsewhere});
    CHECK(static_cast<bool>(dummy));
    if (!dummy) return;
    CHECK(dummy.radio().tune(14'105'000, "PKTUSB"));
    CHECK(dummy.radio().state().busy);
    for (int i = 0; i < 4; ++i)
        dummy.keying().rest();
    const RadioState now = dummy.radio().state();
    CHECK(now.frequency_hz == 14'105'000 && now.mode == "PKTUSB" && !now.busy);
    CHECK(now.error.empty() && now.age_s && *now.age_s >= 0.0 && *now.age_s < 10.0);
    CHECK(dummy.radio().tune(std::nullopt, "NOSUCHMODE"));
    dummy.keying().rest();
    CHECK(dummy.radio().state().error.find("NOSUCHMODE") != std::string::npos);
    dummy.opened.keying.reset();
    CHECK(!dummy.radio().state().connected);
}

ULTRA_TEST(aRigctldIsKeyedAndReadOverOneConnection) {
    const FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(net && rigctld.key_commands == 1);
    if (!net) return;
    CHECK(net.radio().state().frequency_hz == 7'074'000 && net.radio().state().mode == "USB");
    CHECK(net.keying().set(true) && rigctld.keyed);
    CHECK(net.keying().set(false) && !rigctld.keyed);
    CHECK(net.radio().tune(3'590'000, "LSB"));
    for (int i = 0; i < 4; ++i)
        net.keying().rest();
    CHECK(net.radio().state().frequency_hz == 3'590'000 && net.radio().state().mode == "LSB");
    CHECK(rigctld.hz == 3'590'000 && rigctld.lsb);
}

// The data input unless the operator names the microphone; the plain PTT for a far end that knows
// no other, but never against the operator's word.
ULTRA_TEST(theRadioIsKeyedOnTheInputChosen) {
    constexpr int kPlain = 1;
    constexpr int kMicrophone = 2;
    constexpr int kData = 3;
    FakeRigctld rigctld;
    const auto keyed_as = [&rigctld](RadioAudio audio, bool knows) {
        rigctld.knows_inputs = knows;
        RadioConfig config = rigctldAt(rigctld.port());
        config.audio = audio;
        const Opened net(config);
        const bool up = net && net.keying().set(true);
        const int as = rigctld.ptt;
        if (net) CHECK(net.keying().set(false) && !rigctld.keyed);
        return up ? as : 0;
    };
    CHECK(keyed_as(RadioAudio::Unset, true) == kData);
    CHECK(keyed_as(RadioAudio::Data, true) == kData);
    CHECK(keyed_as(RadioAudio::Microphone, true) == kMicrophone);
    CHECK(keyed_as(RadioAudio::Unset, false) == kPlain);
    CHECK(keyed_as(RadioAudio::Data, false) == 0);
}

ULTRA_TEST(theInputIsChosenOnlyWhereTheRadioCan) {
    const auto& models = radioModels();
    CHECK(std::ranges::count_if(models, &RadioModel::chooses_audio) > 5);
    const Opened dummy({.model = dummyRadio(), .audio = RadioAudio::Data});
    CHECK(!dummy && dummy.error.find("audio input") != std::string::npos);
    const Opened lines(
        {.model = kRigctld, .keying = RadioKeying::Elsewhere, .audio = RadioAudio::Data});
    CHECK(!lines && lines.error.find("CAT does not key") != std::string::npos);
}

// One slower than a connection first waits for: the release still gets through, by more patience.
ULTRA_TEST(aSlowFarEndIsReleasedOverANewConnection) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.dies_at_key = true;
    CHECK(!net.keying().set(true) && rigctld.keyed);
    rigctld.dies_at_key = false;
    rigctld.delay_ms = 300;
    bool released = false;
    for (int turn = 0; !released && turn < 20; ++turn)
        released = net.keying().set(false);
    CHECK(released && !rigctld.keyed);
}

ULTRA_TEST(aRefusedKeyUpIsReportedAndTheConnectionKept) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.refuses_key = true;
    CHECK(!net.keying().set(true));
    CHECK(net.radio().state().connected && !net.radio().state().error.empty());
    CHECK(net.keying().set(false));
}

// Through PttLine: a rigctld that dies while the radio is keyed. The fault stands until a release
// has got through to the one started after it.
ULTRA_ISOLATED_TEST(aReleaseIsRetriedUntilTheRigctldIsBack) {
    auto rigctld = std::make_unique<FakeRigctld>();
    const std::uint16_t port = rigctld->port();
    Opened net(rigctldAt(port), RadioUse::Station);
    CHECK(static_cast<bool>(net));
    if (!net) return;
    Line radio(std::move(net.opened.keying));
    ++radio.edges;
    CHECK(until([&] { return radio.line.keyed(); }) && rigctld->keyed);
    rigctld.reset();
    ++radio.edges;
    CHECK(until([&] { return radio.line.fault() == audio::PttFault::ReleaseFailed; }));
    CHECK(!net.radio().state().connected && !net.radio().state().error.empty());
    rigctld = std::make_unique<FakeRigctld>(port);
    rigctld->keyed = true;
    CHECK(until([&] { return radio.line.fault() == audio::PttFault::CommandFailed; }));
    CHECK(!rigctld->keyed && radio.line.close());
}

ULTRA_TEST(theRadioIsAskedOnlyWhenTheStationLeavesIt) {
    FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()), RadioUse::Station);
    CHECK(static_cast<bool>(net));
    if (!net) return;
    const int at_first = rigctld.reads;
    const Line radio(std::move(net.opened.keying));
    const auto quiet_for = [&](int ms) {
        const int before = rigctld.reads;
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        return rigctld.reads == before;
    };
    CHECK(quiet_for(1'200) && rigctld.reads == at_first);
    CHECK(!net.radio().refresh() && !net.radio().tune(7'000'000, ""));
    // Idle, the display follows the dial, with callers answered at once or not.
    std::int64_t dial = 7'050'000;
    for (const RadioUse use : {RadioUse::Soon, RadioUse::Free}) {
        net.use = use;
        rigctld.hz = ++dial;
        CHECK(until([&] { return net.radio().state().frequency_hz == dial; }));
        CHECK(net.radio().state().live);
    }
    // A call is about to be made: once told so, nothing starts for a second.
    CHECK(until([&] { return net.radio().readyToCall(); }));
    CHECK(quiet_for(700));
    CHECK(rigctld.key_commands == 2);  // the releases of the opening and of the line's start
}

// Whatever keys it: a line held up, its own menu, a stuck relay.
ULTRA_TEST(aRadioThatTransmitsThoughReleasedRaisesTheAlarm) {
    FakeRigctld rigctld;
    rigctld.stuck = true;
    const Opened net(rigctldAt(rigctld.port()), RadioUse::Soon);
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().state().alarm == kStuckOnAir);
    const auto read = [&net] {
        CHECK(net.radio().refresh());
        while (net.radio().state().busy)
            net.keying().rest();
    };
    rigctld.stuck = false;
    read();
    CHECK(net.radio().state().alarm.empty());
    rigctld.stuck = true;
    read();
    read();  // two answers a moment apart are one: a VOX radio's hang, or a relay that falls late
    CHECK(net.radio().state().alarm.empty() && !net.radio().state().receives);
    std::this_thread::sleep_for(kSettles);
    read();
    CHECK(net.radio().state().alarm == kStuckOnAir);
}

// What it said before it was keyed says nothing of after.
ULTRA_TEST(aRadioReceivesOnceItSaysSoTwiceAfterItsRelease) {
    for (const RadioKeying keying : {RadioKeying::Cat, RadioKeying::Elsewhere}) {
        FakeRigctld rigctld;
        const Opened net(rigctldAt(rigctld.port(), keying));
        CHECK(net && net.radio().state().receives);
        if (!net) return;
        const auto look = [&net] {
            std::this_thread::sleep_for(kSettles);
            CHECK(net.radio().refresh());
            finishWish(net);
            return net.radio().state().receives;
        };
        CHECK(net.keying().set(true) && !net.radio().state().receives);
        CHECK(net.keying().set(false) && !net.radio().state().receives);
        CHECK(!look() && look());
        rigctld.stuck = true;
        CHECK(!look());
        rigctld.stuck = false;
        CHECK(!look() && look());
    }
}

// Beside VOX, or a key line on another port, CAT only asks, and its loss is not the keying's.
ULTRA_TEST(aRadioKeyedElsewhereIsOnlyRead) {
    auto rigctld = std::make_unique<FakeRigctld>();
    const Opened net(rigctldAt(rigctld->port(), RadioKeying::Elsewhere), RadioUse::Soon);
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().state().frequency_hz == 7'074'000);
    CHECK(net.keying().set(true) && net.keying().set(false) && rigctld->key_commands == 0);
    rigctld.reset();
    CHECK(net.radio().refresh());
    net.keying().rest();
    CHECK(!net.radio().state().connected && !net.radio().state().error.empty());
    CHECK(net.keying().set(true) && net.keying().set(false));
}

}  // namespace ultra::rig
