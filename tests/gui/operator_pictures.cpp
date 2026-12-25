// The window where the station needs its operator: a caller to answer, a radio to key or unkey.

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "app/cat_station.hpp"
#include "app/listening_station.hpp"
#include "app/scratch.hpp"
#include "pictures.hpp"

namespace ultra::app::gui {

namespace {

// A station that asks its operator, as another calls it.
void theAsked(Pictures& pictures) {
    SimulatedStations on;
    Desk desk(on.b, {});
    View view(desk, twoCards);
    desk.setAnswering(session::Answering::Ask);
    std::string error;
    CHECK(on.a.sendText("W1AW", "Are you there?", error) && on.a.call("W1AW", error));
    CHECK(watch(on, desk, 60.0, [&on] { return !on.b.callers().empty(); }));
    pictures.take(view, "40-asked-to-answer");
    desk.accept("VE2ABC");
    pictures.take(view, "41-accepted");
    CHECK(watch(on, desk, 60.0,
                [&on] { return on.b.snapshot().call.answers && !on.b.snapshot().transmitting; }));
    pictures.take(view, "42-answering");
    CHECK(watch(on, desk, 120.0, [&on] { return !on.b.log().entries().empty(); }));
}

// Stopped in the middle of a file: on the air no more, its ID owed, answering nobody.
void theStopped(Pictures& pictures) {
    SimulatedStations on;
    Desk desk(on.a, {});
    View view(desk, twoCards);
    std::string error;
    desk.form.to = "W1AW";
    CHECK(on.a.sendFile("W1AW", "long.bin", incompressible(20'000), error));
    desk.call();
    CHECK(watch(on, desk, 100.0, [&on] {
        return on.a.snapshot().call.phase == CallPhase::Connected && on.a.snapshot().transmitting;
    }));
    desk.abort();
    CHECK(watch(on, desk, 5.0, [&on] { return on.a.snapshot().ident_owed; }));
    pictures.take(view, "55-stopped");
}

// A station that listens first: what it hears at rest, and a call it holds back.
void theListener(Pictures& pictures) {
    ListeningStation on;
    Desk desk(on.station, {});
    View view(desk, twoCards);
    const auto hear = [&on, &desk](double seconds) {
        on.hear(seconds, [&desk] {
            desk.update();
            return false;
        });
    };
    hear(3.0);
    pictures.take(view, "56-nothing-heard");
    on.air = ListeningStation::Air::Carrier;
    hear(5.0);
    desk.form.to = "W1AW";
    desk.call();
    hear(8.0);
    CHECK(!on.station.snapshot().transmitting && on.station.snapshot().frequency);
    pictures.take(view, "57-waits-for-the-frequency");
    desk.callAnyway();
    const StationSnapshot& now = on.station.snapshot();
    CHECK(on.hear(1.0, [&now] { return now.transmitting; }));
    on.air = ListeningStation::Air::Quiet;
    CHECK(on.hear(30.0, [&now] { return !now.transmitting; }));
    // Stopped, and another station called at once: the first may still answer.
    desk.abort();
    hear(0.5);
    desk.form.to = "K1ABC";
    desk.call();
    hear(2.0);
    CHECK(now.call_waits.has_value());
    pictures.take(view, "52-closing-previous-call");
}

// The same with a radio on CAT: its dial and the wait share the header. Then all that a stop and a
// radio that sticks leave to the operator at once.
void theListenerOnCat(Pictures& pictures) {
    rig::FakeRigctld rigctld;
    ListeningStation on(keyedBy(rigctld));
    Desk desk(on.station, {});
    View view(desk, twoCards);
    const StationSnapshot& now = on.station.snapshot();
    on.air = ListeningStation::Air::Carrier;
    const auto hear = [&on, &desk](double seconds, auto done) {
        return on.hear(seconds, [&] {
            desk.update();
            return done();
        });
    };
    (void)hear(5.0, [] { return false; });
    desk.form.to = "W1AW";
    desk.call();
    CHECK(within(5.0, [&] {
        desk.update();
        return !now.waits_for_radio;
    }));
    CHECK(hear(20.0, [&now] { return now.frequency && now.frequency->waiting_s >= 8.0; }));
    pictures.take(view, "58-waits-with-the-dial");
    desk.callAnyway();
    CHECK(hear(1.0, [&now] { return now.transmitting; }));
    (void)hear(3.0, [] { return false; });
    desk.abort();
    CHECK(hear(5.0, [&now] { return now.ident_owed && !now.transmitting; }));
    rigctld.stuck = true;
    CHECK(within(20.0, [&] {
        (void)hear(0.05, [] { return false; });
        return !now.alarm.empty();
    }));
    pictures.take(view, "59-all-that-needs-the-operator");
}

// A transmit switch that keys and then answers nothing.
class StuckSwitch final : public audio::PttSwitch {
   public:
    bool set(bool keyed) override {
        const bool answers = !keyed_;
        keyed_ = keyed_ || keyed;
        return answers;
    }

   private:
    bool keyed_ = false;
};

void theStuckRadio(Pictures& pictures) {
    SimulatedComputer computer(1);
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "/dev/cu.usbserial-10"};
    Machine machine = computer.machine();
    machine.open_ptt = [](const audio::PttConfig&, std::string&) {
        return std::unique_ptr<audio::PttSwitch>(std::make_unique<StuckSwitch>());
    };
    StationController station(settings, std::move(machine));
    Desk desk(station, {});
    View view(desk, twoCards);
    desk.turnOn();
    desk.form.to = "W1AW";
    desk.call();
    const std::vector<float> quiet(480, 0.0F);
    std::vector<float> played(480);
    for (int k = 0; k < 20'000 && !station.snapshot().may_transmit; ++k) {
        computer.period(quiet, played);
        desk.update();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));  // the line keeps real time
    }
    CHECK(station.snapshot().may_transmit);
    pictures.take(view, "50-unkey-by-hand");
    for (const char* text : {"one", "two"}) {
        desk.form.text = text;
        desk.queueText();
    }
    view.log().remove(desk, station.log().queued());  // asks first
    pictures.take(view, "50-unkey-over-a-dialog");
    ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, true);
    pictures.settle(view);
    ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, false);
    pictures.settle(view);
    desk.close();
    desk.close();
    CHECK(!desk.closed());
    pictures.take(view, "51-unkey-station-off");
    desk.radioIsReleased();
    CHECK(desk.closed());
}

// A recording that runs, and one whose folder is a file.
void theRecording(Pictures& pictures) {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ultra_test_gui_recording";
    std::filesystem::remove_all(folder);
    const ScratchFile file("ultra_test_gui_not_a_folder");
    file.write("a file, where the folder should be");
    for (const auto& [name, to] :
         {std::pair{"53-recording", folder}, std::pair{"54-recording-failed", file.path()}}) {
        SimulatedComputer computer(1);
        StationController station(recordingTo(to), computer.machine());
        std::string error;
        CHECK(station.start(error));
        aSecond(computer, station);
        Desk desk(station, {});
        View view(desk, twoCards);
        pictures.take(view, name);
        station.stopAtOnce();
    }
    std::filesystem::remove_all(folder);
}

}  // namespace

void theOperatorsPart(Pictures& pictures) {
    theAsked(pictures);
    theStopped(pictures);
    theListener(pictures);
    theListenerOnCat(pictures);
    theStuckRadio(pictures);
    theRecording(pictures);
}

}  // namespace ultra::app::gui
