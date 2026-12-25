// The window where the station needs its operator: a caller to answer, a radio to key or unkey.

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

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
    CHECK(watch(on, desk, 120.0, [&on] { return !on.b.log().entries().empty(); }));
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
    theStuckRadio(pictures);
    theRecording(pictures);
}

// The settings of a radio keyed by command.
void theKeying(Pictures& pictures) {
    for (const audio::PttKind kind : {audio::PttKind::SerialRts, audio::PttKind::Rigctld}) {
        SimulatedComputer computer(1);
        OperatorSettings settings = operatorOf("VE2ABC");
        settings.ptt = {.kind = kind, .port = "/dev/cu.usbserial-10"};
        settings.recording = settings.keep_open = kind == audio::PttKind::Rigctld;
        settings.recording_folder = "/data/recordings";
        StationController station(settings, computer.machine());
        Desk desk(station, {});
        View view(desk, twoCards);
        view.openSettings();
        pictures.take(view, std::string("52-settings-") + keyingName(kind));
    }
}

}  // namespace ultra::app::gui
