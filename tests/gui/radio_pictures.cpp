// The radio on CAT: its dial in the header, what it says of itself, and its page of the settings
// with the test of it. The radio is a rigctld of the test's own.

#include <imgui_internal.h>
#include <string>

#include "app/cat_station.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"
#include "pictures.hpp"

namespace ultra::app::gui {

namespace {

// Text heights in pixels between two frames, where em() leaves the display's scale out.
float heights(float n) {
    return n * ImGui::GetStyle().FontSizeBase * ImGui::GetStyle().FontScaleDpi;
}

bool popupIsOpen() {
    return ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId);
}

const ImGuiWindow* windowNamed(const std::string& part) {
    for (const ImGuiWindow* const window : ImGui::GetCurrentContext()->Windows)
        if (window->Active && std::string(window->Name).find(part) != std::string::npos)
            return window;
    return nullptr;
}

class Shown {
   public:
    Shown(Pictures& pictures, CatStation& on, Desk& desk)
        : pictures_(pictures), on_(on), desk_(desk) {}
    View& view() { return view_; }

    // Until `done` of what the station shows; the radio keeps real time, and the card runs.
    template <typename Done>
    void wait(Done done) {
        CHECK(within(20.0, [&] {
            on_.period();
            desk_.update();
            return done(desk_.station().snapshot());
        }));
    }
    void click(const ImVec2& at) {
        ImGuiIO& io = ImGui::GetIO();
        io.AddMousePosEvent(at.x, at.y);
        pictures_.settle(view_);
        for (const bool down : {true, false}) {
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
            pictures_.settle(view_);
        }
    }
    // Clicks down the settings' page at `x` text heights, from `y` on, until a list or question
    // opens over the `open` there are.
    void clickDown(float x, float y, int open) {
        const ImGuiWindow* const settings = ImGui::FindWindowByName("Settings");
        CHECK(settings != nullptr);
        if (settings == nullptr) return;
        const ImVec2 at = settings->Pos;
        const ImGuiContext& all = *ImGui::GetCurrentContext();
        constexpr int kSteps = 24;
        for (int k = 0; k < kSteps && all.OpenPopupStack.Size <= open; ++k)
            click({at.x + heights(x), at.y + heights(y + 0.5F * static_cast<float>(k))});
        CHECK(all.OpenPopupStack.Size > open);
    }
    void press(ImGuiKey key) {
        for (const bool down : {true, false}) {
            ImGui::GetIO().AddKeyEvent(key, down);
            pictures_.settle(view_);
        }
    }
    void type(const char* text) {
        ImGui::GetIO().AddInputCharactersUTF8(text);
        pictures_.settle(view_);
    }
    void take(const std::string& name) { pictures_.take(view_, name); }

   private:
    Pictures& pictures_;
    CatStation& on_;
    Desk& desk_;
    View view_{desk_, twoCards};
};

bool isOn(const StationSnapshot& now) {
    return now.power == Power::On;
}

void theDial(Pictures& pictures) {
    CatStation on;
    on.rigctld.hz = 7'102'000;
    on.rigctld.delay_ms = 50;
    Desk desk(on.station, {});
    Shown window(pictures, on, desk);
    desk.turnOn();
    window.take("80-connecting");
    window.wait(isOn);
    window.take("81-dial");
    on.rigctld.delay_ms = 0;
    // The dial takes a click: a frequency is typed over the one there.
    const ImGuiWindow* const header = windowNamed("/state_");
    CHECK(header != nullptr);
    if (header == nullptr) return;
    window.click({header->Pos.x + header->Size.x - heights(33.0F), header->Pos.y + heights(1.8F)});
    CHECK(popupIsOpen());
    window.type("14.105");
    window.take("82-tuning");
    window.press(ImGuiKey_Enter);
    CHECK(!popupIsOpen());
    window.wait([](const StationSnapshot& now) { return now.radio->frequency_hz == 14'105'000; });
    CHECK(on.rigctld.hz == 14'105'000);
    on.rigctld.lsb = true;
    window.wait([](const StationSnapshot& now) { return now.radio->mode == "LSB"; });
    window.take("83-wrong-sideband");
    on.rigctld.lsb = false;
    on.rigctld.delay_ms = 150;
    on.period();  // the station has taken the word of the new mode
    desk.tune(7'102'000, "");
    desk.form.to = "W1AW";
    desk.call();
    CHECK(on.station.snapshot().waits_for_radio);
    window.take("84-call-waits-for-radio");
    desk.hangUp();
    on.rigctld.delay_ms = 0;
    on.rigctld.silent = true;
    window.wait(
        [](const StationSnapshot& now) { return !now.radio->live && !now.radio->error.empty(); });
    window.take("85-radio-silent");
}

// The station's radio is one on CAT from here on: keyed by its VOX, as the simulated air has it,
// and asked by CAT.
void putOnCat(SimulatedStations& on, const rig::FakeRigctld& rigctld) {
    OperatorSettings settings = keyedBy(rigctld);
    settings.ptt.kind = audio::PttKind::Vox;
    std::string error;
    CHECK(on.a.configure(settings, error));
    CHECK(within(20.0, [&on] {
        (void)on.runUntil(0.05, [] { return true; });
        const StationSnapshot& now = on.a.snapshot();
        return now.power == Power::On && now.radio && now.radio->frequency_hz;
    }));
}

void theCallWithTheDial(Pictures& pictures) {
    const rig::FakeRigctld rigctld;
    SimulatedStations on;
    putOnCat(on, rigctld);
    Desk desk(on.a, {});
    View view(desk, twoCards);
    desk.form.to = "W1AW";
    desk.form.text = "Good morning from the coast. The band opened about an hour ago.";
    desk.queueText();
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(24'000), error));
    desk.call();
    const auto in_contact = [&on] {
        return headlineOf(on.a.snapshot(), on.a.answering()).state == StationState::InContact;
    };
    CHECK(watch(on, desk, 90.0, in_contact));
    CHECK(!watch(on, desk, 12.0, [] { return false; }));
    CHECK(watch(on, desk, 90.0, in_contact));
    pictures.take(view, "88-in-a-call-with-the-dial");
}

void theRadioThatTransmits(Pictures& pictures) {
    CatStation on;
    on.rigctld.stuck = true;
    Desk desk(on.station, {});
    Shown window(pictures, on, desk);
    desk.turnOn();
    window.wait([](const StationSnapshot& now) { return !now.alarm.empty(); });
    window.take("86-radio-says-it-transmits");
    desk.turnOff();
    window.wait([](const StationSnapshot& now) { return now.power == Power::Off; });
    window.take("87-and-the-station-is-off");
    desk.radioIsReleased();
}

// Presses the page's Test and its question's Transmit, and waits for what comes of it.
RadioTestVerdict testedAs(Shown& window, const StationController& station) {
    window.clickDown(33.5F, 5.0F, 1);
    const ImGuiWindow* const question = windowNamed("Test the radio?");
    CHECK(question != nullptr);
    if (question == nullptr) return RadioTestVerdict::Failed;
    window.click(
        {question->Pos.x + heights(4.0F), question->Pos.y + question->Size.y - heights(1.8F)});
    window.wait([](const StationSnapshot& now) { return now.power == Power::Off; });
    CHECK(station.testResult().has_value());
    return station.testResult() ? station.testResult()->verdict : RadioTestVerdict::Failed;
}

void theTest(Pictures& pictures) {
    CatStation on;
    Desk desk(on.station, {});
    Shown window(pictures, on, desk);
    window.view().openSettings(SettingsPage::Radio);
    pictures.settle(window.view());
    // The button beside what keys the radio.
    window.clickDown(33.5F, 5.0F, 1);
    window.take("90-test-asks");
    CHECK(on.rigctld.key_commands == 0);
    window.press(ImGuiKey_Escape);
    CHECK(on.station.snapshot().power == Power::Off && on.rigctld.key_commands == 0);
    CHECK(testedAs(window, on.station) == RadioTestVerdict::Passed);
    window.take("91-test-passed");
    on.rigctld.muted = true;
    CHECK(testedAs(window, on.station) == RadioTestVerdict::Unsure);
    window.take("93-radio-did-not-transmit");
    // The list of radios, found by a part of the name; it is under what the test said.
    window.clickDown(20.0F, 10.5F, 1);
    window.type("ft 89");
    window.take("92-radio-found");
    for (int k = 0; k < 3 && popupIsOpen(); ++k)
        window.press(ImGuiKey_Escape);
    CHECK(!popupIsOpen());
}

}  // namespace

void theRadio(Pictures& pictures) {
    theDial(pictures);
    theCallWithTheDial(pictures);
    theRadioThatTransmits(pictures);
    theTest(pictures);
}

}  // namespace ultra::app::gui
