#include "app/gui/view.hpp"

#include <algorithm>
#include <array>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <string>
#include <utility>
#include <vector>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::array<const char*, 2> kBandNames{"2.8 kHz", "500 Hz"};  // kBands' order

ImVec4 backOf(StationState state) {
    switch (state) {
        case StationState::Transmitting:
            return {0.74F, 0.13F, 0.11F, 1.0F};
        case StationState::InContact:
            return {0.12F, 0.38F, 0.22F, 1.0F};
        case StationState::Calling:
        case StationState::Stopping:
            return {0.45F, 0.32F, 0.08F, 1.0F};
        case StationState::Listening:
            return {0.15F, 0.28F, 0.42F, 1.0F};
        case StationState::Off:
            break;
    }
    return {0.27F, 0.29F, 0.33F, 1.0F};
}

void reading(const char* name, const std::string& value, const ImVec4* colour = nullptr) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    quietText(name);
    ImGui::TableNextColumn();
    if (colour != nullptr) ImGui::PushStyleColor(ImGuiCol_Text, *colour);
    ImGui::PushTextWrapPos(0.0F);
    ImGui::TextUnformatted(value.c_str());
    ImGui::PopTextWrapPos();
    if (colour != nullptr) ImGui::PopStyleColor();
}

bool beginPanel(const char* id, float height, float width = 0.0F) {
    return ImGui::BeginChild(id, {width, height},
                             ImGuiChildFlags_AlwaysUseWindowPadding |
                                 (height == 0.0F ? ImGuiChildFlags_AutoResizeY : 0));
}

}  // namespace

View::View(Desk& desk, DeviceLister devices) : desk_(desk), settings_(std::move(devices)) {
    if (desk_.station().settings().callsign.empty()) openSettings();
}

void View::draw(SDL_Renderer* renderer) {
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->WorkPos);
    ImGui::SetNextWindowSize(view->WorkSize);
    constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                        ImGuiWindowFlags_NoSavedSettings |
                                        ImGuiWindowFlags_NoBringToFrontOnFocus;
    if (ImGui::Begin("station", nullptr, kFlags)) {
        warnings();
        header();
        heard(renderer);
        const float left = std::min(em(21.0F), ImGui::GetContentRegionAvail().x * 0.45F);
        ImGui::BeginChild("left", {left, 0.0F}, 0, ImGuiWindowFlags_NoBackground);
        call();
        compose();
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("right", {0.0F, 0.0F}, 0, ImGuiWindowFlags_NoBackground);
        const float below =
            std::clamp(ImGui::GetContentRegionAvail().y * 0.35F, em(7.0F), em(11.5F));
        if (beginPanel("log", ImGui::GetContentRegionAvail().y - below))
            log_.draw(desk_.station().log());
        ImGui::EndChild();
        signal();
        ImGui::SameLine();
        happened();
        ImGui::EndChild();
        settings_.draw(desk_);
    }
    ImGui::End();
}

void View::warnings() {
    const std::string& fault = desk_.station().snapshot().fault;
    if (!fault.empty())
        strip("fault", sentence("the station stopped: " + fault), colour::kFaultBack, false);
    if (desk_.closing())
        strip("closing",
              "Closing once the station's last transmission is out. Close the window again to "
              "stop at once.",
              colour::kRefusalBack, false);
    if (!desk_.refusal().empty() &&
        strip("refusal", sentence(desk_.refusal()), colour::kRefusalBack, true))
        desk_.dismiss();
}

void View::header() {
    const Headline headline =
        headlineOf(desk_.station().snapshot(), desk_.station().settings().take_calls);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, backOf(headline.state));
    if (beginPanel("state", 0.0F)) {
        const float controls_at = rightEdge() - em(25.0F);
        ImGui::BeginGroup();
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.9F);
        ImGui::PushTextWrapPos(controls_at - em(1.0F));
        ImGui::TextUnformatted(headline.text.c_str());
        ImGui::PopTextWrapPos();
        ImGui::PopFont();
        // Kept when empty: the header's height must not move with the state.
        ImGui::TextUnformatted(headline.detail.empty() ? " " : headline.detail.c_str());
        ImGui::EndGroup();
        ImGui::SameLine(controls_at);
        controls();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

// The picture's share of the window; hidden, its title's height.
void View::heard(SDL_Renderer* renderer) {
    const float height = std::clamp(ImGui::GetContentRegionAvail().y * 0.30F, em(9.0F), em(20.0F));
    if (beginPanel("heard", waterfall_.shown() ? height : 0.0F)) waterfall_.draw(desk_, renderer);
    ImGui::EndChild();
}

void View::controls() {
    const OperatorSettings& settings = desk_.station().settings();
    const Power power = desk_.station().snapshot().power;
    ImGui::BeginGroup();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(settings.callsign.empty() ? "No callsign" : settings.callsign.c_str());
    ImGui::SameLine(em(9.0F));
    ImGui::BeginDisabled(power != Power::Off);
    ImGui::SetNextItemWidth(em(7.0F));
    if (ImGui::BeginCombo("##band", kBandNames.at(indexOf(settings.band)))) {
        for (const Band band : kBands)
            if (ImGui::Selectable(kBandNames.at(indexOf(band)), band == settings.band))
                desk_.setBand(band);
        ImGui::EndCombo();
    }
    ImGui::SameLine(em(17.0F));
    if (ImGui::Button("Settings", {em(8.0F), 0.0F})) openSettings();
    ImGui::EndDisabled();
    bool takes_calls = settings.take_calls;
    ImGui::BeginDisabled(power == Power::Stopping);
    if (ImGui::Checkbox("Answer calls", &takes_calls)) desk_.setTakeCalls(takes_calls);
    ImGui::SameLine(em(17.0F));
    if (power == Power::Off) {
        if (ImGui::Button("Turn on", {em(8.0F), 0.0F})) desk_.turnOn();
    } else if (ImGui::Button("Turn off", {em(8.0F), 0.0F})) {
        desk_.turnOff();
    }
    ImGui::EndDisabled();
    ImGui::EndGroup();
}

void View::call() {
    const StationSnapshot& now = desk_.station().snapshot();
    if (beginPanel("call", 0.0F)) {
        heading("Call");
        fieldLabel("Station");
        const bool entered =
            ImGui::InputText("##to", &desk_.form.to,
                             ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank |
                                 ImGuiInputTextFlags_EnterReturnsTrue);
        const std::size_t queued = desk_.queuedForCall();
        if (queued != 0)
            quietText(std::to_string(queued) + (queued == 1 ? " item goes" : " items go") +
                      " with the next call");
        const float half =
            (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
        const bool idle = now.power == Power::On && now.call.phase == CallPhase::Idle;
        ImGui::BeginDisabled(!idle);
        if (ImGui::Button("Call", {half, 0.0F}) || (entered && idle)) desk_.call();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(now.power != Power::On || now.call.phase == CallPhase::Idle);
        if (ImGui::Button("Hang up", {half, 0.0F})) desk_.hangUp();
        ImGui::EndDisabled();
        ImGui::BeginDisabled(now.power == Power::Off);
        ImGui::PushStyleColor(ImGuiCol_Button, {0.48F, 0.16F, 0.15F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.62F, 0.20F, 0.18F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.72F, 0.24F, 0.21F, 1.0F});
        if (ImGui::Button("Stop at once", {-1.0F, 0.0F})) desk_.stopAtOnce();
        ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
    }
    ImGui::EndChild();
}

void View::compose() {
    if (beginPanel("compose", 0.0F)) {
        heading("Send");
        fieldLabel(ImGui::GetIO().ConfigMacOSXBehaviors ? "Message (Cmd+Enter queues it)"
                                                        : "Message (Ctrl+Enter queues it)");
        // Enter alone starts a new line.
        const bool queue = ImGui::InputTextMultiline(
            "##text", &desk_.form.text, {-1.0F, em(5.5F)},
            ImGuiInputTextFlags_WordWrap | ImGuiInputTextFlags_EnterReturnsTrue);
        if (ImGui::Button("Queue message", {-1.0F, 0.0F}) || queue) desk_.queueText();
        fieldLabel("File (or drop one on this window)");
        ImGui::InputText("##file", &desk_.form.file);
        if (ImGui::Button("Queue file", {-1.0F, 0.0F})) desk_.queueFile();
    }
    ImGui::EndChild();
}

void View::signal() {
    const StationSnapshot& now = desk_.station().snapshot();
    if (beginPanel("signal", ImGui::GetContentRegionAvail().y,
                   ImGui::GetContentRegionAvail().x * 0.56F)) {
        heading("Signal");
        if (ImGui::BeginTable("readings", 2)) {
            ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed, em(9.6F));
            ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
            if (now.call.snr_db) reading("SNR heard here", numberText(*now.call.snr_db, 1) + " dB");
            if (now.call.cfo_hz)
                reading("Offset heard here", numberText(*now.call.cfo_hz, 1, true) + " Hz");
            if (now.call.rung) reading("Speed", rungText(*now.call.rung));
            const std::string duty = numberText(now.duty * 100.0, 0) + " %";
            reading("Duty", now.call.duty_exceeded ? duty + ", past the radio's limit" : duty,
                    now.call.duty_exceeded ? &colour::kBad : nullptr);
            if (now.underruns != 0)
                reading("Transmissions cut", std::to_string(now.underruns), &colour::kBad);
            ImGui::EndTable();
        }
        if (now.power != Power::Off) quietText("In: " + now.capture + "\nOut: " + now.playback);
    }
    ImGui::EndChild();
}

void View::happened() {
    if (beginPanel("happened", ImGui::GetContentRegionAvail().y)) {
        heading("What happened");
        ImGui::BeginChild("lines");
        const std::vector<std::string>& notices = desk_.station().notices();
        for (const std::string& notice : notices)
            quietText(sentence(notice));
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1.0F);
        ImGui::EndChild();
    }
    ImGui::EndChild();
}

}  // namespace ultra::app::gui
