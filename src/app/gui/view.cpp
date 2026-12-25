#include "app/gui/view.hpp"

#include <algorithm>
#include <array>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/gui/alerts_panel.hpp"
#include "app/gui/callers_panel.hpp"
#include "app/gui/choices.hpp"
#include "app/gui/first_start.hpp"
#include "app/gui/monitor_header.hpp"
#include "app/gui/style.hpp"
#include "app/gui/title.hpp"
#include "app/gui/transfer_panel.hpp"
#include "app/radio.hpp"
#include "app/tuning.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

ImVec4 backOf(StationState state) {
    switch (state) {
        case StationState::Transmitting:
            return {0.74F, 0.13F, 0.11F, 1.0F};
        case StationState::InContact:
            return {0.12F, 0.38F, 0.22F, 1.0F};
        case StationState::Connecting:
        case StationState::Testing:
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

void tuning(const Tuning& off) {
    reading("Frequency Offset", tuningText(off), off.retune ? &colour::kWaiting : nullptr);
    ImGui::SetItemTooltip("Corrected automatically below %.0f Hz; retune one radio from %.0f Hz.",
                          sync::kMaxChirpCfoHz, kRetuneFromHz);
}

// The log with a message open and four entries over it.
float logRoom() {
    return em(16.5F);
}
// The signal's six readings with one on two lines.
constexpr float kReadings = 13.2F;
constexpr float kReadingNames = 8.9F;
constexpr float kReadingsWidth = 29.7F;  // the longest, the slowest mode's, on one line
// The log's title and its first entry: it gives way to the readings down to this.
constexpr float kLogLeast = 7.5F;
// What the pictures leave under them however far they are dragged down.
constexpr float kUnderPictures = 18.0F;

// The call and what to send, in full.
constexpr float kColumn = 27.0F;

constexpr ImVec4 kMonitorBack{0.08F, 0.33F, 0.36F, 1.0F};

}  // namespace

View::View(Desk& desk, DeviceLister devices) : desk_(desk), settings_(std::move(devices)) {
    // Without a callsign the window itself offers what to do first.
    const OperatorSettings& settings = desk_.station().settings();
    if (!settings.callsign.empty() && (settings.capture.empty() || settings.playback.empty()))
        openSettings(SettingsPage::Audio);
}

void View::draw(SDL_Renderer* renderer) {
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->WorkPos);
    ImGui::SetNextWindowSize(view->WorkSize);
    constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                        ImGuiWindowFlags_NoSavedSettings |
                                        ImGuiWindowFlags_NoBringToFrontOnFocus;
    if (ImGui::Begin("station", nullptr, kFlags)) {
        drawAlerts(desk_);
        warnings();
        header();
        drawCallers(desk_);
        heardAudio(renderer);
        if (desk_.inMonitor())
            monitor_.draw(desk_);
        else if (desk_.station().settings().callsign.empty())
            firstStart();
        else
            body();
        if (desk_.takeSoundWanted()) openSettings(SettingsPage::Audio);
        settings_.draw(desk_);
    }
    ImGui::End();
}

void View::firstStart() {
    if (const std::optional<SettingsPage> page = drawFirstStart(desk_)) openSettings(*page);
}

// The station's part, under the pictures.
void View::body() {
    const float left = std::min(em(21.0F), ImGui::GetContentRegionAvail().x * 0.45F);
    ImGui::BeginChild("left", {left, 0.0F}, 0, ImGuiWindowFlags_NoBackground);
    call();
    compose();
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("right", {0.0F, 0.0F}, 0, ImGuiWindowFlags_NoBackground);
    const float room = ImGui::GetContentRegionAvail().y;
    const float below =
        std::min(room - em(kLogLeast) - ImGui::GetStyle().ItemSpacing.y, em(kReadings));
    if (beginPanel("log", room - below - ImGui::GetStyle().ItemSpacing.y)) log_.draw(desk_);
    ImGui::EndChild();
    signal();
    ImGui::SameLine();
    happened();
    ImGui::EndChild();
}

void View::warnings() {
    if (desk_.inMonitor()) drawMonitorWarnings(desk_.monitoring());
    const StationSnapshot& now = desk_.station().snapshot();
    const std::string& fault = now.fault;
    // The alert over it says that one already.
    if (!fault.empty() && !(now.may_transmit && fault == kNoRelease))
        strip("fault", "Station stopped. " + sentence(fault), colour::kFaultBack, false);
    if (desk_.closing() && now.power != Power::Off)
        strip("closing", "Closing after the last transmission. Close the window again to stop now.",
              colour::kRefusalBack, false);
    if (const std::string trouble = desk_.radioTrouble();
        !trouble.empty() && strip("radio", sentence(trouble), colour::kRefusalBack, true))
        desk_.dismissTrouble();
    if (!desk_.refusal().empty() &&
        strip("refusal", sentence(desk_.refusal()), colour::kRefusalBack, true))
        desk_.dismiss();
}

void View::header() {
    const Headline headline = headlineOf(desk_.station().snapshot());
    const bool monitors = desk_.inMonitor();
    ImGui::PushStyleColor(ImGuiCol_ChildBg, monitors ? kMonitorBack : backOf(headline.state));
    // As high in every state: what is under it must not move.
    const ImGuiStyle& style = ImGui::GetStyle();
    if (beginPanel("state", 2.0F * (ImGui::GetFrameHeight() + style.WindowPadding.y) +
                                style.ItemSpacing.y)) {
        const float controls_at = rightEdge() - em(25.0F);
        const bool dial = DialPanel::shown(desk_);
        const float dial_at = controls_at - (dial ? em(kDialWidth) : 0.0F);
        drawModeSwitch(desk_);
        ImGui::SameLine(0.0F, em(1.0F));
        drawTitle(monitors ? monitorTitle(desk_.monitoring())
                           : Title{.text = headline.text, .detail = headline.detail},
                  dial_at - ImGui::GetCursorPosX() - em(1.0F));
        if (dial) {
            ImGui::SameLine(dial_at);
            dial_.draw(desk_);
        }
        ImGui::SameLine(controls_at);
        if (!monitors)
            controls();
        else if (drawMonitorControls(desk_))
            openSettings(SettingsPage::Monitor);
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

// The pictures have what the log and the readings leave, or what the operator dragged them to;
// hidden, their title's height.
void View::heardAudio(SDL_Renderer* renderer) {
    const ImGuiStyle& style = ImGui::GetStyle();
    const float gap = style.ItemSpacing.y;
    const float room = ImGui::GetContentRegionAvail().y;
    const float least = em(8.0F);
    // Off, there is nothing to hear: they leave a low window to the warning and what is under it.
    const StationSnapshot& now = desk_.station().snapshot();
    if (now.may_transmit && now.power == Power::Off && room - least - gap < em(kColumn)) return;
    const float most = std::max(least, room - em(kUnderPictures) - 2.0F * gap);
    const float usual = room - logRoom() - em(kReadings) - 2.0F * gap;
    const float height = std::clamp(heard_em_ ? em(*heard_em_) : usual, least, most);
    ImGui::PushStyleVarY(ImGuiStyleVar_WindowPadding, style.WindowPadding.y / 2.0F);
    if (beginPanel("heard", heard_.shown() ? height : 0.0F)) heard_.draw(desk_, renderer);
    ImGui::EndChild();
    ImGui::PopStyleVar();
    if (heard_.shown()) heardEdge(height);
}

// The gap under the pictures: dragged, it moves; clicked twice, it goes back.
void View::heardEdge(float height) {
    const float gap = ImGui::GetStyle().ItemSpacing.y;
    const ImVec2 under = ImGui::GetCursorPos();
    ImGui::SetCursorPosY(under.y - gap);
    ImGui::InvisibleButton("heard edge", {-1.0F, gap});
    const bool held = ImGui::IsItemActive();
    const float moved = ImGui::GetIO().MouseDelta.y;
    if (held && moved != 0.0F) heard_em_ = (height + moved) / em(1.0F);
    if (held || ImGui::IsItemHovered()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) heard_em_.reset();
    }
    const ImVec2 from = ImGui::GetItemRectMin();
    const ImVec2 to = ImGui::GetItemRectMax();
    const float middle = (from.x + to.x) / 2.0F;
    ImGui::GetWindowDrawList()->AddRectFilled(
        {middle - em(1.5F), from.y + gap * 0.35F}, {middle + em(1.5F), from.y + gap * 0.65F},
        ImGui::GetColorU32(held || ImGui::IsItemHovered() ? ImGuiCol_Text : ImGuiCol_Border));
    ImGui::SetCursorPos(under);
}

void View::controls() {
    const OperatorSettings& settings = desk_.station().settings();
    const StationSnapshot& now = desk_.station().snapshot();
    const Power power = now.power;
    const bool idle = power == Power::On && now.call.phase == CallPhase::Idle && !now.call.answers;
    ImGui::BeginGroup();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(settings.callsign.empty() ? "No Callsign" : settings.callsign.c_str());
    ImGui::SameLine(em(9.0F));
    ImGui::BeginDisabled(power != Power::Off && !idle);
    Band band = settings.band;
    if (chooseBand(band, em(7.0F))) desk_.setBand(band);
    ImGui::SameLine(em(17.0F));
    if (ImGui::Button("Settings", {em(8.0F), 0.0F})) openSettings();
    ImGui::EndDisabled();
    ImGui::BeginDisabled(power == Power::Stopping || power == Power::Testing);
    session::Answering answering = desk_.station().answering();
    if (chooseAnswering(answering, em(16.0F))) desk_.setAnswering(answering);
    ImGui::SameLine(em(17.0F));
    if (power == Power::Off || power == Power::Testing) {
        if (ImGui::Button("Turn On", {em(8.0F), 0.0F})) desk_.turnOn();
    } else if (ImGui::Button("Turn Off", {em(8.0F), 0.0F})) {
        desk_.turnOff();
    }
    ImGui::EndDisabled();
    ImGui::EndGroup();
}

void View::call() {
    const StationSnapshot& now = desk_.station().snapshot();
    if (beginPanel("call", 0.0F)) {
        heading("Call");
        if (!desk_.station().settings().listen_first) {
            ImGui::SameLine();
            ImGui::TextColored(colour::kWaiting, "Channel Check Off");
            ImGui::SetItemTooltip("Calls are sent even if the channel is busy.");
        }
        ImGui::SetNextItemWidth(-1.0F);
        const bool entered = ImGui::InputTextWithHint("##to", "Callsign", &desk_.form.to,
                                                      ImGuiInputTextFlags_CharsUppercase |
                                                          ImGuiInputTextFlags_CharsNoBlank |
                                                          ImGuiInputTextFlags_EnterReturnsTrue);
        drawTransfer(desk_);
        const float half =
            (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
        const bool idle =
            now.power == Power::On && now.call.phase == CallPhase::Idle && !now.call.answers;
        if (now.call.phase == CallPhase::Calling && !now.call_waits && now.frequency &&
            now.frequency->waiting_s) {
            if (ImGui::Button("Call Anyway", {half, 0.0F})) desk_.callAnyway();
            // What it would call over: the operator decides on that.
            ImGui::SetItemTooltip("Calls now, even if the channel is busy.\n%s",
                                  channelText(now.frequency->reading).c_str());
        } else {
            ImGui::BeginDisabled(!idle);
            if (ImGui::Button("Call", {half, 0.0F}) || (entered && idle)) desk_.call();
            ImGui::EndDisabled();
        }
        ImGui::SameLine();
        const bool in_call = now.call.phase != CallPhase::Idle || now.call.answers;
        ImGui::BeginDisabled(now.power != Power::On || !in_call);
        if (ImGui::Button("Disconnect", {half, 0.0F})) desk_.hangUp();
        ImGui::EndDisabled();
        ImGui::BeginDisabled(now.power == Power::Off);
        ImGui::PushStyleColor(ImGuiCol_Button, {0.48F, 0.16F, 0.15F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.62F, 0.20F, 0.18F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.72F, 0.24F, 0.21F, 1.0F});
        if (ImGui::Button("Stop TX", {-1.0F, 0.0F})) desk_.abort();
        ImGui::SetItemTooltip("%s", now.power == Power::Stopping
                                        ? "Stops the transmission and the station immediately."
                                        : "Stops the transmission and the call immediately.");
        ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
    }
    ImGui::EndChild();
}

void View::compose() {
    // The message has what the panel's other lines leave of the column.
    const float others = 2.0F * ImGui::GetStyle().WindowPadding.y +
                         3.0F * ImGui::GetFrameHeightWithSpacing() +
                         2.0F * ImGui::GetTextLineHeightWithSpacing() + em(0.5F);
    const float text = std::clamp(ImGui::GetContentRegionAvail().y - others, em(2.5F), em(12.0F));
    if (beginPanel("compose", 0.0F)) {
        heading("Send");
        fieldLabel(ImGui::GetIO().ConfigMacOSXBehaviors ? "Message (Cmd+Enter to send)"
                                                        : "Message (Ctrl+Enter to send)");
        // Enter alone starts a new line.
        const bool queue = ImGui::InputTextMultiline(
            "##text", &desk_.form.text, {-1.0F, text},
            ImGuiInputTextFlags_WordWrap | ImGuiInputTextFlags_EnterReturnsTrue);
        if (ImGui::Button("Send", {-1.0F, 0.0F}) || queue) desk_.queueText();
        ImGui::SetNextItemWidth(-1.0F);
        ImGui::InputTextWithHint("##file", "File path or drop a file here", &desk_.form.file);
        if (ImGui::Button("Send File", {-1.0F, 0.0F})) desk_.queueFile();
    }
    ImGui::EndChild();
}

void View::signal() {
    const StationSnapshot& now = desk_.station().snapshot();
    if (beginPanel("signal", ImGui::GetContentRegionAvail().y,
                   std::max(ImGui::GetContentRegionAvail().x * 0.56F, em(kReadingsWidth)))) {
        heading("Signal");
        if (ImGui::BeginTable("readings", 2)) {
            ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed, em(kReadingNames));
            ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
            if (now.call.snr_db) reading("SNR", numberText(*now.call.snr_db, 1) + " dB");
            if (const std::optional<Tuning> off = tuningOf(now.call)) tuning(*off);
            if (now.call.rung) reading("Mode", rungText(*now.call.rung));
            if (const std::string speed = speedText(now.speed); !speed.empty())
                reading("Data Rate", speed);
            const std::string duty = numberText(now.duty * 100.0, 0) + " %";
            reading("TX Duty", now.call.duty_exceeded ? duty + ", over the limit" : duty,
                    now.call.duty_exceeded ? &colour::kBad : nullptr);
            if (now.underruns != 0)
                reading("TX Dropouts", std::to_string(now.underruns), &colour::kBad);
            if (now.power != Power::Off) reading("Audio", soundText(now));
            if (now.recording) reading("Files", recordingText(now));
            ImGui::EndTable();
        }
    }
    ImGui::EndChild();
}

void View::happened() {
    if (beginPanel("happened", ImGui::GetContentRegionAvail().y)) {
        heading("Event Log");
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
