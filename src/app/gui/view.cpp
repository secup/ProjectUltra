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
#include "app/gui/style.hpp"
#include "app/gui/transfer_panel.hpp"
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
    reading("Tuning", tuningText(off), off.retune ? &colour::kWaiting : nullptr);
    ImGui::SetItemTooltip(
        "How far the other station is from your frequency.\n"
        "Plus: it is heard above yours. Minus: below.\n"
        "The modem corrects it at any size shown here.\n"
        "Past %.0f Hz one of you should still retune, by that much:\n"
        "at %.0f Hz the modem no longer finds the call.",
        kRetuneFromHz, sync::kMaxChirpCfoHz);
}

bool beginPanel(const char* id, float height, float width = 0.0F) {
    return ImGui::BeginChild(id, {width, height},
                             ImGuiChildFlags_AlwaysUseWindowPadding |
                                 (height == 0.0F ? ImGuiChildFlags_AutoResizeY : 0));
}

// The log with a message open and four entries over it.
float logRoom() {
    return em(16.5F);
}
// The signal's five readings with one on two lines.
constexpr float kReadings = 11.8F;
constexpr float kReadingsWidth = 25.5F;  // the longest, the slowest speed's, on one line
// The log's title and its first entry: it gives way to the readings down to this.
constexpr float kLogLeast = 7.5F;
// What the pictures leave under them however far they are dragged down.
constexpr float kUnderPictures = 18.0F;

// Text as large as `most` times the usual size, on no more than `lines` lines of `room`.
void fitted(const std::string& text, float most, float room, int lines) {
    const float usual = ImGui::GetStyle().FontSizeBase;
    const auto fits = [&](float size) {
        ImGui::PushFont(nullptr, size);
        const ImVec2 taken = ImGui::CalcTextSize(text.c_str(), nullptr, false, room);
        const float height = (static_cast<float>(lines) + 0.5F) * ImGui::GetFontSize();
        ImGui::PopFont();
        return taken.x <= room && taken.y <= height;
    };
    // Letters are a whole number of pixels wide: a little smaller may be no narrower.
    constexpr float kLeast = 0.5F;
    float size = usual * most;
    while (size > usual * kLeast && !fits(size))
        size -= 0.5F;
    ImGui::PushFont(nullptr, size);
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + room);
    ImGui::TextUnformatted(text.c_str());
    ImGui::PopTextWrapPos();
    ImGui::PopFont();
}

}  // namespace

View::View(Desk& desk, DeviceLister devices) : desk_(desk), settings_(std::move(devices)) {
    const OperatorSettings& settings = desk_.station().settings();
    if (settings.callsign.empty())
        openSettings();
    else if (settings.capture.empty() || settings.playback.empty())
        openSettings(SettingsPage::Sound);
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
        settings_.draw(desk_);
    }
    ImGui::End();
}

void View::warnings() {
    const std::string& fault = desk_.station().snapshot().fault;
    if (!fault.empty())
        strip("fault", sentence("the station stopped: " + fault), colour::kFaultBack, false);
    if (desk_.closing() && desk_.station().snapshot().power != Power::Off)
        strip("closing",
              "Closing once the station's last transmission is out. Close the window again to "
              "stop at once.",
              colour::kRefusalBack, false);
    if (const std::string trouble = desk_.radioTrouble();
        !trouble.empty() && strip("radio", sentence(trouble), colour::kRefusalBack, true))
        desk_.dismissTrouble();
    if (!desk_.refusal().empty() &&
        strip("refusal", sentence(desk_.refusal()), colour::kRefusalBack, true))
        desk_.dismiss();
}

void View::header() {
    const Headline headline = headlineOf(desk_.station().snapshot(), desk_.station().answering());
    ImGui::PushStyleColor(ImGuiCol_ChildBg, backOf(headline.state));
    // As high in every state: what is under it must not move.
    const ImGuiStyle& style = ImGui::GetStyle();
    if (beginPanel("state", 2.0F * (ImGui::GetFrameHeight() + style.WindowPadding.y) +
                                style.ItemSpacing.y)) {
        const float controls_at = rightEdge() - em(25.0F);
        const bool dial = DialPanel::shown(desk_);
        const float dial_at = controls_at - (dial ? em(kDialWidth) : 0.0F);
        ImGui::BeginGroup();
        const float room = dial_at - ImGui::GetCursorPosX() - em(1.0F);
        // Close under its title, or two lines of the detail would not fit the header.
        ImGui::PushStyleVarY(ImGuiStyleVar_ItemSpacing, style.ItemSpacing.y / 4.0F);
        fitted(headline.text, 1.9F, room, 1);
        fitted(headline.detail, 1.0F, room, 2);
        ImGui::PopStyleVar();
        ImGui::EndGroup();
        if (dial) {
            ImGui::SameLine(dial_at);
            dial_.draw(desk_);
        }
        ImGui::SameLine(controls_at);
        controls();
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
    ImGui::TextUnformatted(settings.callsign.empty() ? "No callsign" : settings.callsign.c_str());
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
        if (!desk_.station().settings().listen_first) {
            ImGui::SameLine();
            ImGui::TextColored(colour::kWaiting, "Listen first: off");
            ImGui::SetItemTooltip(
                "A call goes out whoever is on the frequency.\n"
                "It is a setting of the station's.");
        }
        ImGui::SetNextItemWidth(-1.0F);
        const bool entered = ImGui::InputTextWithHint(
            "##to", "The station's callsign", &desk_.form.to,
            ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank |
                ImGuiInputTextFlags_EnterReturnsTrue);
        drawTransfer(desk_);
        const float half =
            (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
        const bool idle =
            now.power == Power::On && now.call.phase == CallPhase::Idle && !now.call.answers;
        if (now.call.phase == CallPhase::Calling && now.frequency && now.frequency->waiting_s) {
            if (ImGui::Button("Call anyway", {half, 0.0F})) desk_.callAnyway();
            ImGui::SetItemTooltip("This call goes out now, whoever is on the frequency.");
        } else {
            ImGui::BeginDisabled(!idle);
            if (ImGui::Button("Call", {half, 0.0F}) || (entered && idle)) desk_.call();
            ImGui::EndDisabled();
        }
        ImGui::SameLine();
        const bool in_call = now.call.phase != CallPhase::Idle || now.call.answers;
        ImGui::BeginDisabled(now.power != Power::On || !in_call);
        if (ImGui::Button("Hang up", {half, 0.0F})) desk_.hangUp();
        ImGui::EndDisabled();
        ImGui::BeginDisabled(now.power == Power::Off);
        ImGui::PushStyleColor(ImGuiCol_Button, {0.48F, 0.16F, 0.15F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, {0.62F, 0.20F, 0.18F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, {0.72F, 0.24F, 0.21F, 1.0F});
        if (ImGui::Button("Stop at once", {-1.0F, 0.0F})) desk_.abort();
        ImGui::SetItemTooltip("%s",
                              now.power == Power::Stopping
                                  ? "Turns the station off now, whatever it is sending."
                                  : "Off the air at once, in the middle of whatever is sent.\n"
                                    "The station stays on and answers no calls until you say so.");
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
    const float text = std::clamp(ImGui::GetContentRegionAvail().y - others, em(3.0F), em(12.0F));
    if (beginPanel("compose", 0.0F)) {
        heading("Send");
        fieldLabel(ImGui::GetIO().ConfigMacOSXBehaviors ? "Message (Cmd+Enter queues it)"
                                                        : "Message (Ctrl+Enter queues it)");
        // Enter alone starts a new line.
        const bool queue = ImGui::InputTextMultiline(
            "##text", &desk_.form.text, {-1.0F, text},
            ImGuiInputTextFlags_WordWrap | ImGuiInputTextFlags_EnterReturnsTrue);
        if (ImGui::Button("Queue message", {-1.0F, 0.0F}) || queue) desk_.queueText();
        ImGui::SetNextItemWidth(-1.0F);
        ImGui::InputTextWithHint("##file", "A file: its path, or drop one", &desk_.form.file);
        if (ImGui::Button("Queue file", {-1.0F, 0.0F})) desk_.queueFile();
    }
    ImGui::EndChild();
}

void View::signal() {
    const StationSnapshot& now = desk_.station().snapshot();
    if (beginPanel("signal", ImGui::GetContentRegionAvail().y,
                   std::max(ImGui::GetContentRegionAvail().x * 0.56F, em(kReadingsWidth)))) {
        heading("Signal");
        if (ImGui::BeginTable("readings", 2)) {
            ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed, em(4.0F));
            ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
            if (now.call.snr_db) reading("Heard", "SNR " + numberText(*now.call.snr_db, 1) + " dB");
            if (const std::optional<Tuning> off = tuningOf(now.call)) tuning(*off);
            if (now.call.rung) reading("Speed", rungText(*now.call.rung));
            const std::string duty = numberText(now.duty * 100.0, 0) + " %";
            reading("Duty", now.call.duty_exceeded ? duty + ", past the radio's limit" : duty,
                    now.call.duty_exceeded ? &colour::kBad : nullptr);
            if (now.underruns != 0)
                reading("Cut", std::to_string(now.underruns) + " transmissions", &colour::kBad);
            if (now.power != Power::Off) reading("Sound", soundText(now));
            if (now.recording) reading("Files", recordingText(now));
            ImGui::EndTable();
        }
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
