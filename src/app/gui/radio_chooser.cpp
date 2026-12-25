#include "app/gui/radio_chooser.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <sstream>
#include <utility>

#include "app/gui/form.hpp"
#include "app/gui/style.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_settings.hpp"

namespace ultra::app::gui {

namespace {

// A choice's text in the settings, and what the operator reads.
using Choice = std::pair<const char*, const char*>;

constexpr std::array kInputs{Choice{"", "Data (USB or rear)"}, Choice{"mic", "Microphone"}};
constexpr std::array kLines{Choice{"", "Low"}, Choice{"high", "High"}};
constexpr std::array kSpeeds{
    Choice{"", "The radio's own"}, Choice{"1200", "1200 baud"},   Choice{"2400", "2400 baud"},
    Choice{"4800", "4800 baud"},   Choice{"9600", "9600 baud"},   Choice{"19200", "19200 baud"},
    Choice{"38400", "38400 baud"}, Choice{"57600", "57600 baud"}, Choice{"115200", "115200 baud"}};

template <std::size_t N>
void choose(const char* name, std::string& value, const std::array<Choice, N>& offered,
            std::string_view help) {
    formLabel(name);
    // A text of the file that is none of them is shown as it is.
    const auto now = std::ranges::find(offered, value, &Choice::first);
    ImGui::PushID(name);
    ImGui::SetNextItemWidth(em(13.0F));
    if (ImGui::BeginCombo("##choice", now == offered.end() ? value.c_str() : now->second)) {
        for (const auto& [text, shown] : offered)
            if (ImGui::Selectable(shown, value == text)) value = text;
        ImGui::EndCombo();
    } else if (!help.empty() && ImGui::BeginItemTooltip()) {
        ImGui::PushTextWrapPos(em(28.0F));
        ImGui::TextUnformatted(help.data(), help.data() + help.size());
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
    ImGui::PopID();
}

std::string lowered(std::string text) {
    std::ranges::transform(text, text.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

// Whether `title` holds every word that was typed.
bool matches(const std::string& title, const std::string& typed) {
    const std::string in = lowered(title);
    std::istringstream words(lowered(typed));
    for (std::string word; words >> word;)
        if (in.find(word) == std::string::npos) return false;
    return true;
}

// Why this radio cannot be chosen; empty: it can.
std::string whyNot(const rig::RadioModel& model, audio::PttKind keyed_by) {
    if (!model.unusable.empty()) return model.unusable;
    if (keyed_by == audio::PttKind::Cat && !model.keys_by_cat)
        return "No command keys this radio: key it by RTS, DTR or its VOX";
    return {};
}

// What was set for another radio means nothing on this one; its port does where both have one.
void take(OperatorSettings& draft, const rig::RadioModel* from, const rig::RadioModel* to) {
    const rig::RadioPort before = from == nullptr ? rig::RadioPort::Serial : from->port;
    const rig::RadioPort now = to == nullptr ? rig::RadioPort::Serial : to->port;
    if (before != now) (keyedByLine(draft.ptt.kind) ? draft.cat_port : draft.ptt.port).clear();
    draft.keying_baud.clear();
    draft.keying_audio.clear();
    draft.cat_lines.clear();
    draft.radio.clear();
    if (to == nullptr) return;
    std::string ignored;
    draft.radio = rig::radioTitle(*to);
    // Hamlib has a few titles twice: its number is then the name.
    if (rig::radioNamed(draft.radio, ignored) != to) draft.radio = std::to_string(to->number);
}

}  // namespace

const rig::RadioModel* radioOf(const OperatorSettings& settings) {
    std::string ignored;
    return settings.radio.empty() ? nullptr : rig::radioNamed(settings.radio, ignored);
}

void RadioChooser::models(OperatorSettings& draft, const rig::RadioModel* chosen) {
    const bool needed = draft.ptt.kind == audio::PttKind::Cat;
    const char* const none = needed ? "None chosen" : "None: its frequency is not shown";
    formLabel("Radio on CAT");
    ImGui::SetNextItemWidth(-1.0F);
    const std::string shown = chosen != nullptr ? rig::radioTitle(*chosen) : draft.radio;
    if (!ImGui::BeginCombo("##radio", shown.empty() ? none : shown.c_str(),
                           ImGuiComboFlags_HeightLarge))
        return;
    if (ImGui::IsWindowAppearing()) {
        search_.clear();
        ImGui::SetKeyboardFocusHere();
    }
    ImGui::SetNextItemWidth(-1.0F);
    ImGui::InputTextWithHint("##search", "Type a part of its name", &search_);
    if (ImGui::BeginChild("models", {0.0F, em(14.0F)})) {
        if (search_.empty() && ImGui::Selectable(none, draft.radio.empty())) {
            take(draft, chosen, nullptr);
            ImGui::CloseCurrentPopup();
        }
        for (const rig::RadioModel& model : rig::radioModels()) {
            const std::string title = rig::radioTitle(model);
            if (!matches(title, search_)) continue;
            const std::string why = whyNot(model, draft.ptt.kind);
            ImGui::PushID(model.number);
            ImGui::BeginDisabled(!why.empty());
            const bool taken = ImGui::Selectable(title.c_str(), &model == chosen);
            ImGui::EndDisabled();
            if (!why.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("%s", why.c_str());
            if (model.status != "Stable") {
                ImGui::SameLine();
                ImGui::TextDisabled("%s", model.status.c_str());
            }
            ImGui::PopID();
            if (!taken) continue;
            take(draft, chosen, &model);
            ImGui::CloseCurrentPopup();
        }
    }
    ImGui::EndChild();
    if (ImGui::Shortcut(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    ImGui::EndCombo();
}

void RadioChooser::draw(OperatorSettings& draft, const std::vector<std::string>& ports) {
    models(draft, radioOf(draft));
    const rig::RadioModel* const radio = radioOf(draft);
    const bool by_line = keyedByLine(draft.ptt.kind);
    if (by_line) formChoice("Serial port", draft.ptt.port, ports, "None chosen");
    if (radio == nullptr) return;
    std::string& port = by_line ? draft.cat_port : draft.ptt.port;
    switch (radio->port) {
        case rig::RadioPort::Serial:
            if (by_line)
                formChoice("CAT port", port, ports, "The same port");
            else
                formChoice("Serial port", port, ports, "None chosen");
            choose("Its speed", draft.keying_baud, kSpeeds, "As the radio's own menu has it.");
            break;
        case rig::RadioPort::Network: {
            const std::string usual = "127.0.0.1:" + std::to_string(radio->tcp_port);
            formText("Host and port", port, usual.c_str());
            break;
        }
        case rig::RadioPort::Other:
            formText("Port", port, "Hamlib's name for its device");
            break;
        case rig::RadioPort::None:
            break;
    }
    if (draft.ptt.kind == audio::PttKind::Cat && !radio->tells_ptt) {
        formLabel("");
        quietText("It cannot say whether it transmits: set its own time-out timer.");
    }
    if (draft.ptt.kind == audio::PttKind::Cat && radio->chooses_audio)
        choose("Sends sound from", draft.keying_audio, kInputs, rig::kKeyingAudioHelp);
}

void drawCatLines(OperatorSettings& draft) {
    const rig::RadioModel* const radio = radioOf(draft);
    if (radio != nullptr && radio->port == rig::RadioPort::Serial)
        choose("Port's other lines", draft.cat_lines, kLines, rig::kCatLinesHelp);
}

}  // namespace ultra::app::gui
