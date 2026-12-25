#include "app/gui/radio_page.hpp"

#include <array>
#include <imgui.h>

#include "app/gui/form.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::array kKinds{audio::PttKind::Vox, audio::PttKind::SerialRts,
                            audio::PttKind::SerialDtr, audio::PttKind::Cat};
constexpr const char* kQuestion = "Test PTT";

void commands(OperatorSettings& draft, const OperatorSettings& usual,
              std::optional<double> slowest_ms) {
    formTime("PTT Command Time", draft.command_latency_ms, firstCommandMs(draft.ptt.kind));
    if (slowest_ms) {
        formLabel("");
        quietText("Slowest measured: " + numberText(*slowest_ms, 0) + " ms");
    }
    formTime("PTT Delay", draft.tx_delay_ms, usual.tx_delay_ms);
    formTime("PTT Tail", draft.ptt_tail_ms, usual.ptt_tail_ms);
}

// Whether those under Advanced are all at their defaults.
bool usualTimes(const OperatorSettings& settings) {
    const OperatorSettings usual;
    const bool keyed = settings.ptt.kind == audio::PttKind::Vox
                           ? settings.vox_attack_ms == usual.vox_attack_ms
                           : !settings.command_latency_ms &&
                                 settings.tx_delay_ms == usual.tx_delay_ms &&
                                 settings.ptt_tail_ms == usual.ptt_tail_ms;
    return keyed && settings.rx_recovery_ms == usual.rx_recovery_ms &&
           settings.cat_lines == usual.cat_lines;
}

// Why there is nothing to test now; empty: there is.
std::string whyNoTest(const OperatorSettings& draft, const StationSnapshot& now) {
    if (draft.ptt.kind == audio::PttKind::Vox) return "VOX has no PTT command to test.";
    if (now.power == Power::Testing) return "Test in progress.";
    if (now.may_transmit) return "Confirm first that the radio is not transmitting.";
    return {};
}

ImVec4 colourOf(RadioTestVerdict verdict) {
    switch (verdict) {
        case RadioTestVerdict::Passed:
            return colour::kGood;
        case RadioTestVerdict::Unsure:
            return colour::kWaiting;
        case RadioTestVerdict::Failed:
            break;
    }
    return colour::kBad;
}

}  // namespace

void RadioPage::open(const OperatorSettings& settings) {
    times_ = !usualTimes(settings);
    tested_ = false;
    refusal_.clear();
}

void RadioPage::keying(OperatorSettings& draft, Desk& desk) {
    formLabel("PTT Method");
    ImGui::SetNextItemWidth(em(8.0F));
    if (ImGui::BeginCombo("##kind", keyingText(draft.ptt.kind).c_str())) {
        for (const audio::PttKind kind : kKinds)
            if (ImGui::Selectable(keyingText(kind).c_str(), kind == draft.ptt.kind))
                draft.ptt.kind = kind;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    const std::string why = desk.inMonitor() ? "Not available in Monitor mode."
                                             : whyNoTest(draft, desk.station().snapshot());
    ImGui::BeginDisabled(!why.empty());
    const bool asked = ImGui::Button("Test PTT");
    ImGui::EndDisabled();
    if (!why.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", why.c_str());
    if (asked) ImGui::OpenPopup(kQuestion);
    ask(draft, desk);
}

void RadioPage::ask(const OperatorSettings& draft, Desk& desk) {
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({em(26.0F), 0.0F});
    if (!ImGui::BeginPopupModal(kQuestion, nullptr,
                                ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings))
        return;
    ImGui::PushTextWrapPos(0.0F);
    ImGui::TextUnformatted(
        "The radio will transmit briefly. Is a dummy load or an antenna connected?");
    ImGui::PopTextWrapPos();
    if (ImGui::Button("Transmit", {em(7.0F), 0.0F})) {
        refusal_.clear();
        tested_ = desk.testRadio(draft, refusal_);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::Shortcut(ImGuiKey_Escape))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

// What the test does, or came to.
void RadioPage::test(const OperatorSettings& draft, Desk& desk) {
    if (draft.ptt.kind == audio::PttKind::Vox) return;
    const StationController& station = desk.station();
    std::string text = refusal_;
    ImVec4 as = colour::kBad;
    if (tested_ && station.snapshot().power == Power::Testing) {
        text = "Testing PTT";
        as = colour::kWaiting;
    } else if (tested_ && station.testResult()) {
        text = station.testResult()->text;
        as = colourOf(station.testResult()->verdict);
    }
    if (text.empty()) return;
    formLabel("");
    ImGui::PushStyleColor(ImGuiCol_Text, as);
    ImGui::TextWrapped("%s", sentence(text).c_str());
    ImGui::PopStyleColor();
}

void RadioPage::timing(OperatorSettings& draft, std::optional<double> slowest_ms) {
    const OperatorSettings usual;
    if (!beginAdvanced("keying times", times_)) return;
    if (draft.ptt.kind == audio::PttKind::Vox)
        formTime("VOX Delay", draft.vox_attack_ms, usual.vox_attack_ms);
    else
        commands(draft, usual, slowest_ms);
    formTime("RX Recovery", draft.rx_recovery_ms, usual.rx_recovery_ms);
    drawCatLines(draft);
    endForm();
}

void RadioPage::draw(OperatorSettings& draft, const std::vector<std::string>& ports, Desk& desk) {
    if (beginForm("keying")) {
        keying(draft, desk);
        test(draft, desk);
        // As the radio's own menu has it, so not among the times left alone.
        if (draft.ptt.kind == audio::PttKind::Vox)
            formTime("VOX Hang", draft.vox_hang_ms, OperatorSettings{}.vox_hang_ms);
        chooser_.draw(draft, ports);
        endForm();
    }
    timing(draft, desk.station().snapshot().slowest_command_ms);
}

}  // namespace ultra::app::gui
