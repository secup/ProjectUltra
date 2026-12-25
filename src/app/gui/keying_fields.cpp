#include "app/gui/keying_fields.hpp"

#include <algorithm>
#include <array>
#include <imgui.h>

#include "app/gui/form.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::array kKinds{audio::PttKind::Vox, audio::PttKind::SerialRts,
                            audio::PttKind::SerialDtr, audio::PttKind::Rigctld};

void path(audio::PttConfig& ptt, const std::vector<std::string>& ports) {
    if (ptt.kind != audio::PttKind::Rigctld) {
        formChoice("Serial port", ptt.port, ports, "None chosen");
        return;
    }
    formText("rigctld's computer", ptt.host, "127.0.0.1");
    formLabel("rigctld's port");
    ImGui::SetNextItemWidth(em(8.0F));
    int port = ptt.tcp_port;
    if (ImGui::InputInt("##tcp port", &port, 0))
        ptt.tcp_port = static_cast<std::uint16_t>(std::clamp(port, 0, 65535));
}

void commands(OperatorSettings& draft, const OperatorSettings& usual,
              std::optional<double> slowest_ms) {
    const double first = firstCommandMs(draft.ptt.kind);
    const std::string assumed = "Usually " + numberText(first, 0) + " ms";
    formTime("Keying command takes", draft.command_latency_ms, first, assumed.c_str());
    if (slowest_ms) {
        formLabel("");
        quietText("The slowest one so far took " + numberText(*slowest_ms, 0) + " ms");
    }
    formTime("Radio's switching time", draft.tx_delay_ms, usual.tx_delay_ms);
    formTime("Keyed after the audio", draft.ptt_tail_ms, usual.ptt_tail_ms);
}

void kind(audio::PttConfig& ptt) {
    formLabel("Radio keyed by");
    ImGui::SetNextItemWidth(em(18.0F));
    if (ImGui::BeginCombo("##kind", keyingText(ptt.kind).c_str())) {
        for (const audio::PttKind kind : kKinds)
            if (ImGui::Selectable(keyingText(kind).c_str(), kind == ptt.kind)) ptt.kind = kind;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    // Its place: what a test of the radio's switch does is still to come.
    ImGui::BeginDisabled();
    ImGui::Button("Test");
    ImGui::EndDisabled();
}

}  // namespace

bool usualKeyingTimes(const OperatorSettings& settings) {
    const OperatorSettings usual;
    const bool keyed = settings.ptt.kind == audio::PttKind::Vox
                           ? settings.vox_attack_ms == usual.vox_attack_ms
                           : !settings.command_latency_ms &&
                                 settings.tx_delay_ms == usual.tx_delay_ms &&
                                 settings.ptt_tail_ms == usual.ptt_tail_ms;
    return keyed && settings.rx_recovery_ms == usual.rx_recovery_ms;
}

void drawKeyingFields(OperatorSettings& draft, const std::vector<std::string>& ports,
                      std::optional<double> slowest_ms, bool& times) {
    const OperatorSettings usual;
    if (beginForm("keying")) {
        kind(draft.ptt);
        // As the radio's own menu has it, so not among the times left alone.
        if (draft.ptt.kind == audio::PttKind::Vox)
            formTime("VOX hang", draft.vox_hang_ms, usual.vox_hang_ms);
        else
            path(draft.ptt, ports);
        endForm();
    }
    if (beginTiming("keying times", times)) {
        if (draft.ptt.kind == audio::PttKind::Vox)
            formTime("VOX attack", draft.vox_attack_ms, usual.vox_attack_ms);
        else
            commands(draft, usual, slowest_ms);
        formTime("Receiver's recovery", draft.rx_recovery_ms, usual.rx_recovery_ms);
        endForm();
    }
}

}  // namespace ultra::app::gui
