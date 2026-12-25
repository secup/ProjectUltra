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

void commands(OperatorSettings& draft, std::optional<double> slowest_ms) {
    const double first = firstCommandMs(draft.ptt.kind);
    const std::string assumed = "Taken as " + numberText(first, 0) + " ms";
    formOptional("Keying command takes", draft.command_latency_ms, "%.0f ms", first,
                 assumed.c_str());
    if (slowest_ms) {
        formLabel("");
        quietText("The slowest one so far took " + numberText(*slowest_ms, 0) + " ms");
    }
    formNumber("Radio's switching time", draft.tx_delay_ms, "%.0f ms");
    formNumber("Keyed after the audio", draft.ptt_tail_ms, "%.0f ms");
}

}  // namespace

void drawKeyingFields(OperatorSettings& draft, const std::vector<std::string>& ports,
                      std::optional<double> slowest_ms) {
    formLabel("Radio keyed by");
    ImGui::SetNextItemWidth(em(18.0F));
    if (ImGui::BeginCombo("##kind", keyingText(draft.ptt.kind).c_str())) {
        for (const audio::PttKind kind : kKinds)
            if (ImGui::Selectable(keyingText(kind).c_str(), kind == draft.ptt.kind))
                draft.ptt.kind = kind;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    // Its place: what a test of the radio's switch does is still to come.
    ImGui::BeginDisabled();
    ImGui::Button("Test");
    ImGui::EndDisabled();
    if (draft.ptt.kind == audio::PttKind::Vox) {
        formNumber("VOX attack", draft.vox_attack_ms, "%.0f ms");
        formNumber("VOX hang", draft.vox_hang_ms, "%.0f ms");
    } else {
        path(draft.ptt, ports);
        commands(draft, slowest_ms);
    }
    formNumber("Receiver's recovery", draft.rx_recovery_ms, "%.0f ms");
}

}  // namespace ultra::app::gui
