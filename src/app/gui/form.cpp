#include "app/gui/form.hpp"

#include <imgui.h>
#include <imgui_stdlib.h>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

std::string defaultText(double ms) {
    return "Default " + numberText(ms, 0) + " ms";
}

}  // namespace

bool beginForm(const char* id) {
    if (!ImGui::BeginTable(id, 2)) return false;
    ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed, em(15.8F));
    ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
    return true;
}

void endForm() {
    ImGui::EndTable();
}

bool beginAdvanced(const char* id, bool& open) {
    ImGui::SetNextItemOpen(open);
    open = ImGui::CollapsingHeader("Advanced");
    return open && beginForm(id);
}

void formLabel(const char* text, const char* tip) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(text);
    if (tip != nullptr) ImGui::SetItemTooltip("%s", tip);
    ImGui::TableNextColumn();
}

void formChoice(const char* text, std::string& chosen, const std::vector<std::string>& offered,
                const char* unset) {
    formLabel(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(-1.0F);
    if (ImGui::BeginCombo("##choice", chosen.empty() ? unset : chosen.c_str())) {
        if (ImGui::Selectable(unset, chosen.empty())) chosen.clear();
        for (const std::string& name : offered)
            if (ImGui::Selectable(name.c_str(), chosen == name)) chosen = name;
        ImGui::EndCombo();
    }
    ImGui::PopID();
}

void formText(const char* text, std::string& value, const char* hint) {
    formLabel(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(-1.0F);
    ImGui::InputTextWithHint("##value", hint, &value);
    ImGui::PopID();
}

void formSwitch(const char* text, bool& on, const char* tip) {
    formLabel(text, tip);
    ImGui::PushID(text);
    ImGui::Checkbox("##on", &on);
    ImGui::SetItemTooltip("%s", tip);
    ImGui::PopID();
}

void formNumber(const char* text, double& value, const char* format) {
    formLabel(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(em(8.0F));
    ImGui::InputDouble("##value", &value, 0.0, 0.0, format);
    ImGui::PopID();
}

void formWhole(const char* text, int& value) {
    formLabel(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(em(8.0F));
    ImGui::InputInt("##value", &value, 0);
    ImGui::PopID();
}

void formTime(const char* text, double& ms, double default_ms) {
    formNumber(text, ms, "%.0f ms");
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    quietText(defaultText(default_ms));
}

void formTime(const char* text, std::optional<double>& ms, double default_ms) {
    const bool noted = !ms;  // in the field's place already
    const std::string unset = defaultText(default_ms);
    formOptional(text, ms, "%.0f ms", default_ms, unset.c_str());
    if (noted) return;
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    quietText(unset);
}

void formOptional(const char* text, std::optional<double>& value, const char* format, double first,
                  const char* unset) {
    formLabel(text);
    ImGui::PushID(text);
    bool set = value.has_value();
    if (ImGui::Checkbox("##set", &set)) value = set ? std::optional(first) : std::nullopt;
    ImGui::SameLine();
    if (value) {
        ImGui::SetNextItemWidth(em(8.0F));
        ImGui::InputDouble("##value", &*value, 0.0, 0.0, format);
    } else {
        ImGui::AlignTextToFramePadding();
        quietText(unset);
    }
    ImGui::PopID();
}

}  // namespace ultra::app::gui
