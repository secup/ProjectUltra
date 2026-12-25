#include "app/gui/save_field.hpp"

#include <imgui.h>
#include <imgui_stdlib.h>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

void SaveField::offer(const std::filesystem::path& file) {
    path_ = pathText(file);
    result_.clear();
    offer_replace_ = false;
}

std::optional<Existing> SaveField::draw() {
    std::optional<Existing> chosen;
    const float button = em(4.0F);
    ImGui::PushID(this);
    ImGui::AlignTextToFramePadding();
    quietText("Save it as");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-button - ImGui::GetStyle().ItemSpacing.x);
    if (ImGui::InputText("##save", &path_)) offer_replace_ = false;
    ImGui::SameLine();
    if (ImGui::Button("Save", {button, 0.0F})) chosen = Existing::Refuse;
    if (offer_replace_) {
        if (ImGui::Button("Replace the file there")) chosen = Existing::Replace;
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
    }
    if (says()) quietText(result_);
    ImGui::PopID();
    return chosen;
}

void SaveField::save(std::span<const std::uint8_t> bytes, Existing existing) {
    std::string error;
    const Saved saved = saveWhole(pathOf(path_), bytes, existing, error);
    offer_replace_ = saved == Saved::Exists;
    result_ = saved == Saved::Yes ? "Saved." : sentence(error);
}

}  // namespace ultra::app::gui
