#include "app/gui/question.hpp"

#include <imgui.h>
#include <utility>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

void Question::ask(const std::string& text, std::function<void()> act) {
    if (text.empty())
        act();
    else
        asked_ = Asked{text, std::move(act)};
}

void Question::draw() {
    if (!asked_) return;
    constexpr const char* kTitle = "Delete?";
    if (!ImGui::IsPopupOpen(kTitle)) ImGui::OpenPopup(kTitle);
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({em(24.0F), 0.0F});
    if (!ImGui::BeginPopupModal(kTitle, nullptr,
                                ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings))
        return;
    wrappedText(asked_->text);
    const bool yes = ImGui::Button("Delete", {em(7.0F), 0.0F});
    ImGui::SameLine();
    const bool no =
        ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::IsKeyPressed(ImGuiKey_Escape);
    if (yes) asked_->act();
    if (yes || no) {
        asked_.reset();
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui
