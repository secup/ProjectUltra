#include "app/gui/title.hpp"

#include <imgui.h>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

namespace {

bool isWiderThan(const std::string& text, float room) {
    return ImGui::CalcTextSize(text.c_str()).x > room;
}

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

// The header holds the title on one line at 1.9 times the usual size with one line of detail, and
// less with more: 3.6 text heights in all.
void drawTitle(const Title& title, float room) {
    const bool two_lines = isWiderThan(title.text, room);
    const bool long_detail = !two_lines && isWiderThan(title.detail, room);
    const float most = two_lines ? 1.25F : long_detail ? 1.5F : 1.9F;
    ImGui::BeginGroup();
    ImGui::PushStyleVarY(ImGuiStyleVar_ItemSpacing, ImGui::GetStyle().ItemSpacing.y / 4.0F);
    fitted(title.text, most, room, two_lines ? 2 : 1);
    fitted(title.detail, 1.0F, room, long_detail ? 2 : 1);
    ImGui::PopStyleVar();
    ImGui::EndGroup();
}

}  // namespace ultra::app::gui
