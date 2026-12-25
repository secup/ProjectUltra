#include "app/gui/style.hpp"

#include <algorithm>

#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr float kTextPoints = 16.0F;

}  // namespace

void setStyle(float scale) {
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 0.0F;
    style.ChildRounding = 6.0F;
    style.FrameRounding = 4.0F;
    style.PopupRounding = 6.0F;
    style.GrabRounding = 4.0F;
    style.WindowPadding = {12.0F, 12.0F};
    style.FramePadding = {9.0F, 6.0F};
    style.ItemSpacing = {8.0F, 8.0F};
    style.CellPadding = {8.0F, 3.0F};
    style.ItemInnerSpacing = {8.0F, 6.0F};
    style.WindowBorderSize = 0.0F;
    ImVec4* const colours = style.Colors;
    colours[ImGuiCol_Text] = {0.90F, 0.92F, 0.94F, 1.0F};
    colours[ImGuiCol_TextDisabled] = colour::kQuiet;
    colours[ImGuiCol_WindowBg] = {0.09F, 0.10F, 0.12F, 1.0F};
    colours[ImGuiCol_ChildBg] = {0.13F, 0.14F, 0.17F, 1.0F};
    colours[ImGuiCol_PopupBg] = {0.13F, 0.14F, 0.17F, 1.0F};
    colours[ImGuiCol_Border] = {0.24F, 0.26F, 0.30F, 1.0F};
    colours[ImGuiCol_FrameBg] = {0.19F, 0.21F, 0.25F, 1.0F};
    colours[ImGuiCol_FrameBgHovered] = {0.24F, 0.27F, 0.32F, 1.0F};
    colours[ImGuiCol_FrameBgActive] = {0.27F, 0.31F, 0.37F, 1.0F};
    colours[ImGuiCol_Button] = {0.22F, 0.33F, 0.46F, 1.0F};
    colours[ImGuiCol_ButtonHovered] = {0.27F, 0.41F, 0.57F, 1.0F};
    colours[ImGuiCol_ButtonActive] = {0.31F, 0.47F, 0.65F, 1.0F};
    colours[ImGuiCol_CheckMark] = {0.55F, 0.76F, 0.96F, 1.0F};
    colours[ImGuiCol_Header] = {0.22F, 0.30F, 0.40F, 1.0F};
    colours[ImGuiCol_HeaderHovered] = {0.24F, 0.33F, 0.44F, 1.0F};
    colours[ImGuiCol_HeaderActive] = {0.27F, 0.38F, 0.50F, 1.0F};
    colours[ImGuiCol_TitleBgActive] = {0.17F, 0.19F, 0.23F, 1.0F};
    colours[ImGuiCol_TableHeaderBg] = {0.17F, 0.19F, 0.23F, 1.0F};
    colours[ImGuiCol_TableRowBgAlt] = {1.0F, 1.0F, 1.0F, 0.025F};
    colours[ImGuiCol_ModalWindowDimBg] = {0.0F, 0.0F, 0.0F, 0.55F};
    style.ScaleAllSizes(scale);
    style.FontSizeBase = kTextPoints;
    style.FontScaleDpi = scale;
}

float em(float heights) {
    return heights * ImGui::GetFontSize();
}

float rightEdge() {
    return ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;
}

void quietText(const std::string& text) {
    ImGui::PushStyleColor(ImGuiCol_Text, colour::kQuiet);
    wrappedText(text);
    ImGui::PopStyleColor();
}

void wrappedText(const std::string& text) {
    ImGui::PushTextWrapPos(0.0F);
    ImGui::TextUnformatted(text.c_str());
    ImGui::PopTextWrapPos();
}

bool beginPanel(const char* id, float height, float width) {
    return ImGui::BeginChild(id, {width, height},
                             ImGuiChildFlags_AlwaysUseWindowPadding |
                                 (height == 0.0F ? ImGuiChildFlags_AutoResizeY : 0));
}

void heading(const char* text) {
    ImGui::PushFont(nullptr, kTextPoints * 1.15F);
    ImGui::TextUnformatted(text);
    ImGui::PopFont();
}

bool stripWith(const char* button, const char* id, const std::string& text, const ImVec4& back,
               float width) {
    bool pressed = false;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, back);
    if (ImGui::BeginChild(id, {width, 0.0F},
                          ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding)) {
        const float right = rightEdge();
        const float reach = button == nullptr ? 0.0F
                                              : ImGui::CalcTextSize(button).x +
                                                    2.0F * ImGui::GetStyle().FramePadding.x;
        ImGui::PushTextWrapPos(right - reach - em(1.0F));
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text.c_str());
        ImGui::PopTextWrapPos();
        if (button != nullptr) {
            ImGui::SameLine(right - reach);
            pressed = ImGui::Button(button);
        }
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    return pressed;
}

bool strip(const char* id, const std::string& text, const ImVec4& back, bool dismissable) {
    return stripWith(dismissable ? "Close" : nullptr, id, text, back);
}

void fieldLabel(const char* text) {
    quietText(text);
    ImGui::SetNextItemWidth(-1.0F);
}

std::string fittedText(const std::string& text) {
    const float room = std::max(ImGui::GetContentRegionAvail().x, 0.0F);
    std::string shown = text;
    std::size_t limit = text.size();
    float wide = ImGui::CalcTextSize(shown.c_str()).x;
    while (wide > room && limit > 1) {
        const float share = room / wide;
        limit = std::min(limit - 1, static_cast<std::size_t>(static_cast<float>(limit) * share));
        shown = cutText(text, limit);
        wide = ImGui::CalcTextSize(shown.c_str()).x;
    }
    return shown;
}

}  // namespace ultra::app::gui
