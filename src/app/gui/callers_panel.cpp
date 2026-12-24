#include "app/gui/callers_panel.hpp"

#include <array>
#include <imgui.h>
#include <string>
#include <vector>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::array kChoices{session::Answering::Off, session::Answering::Ask,
                              session::Answering::Automatic};
constexpr ImVec4 kCallerBack{0.12F, 0.32F, 0.45F, 1.0F};

// The operator's word on it, once given: the strip is drawn from it before it is carried out.
enum class Word : std::uint8_t { None, Accept, Refuse };

Word drawCaller(const Caller& caller) {
    Word word = Word::None;
    ImGui::PushID(caller.name.c_str());
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kCallerBack);
    if (ImGui::BeginChild("caller", {0.0F, 0.0F},
                          ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_AutoResizeY)) {
        const float buttons_at = rightEdge() - em(15.0F);
        ImGui::AlignTextToFramePadding();
        heading((caller.name + " is calling").c_str());
        ImGui::SameLine(em(14.0F));
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(callerText(caller).c_str());
        ImGui::SameLine(buttons_at);
        ImGui::BeginDisabled(caller.accepted);
        if (ImGui::Button("Accept", {em(7.0F), 0.0F})) word = Word::Accept;
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Refuse", {em(7.0F), 0.0F})) word = Word::Refuse;
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    ImGui::PopID();
    return word;
}

}  // namespace

void drawAnswering(Desk& desk, float width) {
    const session::Answering chosen = desk.station().settings().answering;
    ImGui::SetNextItemWidth(width);
    if (!ImGui::BeginCombo("##answering", answeringText(chosen).c_str())) return;
    for (const session::Answering choice : kChoices)
        if (ImGui::Selectable(answeringText(choice).c_str(), choice == chosen))
            desk.setAnswering(choice);
    ImGui::EndCombo();
}

void drawCallers(Desk& desk) {
    const std::vector<Caller> waiting = desk.station().callers();  // a word changes the list
    for (const Caller& caller : waiting) {
        const Word word = drawCaller(caller);
        if (word == Word::Accept) desk.accept(caller.name);
        if (word == Word::Refuse) desk.refuseCaller(caller.name);
    }
}

}  // namespace ultra::app::gui
