#include "app/gui/log_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>

#include "app/files.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

// As much of a message as its row shows; the rest is read below the table.
constexpr std::size_t kRowBytes = 160;

ImVec4 colourOf(Progress progress) {
    switch (progress) {
        case Progress::Delivered:
            return colour::kGood;
        case Progress::Failed:
            return colour::kBad;
        case Progress::Queued:
            return colour::kQuiet;
        case Progress::Sending:
            break;
    }
    return colour::kWaiting;
}

void wrapped(const std::string& text) {
    ImGui::PushTextWrapPos(0.0F);
    ImGui::TextUnformatted(text.c_str());
    ImGui::PopTextWrapPos();
}

}  // namespace

void LogPanel::choose(std::uint64_t id) {
    chosen_ = id;
    shown_text_.clear();
    save_to_.clear();
    save_result_.clear();
    offer_replace_ = false;
}

void LogPanel::draw(const ContactLog& log) {
    heading("Messages and files");
    if (log.entries().empty()) {
        quietText("Nothing sent or received yet.");
        return;
    }
    const float detail = chosen_ ? std::min(em(12.0F), ImGui::GetContentRegionAvail().y / 2) : 0;
    table(log, ImGui::GetContentRegionAvail().y - detail);
    if (chosen_) chosen(log.entry(*chosen_));
}

void LogPanel::table(const ContactLog& log, float height) {
    constexpr ImGuiTableFlags kFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                                       ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_Resizable;
    if (!ImGui::BeginTable("log", 5, kFlags, {0.0F, height - ImGui::GetStyle().ItemSpacing.y}))
        return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("UTC", ImGuiTableColumnFlags_WidthFixed, em(3.2F));
    ImGui::TableSetupColumn("Station", ImGuiTableColumnFlags_WidthFixed, em(7.0F));
    ImGui::TableSetupColumn("What", ImGuiTableColumnFlags_WidthStretch, 2.0F);
    ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_WidthFixed, em(5.0F));
    ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthStretch, 1.0F);
    ImGui::TableHeadersRow();
    for (const LogEntry& entry : log.entries())
        row(entry);
    if (shown_ != log.entries().size()) ImGui::SetScrollHereY(1.0F);
    shown_ = log.entries().size();
    ImGui::EndTable();
}

void LogPanel::row(const LogEntry& entry) {
    ImGui::PushID(static_cast<int>(entry.id));
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    // The whole row, however many lines it wraps to: a selectable fills the first alone.
    if (chosen_ == entry.id)
        ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImGuiCol_Header));
    if (ImGui::Selectable(timeText(entry.at).c_str(), false, ImGuiSelectableFlags_SpanAllColumns))
        choose(entry.id);
    ImGui::TableNextColumn();
    quietText(entry.direction == Direction::Sent ? "to" : "from");
    ImGui::SameLine();
    wrapped(peerText(entry));
    ImGui::TableNextColumn();
    if (entry.content.type != link::ContentType::Message) {
        quietText("File");
        ImGui::SameLine();
    }
    wrapped(summaryText(entry, kRowBytes));
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(sizeText(entry.bytes.size()).c_str());
    ImGui::TableNextColumn();
    ImGui::PushStyleColor(ImGuiCol_Text, colourOf(entry.progress));
    wrapped(progressText(entry));
    ImGui::PopStyleColor();
    ImGui::PopID();
}

void LogPanel::chosen(const LogEntry& entry) {
    ImGui::Separator();
    if (entry.content.type != link::ContentType::Message) {
        wrapped(summaryText(entry, 1000) + ", " + sizeText(entry.bytes.size()));
        if (entry.direction == Direction::Received) saving(entry);
        return;
    }
    if (shown_text_.empty()) shown_text_.assign(entry.bytes.begin(), entry.bytes.end());
    ImGui::InputTextMultiline("##message", &shown_text_, ImGui::GetContentRegionAvail(),
                              ImGuiInputTextFlags_ReadOnly | ImGuiInputTextFlags_WordWrap);
}

void LogPanel::saving(const LogEntry& entry) {
    if (save_to_.empty())
        save_to_ = pathText(homeFolder() / pathOf(safeFileName(entry.content.name)));
    fieldLabel("Save it as");
    if (ImGui::InputText("##save", &save_to_)) offer_replace_ = false;
    const auto save = [this, &entry](Existing existing) {
        std::string error;
        const Saved saved = saveReceived(pathOf(save_to_), entry.bytes, existing, error);
        offer_replace_ = saved == Saved::Exists;
        save_result_ = saved == Saved::Yes ? "Saved." : sentence(error);
    };
    if (ImGui::Button("Save")) save(Existing::Refuse);
    if (offer_replace_) {
        ImGui::SameLine();
        if (ImGui::Button("Replace the file there")) save(Existing::Replace);
    }
    if (!save_result_.empty()) quietText(save_result_);
}

}  // namespace ultra::app::gui
