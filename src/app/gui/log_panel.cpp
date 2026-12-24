#include "app/gui/log_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <limits>
#include <utility>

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

// What an entry says, on one line of the cell.
std::string oneLine(const LogEntry& entry) {
    const float room = ImGui::GetContentRegionAvail().x;
    std::size_t limit = kRowBytes;
    std::string text = summaryText(entry, limit);
    float wide = ImGui::CalcTextSize(text.c_str()).x;
    while (wide > room && limit > 1) {
        const std::size_t shown = std::min(limit, text.size());
        limit = std::min(shown - 1, static_cast<std::size_t>(static_cast<float>(shown) *
                                                             std::max(room, 0.0F) / wide));
        text = summaryText(entry, limit);
        wide = ImGui::CalcTextSize(text.c_str()).x;
    }
    return text;
}

// What the open entry has under the table, which keeps four entries in sight over it. `said`:
// whether a file's saving has a result to show.
float roomBelow(const LogEntry& entry, bool said) {
    const float line = ImGui::GetFrameHeightWithSpacing();
    if (entry.content.type != link::ContentType::Message) return said ? 2.0F * line : line;
    const float most = em(9.5F);
    const float row = ImGui::GetTextLineHeight() + 2.0F * ImGui::GetStyle().CellPadding.y;
    const float table = 5.0F * row + 2.0F * ImGui::GetStyle().ItemSpacing.y;
    return std::clamp(ImGui::GetContentRegionAvail().y - line - table, em(2.5F), most);
}

}  // namespace

void LogPanel::choose(std::uint64_t id) {
    chosen_ = {id};
}

void LogPanel::draw(Desk& desk) {
    const ContactLog& log = desk.station().log();
    std::erase_if(chosen_, [&log](std::uint64_t id) { return log.find(id) == nullptr; });
    title(desk);
    if (log.entries().empty()) {
        quietText("Nothing sent or received yet.");
        return;
    }
    float below = 0.0F;
    if (!chosen_.empty()) below = ImGui::GetFrameHeightWithSpacing();
    if (chosen_.size() == 1) below += roomBelow(log.entry(*chosen_.begin()), !save_result_.empty());
    table(desk, ImGui::GetContentRegionAvail().y - below);
    if (!chosen_.empty()) actions(desk);
    if (chosen_.size() == 1) {
        // This frame's click or key may have removed it.
        if (const LogEntry* const entry = log.find(*chosen_.begin())) whole(*entry);
    }
    ask();
}

// The panel's name, and what can be done with the whole log.
void LogPanel::title(Desk& desk) {
    const float right = rightEdge();
    heading("Messages and files");
    const ContactLog& log = desk.station().log();
    const std::vector<std::uint64_t> queued = log.queued();
    const std::vector<std::uint64_t> finished = log.finished();
    const float width = em(11.0F);
    const float clear_at = right - width;
    const float remove_at =
        finished.empty() ? clear_at : clear_at - width - ImGui::GetStyle().ItemSpacing.x;
    if (!queued.empty()) {
        ImGui::SameLine(remove_at);
        if (ImGui::Button("Delete all queued", {width, 0.0F}))
            confirm(desk.questionBefore(queued), [&desk] { desk.removeQueued(); });
    }
    if (!finished.empty()) {
        ImGui::SameLine(clear_at);
        if (ImGui::Button("Clear finished", {width, 0.0F})) remove(desk, finished);
    }
}

// What can be done with the marked entries.
void LogPanel::actions(Desk& desk) {
    const std::vector<std::uint64_t> ids = chosen();
    if (ImGui::Button("Delete")) remove(desk, ids);
    if (!desk.sentOf(ids).empty()) {
        ImGui::SameLine();
        if (ImGui::Button("Send again")) desk.sendAgain(ids);
    }
    if (ids.size() > 1) {
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        quietText(std::to_string(ids.size()) + " chosen");
    }
}

void LogPanel::remove(Desk& desk, const std::vector<std::uint64_t>& ids) {
    confirm(desk.questionBefore(ids), [&desk, going = ids] { desk.remove(going); });
}

void LogPanel::confirm(const std::string& question, std::function<void()> act) {
    if (question.empty())
        act();
    else
        question_ = Question{question, std::move(act)};
}

void LogPanel::ask() {
    if (!question_) return;
    constexpr const char* kTitle = "Delete?";
    if (!ImGui::IsPopupOpen(kTitle)) ImGui::OpenPopup(kTitle);
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({em(24.0F), 0.0F});
    if (!ImGui::BeginPopupModal(kTitle, nullptr,
                                ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings))
        return;
    wrapped(question_->text);
    const bool yes = ImGui::Button("Delete", {em(7.0F), 0.0F});
    ImGui::SameLine();
    const bool no = ImGui::Button("Keep", {em(7.0F), 0.0F}) || ImGui::IsKeyPressed(ImGuiKey_Escape);
    if (yes) question_->act();
    if (yes || no) {
        question_.reset();
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

void LogPanel::table(Desk& desk, float height) {
    const ContactLog& log = desk.station().log();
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
    const auto marked = static_cast<int>(chosen_.size());
    const auto entries = static_cast<int>(log.entries().size());
    select(log, *ImGui::BeginMultiSelect(ImGuiMultiSelectFlags_ClearOnEscape, marked, entries));
    for (const LogEntry& entry : log.entries())
        row(entry);
    select(log, *ImGui::EndMultiSelect());
    const std::uint64_t newest = log.entries().back().id;
    if (newest_ != newest) ImGui::SetScrollHereY(1.0F);
    newest_ = newest;
    // A Mac's delete key is the backspace.
    const bool removes = ImGui::Shortcut(ImGuiKey_Delete) || ImGui::Shortcut(ImGuiKey_Backspace);
    ImGui::EndTable();
    if (removes && !chosen_.empty()) remove(desk, chosen());
}

// A click marks one entry; with Ctrl or Cmd it adds or takes one, with Shift all up to it.
void LogPanel::select(const ContactLog& log, const ImGuiMultiSelectIO& change) {
    for (const ImGuiSelectionRequest& request : change.Requests) {
        std::uint64_t first = 0;
        std::uint64_t last = std::numeric_limits<std::uint64_t>::max();
        if (request.Type == ImGuiSelectionRequestType_SetRange) {
            first = static_cast<std::uint64_t>(request.RangeFirstItem);
            last = static_cast<std::uint64_t>(request.RangeLastItem);
        }
        for (const LogEntry& entry : log.entries()) {
            if (entry.id < first || entry.id > last) continue;
            if (request.Selected)
                chosen_.insert(entry.id);
            else
                chosen_.erase(entry.id);
        }
    }
}

void LogPanel::row(const LogEntry& entry) {
    ImGui::PushID(static_cast<int>(entry.id));
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    // The whole row, however many lines it wraps to: a selectable fills the first alone.
    const bool marked = chosen_.contains(entry.id);
    if (marked)
        ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImGuiCol_Header));
    ImGui::SetNextItemSelectionUserData(static_cast<ImGuiSelectionUserData>(entry.id));
    ImGui::Selectable(timeText(entry.at).c_str(), marked, ImGuiSelectableFlags_SpanAllColumns);
    ImGui::TableNextColumn();
    quietText(entry.direction == Direction::Sent ? "to" : "from");
    ImGui::SameLine();
    wrapped(peerText(entry));
    ImGui::TableNextColumn();
    if (entry.content.type != link::ContentType::Message) {
        quietText("File");
        ImGui::SameLine();
    }
    ImGui::TextUnformatted(oneLine(entry).c_str());
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(sizeText(entry.bytes.size()).c_str());
    ImGui::TableNextColumn();
    ImGui::PushStyleColor(ImGuiCol_Text, colourOf(entry.progress));
    wrapped(progressText(entry));
    ImGui::PopStyleColor();
    ImGui::PopID();
}

void LogPanel::whole(const LogEntry& entry) {
    if (shown_whole_ != entry.id) {
        shown_whole_ = entry.id;
        shown_text_.clear();
        save_to_.clear();
        save_result_.clear();
        offer_replace_ = false;
    }
    if (entry.content.type != link::ContentType::Message) {
        if (entry.direction == Direction::Received)
            saving(entry);
        else
            wrapped(summaryText(entry, 1000) + ", " + sizeText(entry.bytes.size()));
        return;
    }
    if (shown_text_.empty()) shown_text_.assign(entry.bytes.begin(), entry.bytes.end());
    ImGui::InputTextMultiline("##message", &shown_text_, ImGui::GetContentRegionAvail(),
                              ImGuiInputTextFlags_ReadOnly | ImGuiInputTextFlags_WordWrap);
}

void LogPanel::saving(const LogEntry& entry) {
    if (save_to_.empty())
        save_to_ = pathText(homeFolder() / pathOf(safeFileName(entry.content.name)));
    const float button = em(4.0F);
    ImGui::AlignTextToFramePadding();
    quietText("Save it as");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-button - ImGui::GetStyle().ItemSpacing.x);
    if (ImGui::InputText("##save", &save_to_)) offer_replace_ = false;
    const auto save = [this, &entry](Existing existing) {
        std::string error;
        const Saved saved = saveReceived(pathOf(save_to_), entry.bytes, existing, error);
        offer_replace_ = saved == Saved::Exists;
        save_result_ = saved == Saved::Yes ? "Saved." : sentence(error);
    };
    ImGui::SameLine();
    if (ImGui::Button("Save", {button, 0.0F})) save(Existing::Refuse);
    if (offer_replace_) {
        if (ImGui::Button("Replace the file there")) save(Existing::Replace);
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
    }
    if (!save_result_.empty()) quietText(save_result_);
}

}  // namespace ultra::app::gui
