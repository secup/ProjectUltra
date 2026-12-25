#include "app/gui/monitor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <span>
#include <utility>
#include <vector>

#include "app/gui/style.hpp"
#include "app/heard_log.hpp"
#include "app/monitor_words.hpp"
#include "app/shown_text.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::size_t kRowBytes = 200;
constexpr float kStationsWidth = 23.0F;

std::span<const std::uint8_t> bytesOf(const std::string& text) {
    return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

// A station by name; quiet where the name is only remembered.
void drawStation(const HeardList& heard, wire::StationHash station) {
    const std::string marked = markedText(heard, station);
    const std::string text = stationText(station, heard.names());
    if (marked == text) {
        ImGui::TextUnformatted(text.c_str());
        return;
    }
    ImGui::TextColored(colour::kQuiet, "%s ?", text.c_str());
    ImGui::SetItemTooltip(
        "Remembered from another day. This station has not given its callsign since,\n"
        "and another one could have the same short code.");
}

void drawEnds(const HeardList& heard, wire::StationHash from, wire::StationHash to) {
    if (from == wire::kNoStation) return;
    drawStation(heard, from);
    ImGui::SameLine(0.0F, em(0.35F));
    ImGui::TextColored(colour::kQuiet, "to");
    ImGui::SameLine(0.0F, em(0.35F));
    drawStation(heard, to);
}

// A cell's text on its one line, whole under the mouse.
void drawCut(const std::string& text) {
    ImGui::TextUnformatted(text.c_str());
    if (ImGui::GetItemRectSize().x > ImGui::GetContentRegionAvail().x)
        ImGui::SetItemTooltip("%s", text.c_str());
}

void drawMeasured(double value, int decimals, bool signed_value) {
    if (std::isfinite(value))
        ImGui::TextUnformatted(numberText(value, decimals, signed_value).c_str());
}

ImVec4 colourOf(const HeardItem& item) {
    if (item.line != nullptr)
        return item.line->saved.empty() || item.line->on_disk ? colour::kGood : colour::kWaiting;
    return item.going_on ? colour::kWaiting : colour::kBad;
}

std::string lengthText(std::chrono::system_clock::duration length) {
    const auto s = std::chrono::duration_cast<std::chrono::seconds>(length).count();
    return s < 60 ? std::to_string(s) + " s"
                  : std::to_string(s / 60) + " min " + std::to_string(s % 60) + " s";
}

// Everything read that is on no disk.
std::string questionBeforeClearing(const HeardList& heard) {
    const auto lost = std::ranges::count_if(heard.lines(), [](const HeardList::Line& line) {
        return std::holds_alternative<monitor::ItemRead>(line.heard.what) && !line.on_disk;
    });
    if (lost == 0) return {};
    return (lost == 1 ? std::string("A message or file heard is lost")
                      : std::to_string(lost) + " messages and files heard are lost") +
           ", unless you saved it yourself.";
}

}  // namespace

void MonitorPanel::draw(Desk& desk) {
    const HeardList& heard = desk.monitoring().heard();
    if (beginPanel("stations", ImGui::GetContentRegionAvail().y, em(kStationsWidth)))
        stations(heard);
    ImGui::EndChild();
    ImGui::SameLine();
    if (beginPanel("heard list", ImGui::GetContentRegionAvail().y)) {
        title(desk);
        if (page_ == Page::Items) items(heard);
        if (page_ == Page::Calls) calls(heard);
        if (page_ == Page::All) all(heard);
        const float top = ImGui::GetCursorPosY();
        below(heard);
        below_ = ImGui::GetCursorPosY() - top;
        question_.draw();
    }
    ImGui::EndChild();
}

void MonitorPanel::stations(const HeardList& heard) {
    heading("Stations heard");
    if (heard.stations().empty()) {
        quietText("None yet. A station is listed once something of it was read.");
        return;
    }
    constexpr ImGuiTableFlags kFlags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerH;
    if (!ImGui::BeginTable("stations", 4, kFlags)) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("Station", ImGuiTableColumnFlags_WidthFixed, em(6.2F));
    ImGui::TableSetupColumn("Last", ImGuiTableColumnFlags_WidthFixed, em(2.6F));
    ImGui::TableSetupColumn("Best dB", ImGuiTableColumnFlags_WidthFixed, em(3.9F));
    ImGui::TableSetupColumn("Speed", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (std::size_t k = heard.stations().size(); k-- > 0;) {
        const HeardList::Station& station = heard.stations()[k];
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        drawStation(heard, station.hash);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(timeText(station.last).c_str());
        ImGui::TableNextColumn();
        drawMeasured(station.best_snr_db, 0, false);
        if (std::isfinite(station.best_snr_db))
            ImGui::SetItemTooltip("The best SNR it was heard at");
        ImGui::TableNextColumn();
        if (station.rung) {
            ImGui::TextUnformatted(shortRungText(*station.rung).c_str());
            ImGui::SetItemTooltip("%s", rungText(*station.rung).c_str());
        }
    }
    ImGui::EndTable();
}

void MonitorPanel::title(Desk& desk) {
    const HeardList& heard = desk.monitoring().heard();
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float buttons = em(6.0F) + em(4.0F) + 2.0F * gap;
    const std::optional<Page> turn_to = std::exchange(turn_to_, std::nullopt);
    if (turn_to) page_ = *turn_to;
    if (ImGui::BeginChild("pages", {-buttons, ImGui::GetFrameHeightWithSpacing()}) &&
        ImGui::BeginTabBar("pages")) {
        constexpr std::array kPages{std::pair{Page::Items, "Messages and files"},
                                    std::pair{Page::Calls, "Calls"},
                                    std::pair{Page::All, "Everything"}};
        for (const auto& [page, name] : kPages) {
            const auto flags =
                turn_to == page ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
            if (!ImGui::BeginTabItem(name, nullptr, flags)) continue;
            ImGui::EndTabItem();
            if (turn_to || page_ == page) continue;
            page_ = page;
            chosen_.reset();
            scrolled_ = false;
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginDisabled(heard.lines().empty() && heard.calls().empty());
    if (ImGui::Button("Save list", {em(6.0F), 0.0F})) {
        if (save_list_)
            save_list_.reset();
        else
            save_list_.emplace().offer(save_folder_ / "heard on the air.txt");
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear", {em(4.0F), 0.0F}))
        question_.ask(questionBeforeClearing(heard), [&desk] { desk.clearHeard(); });
    ImGui::EndDisabled();
    saveList(heard);
}

void MonitorPanel::saveList(const HeardList& heard) {
    if (!save_list_) return;
    if (const std::optional<Existing> how = save_list_->draw())
        save_list_->save(bytesOf(heardLog(heard)), *how);
}

bool MonitorPanel::beginTable(const char* id, int columns) {
    constexpr ImGuiTableFlags kFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                                       ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_Resizable;
    const float room = ImGui::GetContentRegionAvail().y - below_ - ImGui::GetStyle().ItemSpacing.y;
    if (!ImGui::BeginTable(id, columns, kFlags, {0.0F, std::max(room, em(4.0F))})) return false;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("UTC", ImGuiTableColumnFlags_WidthFixed, em(4.5F));
    ImGui::TableSetupColumn("Stations", ImGuiTableColumnFlags_WidthFixed, em(9.5F));
    return true;
}

// The newest line stays in sight until the operator scrolls away from it.
void MonitorPanel::endTable() {
    if (std::exchange(to_newest_, false) || ImGui::GetScrollY() >= ImGui::GetScrollMaxY())
        ImGui::SetScrollHereY(1.0F);
    scrolled_ = ImGui::GetScrollY() < ImGui::GetScrollMaxY() - em(1.0F);
    ImGui::EndTable();
}

void MonitorPanel::items(const HeardList& heard) {
    const std::vector<HeardItem> all = heardItems(heard);
    if (all.empty()) {
        quietText("Nothing read yet.");
        return;
    }
    if (!beginTable("items", 5)) return;
    ImGui::TableSetupColumn("What", ImGuiTableColumnFlags_WidthStretch, 1.4F);
    ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_WidthFixed, em(4.8F));
    ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthStretch, 1.0F);
    ImGui::TableHeadersRow();
    ImGuiListClipper rows;
    rows.Begin(static_cast<int>(all.size()));
    while (rows.Step())
        for (int k = rows.DisplayStart; k < rows.DisplayEnd; ++k)
            item(heard, all[static_cast<std::size_t>(k)]);
    endTable();
}

void MonitorPanel::item(const HeardList& heard, const HeardItem& item) {
    ImGui::PushID(std::to_string(item.id).c_str());
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    if (ImGui::Selectable(clockText(item.at).c_str(), chosen_ == item.id,
                          ImGuiSelectableFlags_SpanAllColumns))
        chosen_ = item.id;
    ImGui::TableNextColumn();
    drawEnds(heard, item.from, item.to);
    ImGui::TableNextColumn();
    const monitor::ItemRead* const read = item.read();
    if (read != nullptr && read->described && !item.isMessage()) {
        const bool program = namesProgram(read->item.metadata.name);
        ImGui::TextColored(program ? colour::kBad : colour::kQuiet, program ? "Program" : "File");
        ImGui::SameLine();
    }
    drawCut(itemName(item, kRowBytes));
    ImGui::TableNextColumn();
    drawCut(itemSize(item));
    ImGui::TableNextColumn();
    ImGui::PushStyleColor(ImGuiCol_Text, colourOf(item));
    drawCut(itemState(item));
    ImGui::PopStyleColor();
    ImGui::PopID();
}

void MonitorPanel::calls(const HeardList& heard) {
    if (heard.calls().empty()) {
        quietText("No call heard yet.");
        return;
    }
    if (!beginTable("calls", 6)) return;
    ImGui::TableSetupColumn("Length", ImGuiTableColumnFlags_WidthFixed, em(4.8F));
    ImGui::TableSetupColumn("Read", ImGuiTableColumnFlags_WidthFixed, em(2.4F));
    ImGui::TableSetupColumn("Missed", ImGuiTableColumnFlags_WidthFixed, em(3.2F));
    ImGui::TableSetupColumn("End", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (const HeardList::Call& call : heard.calls()) {
        const monitor::CallRecord& record = call.record;
        ImGui::PushID(static_cast<int>(record.number));
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (ImGui::Selectable(clockText(call.first).c_str(), chosen_ == record.number,
                              ImGuiSelectableFlags_SpanAllColumns))
            chosen_ = record.number;
        ImGui::TableNextColumn();
        drawEnds(heard, record.caller, record.callee);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(lengthText(call.last - call.first).c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(std::to_string(record.frames_read).c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(std::to_string(record.frames_missed).c_str());
        ImGui::TableNextColumn();
        ImGui::PushStyleColor(
            ImGuiCol_Text, record.end ? ImGui::GetStyle().Colors[ImGuiCol_Text] : colour::kWaiting);
        drawCut(sentence(howEnded(record)));
        ImGui::PopStyleColor();
        ImGui::PopID();
    }
    endTable();
}

void MonitorPanel::all(const HeardList& heard) {
    if (heard.lines().empty()) {
        quietText("Nothing heard yet.");
        return;
    }
    if (!beginTable("all", 5)) return;
    ImGui::TableSetupColumn("What", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("SNR", ImGuiTableColumnFlags_WidthFixed, em(2.2F));
    ImGui::TableSetupColumn("Tuning", ImGuiTableColumnFlags_WidthFixed, em(3.4F));
    ImGui::TableHeadersRow();
    ImGuiListClipper rows;
    rows.Begin(static_cast<int>(heard.lines().size()));
    while (rows.Step())
        for (int k = rows.DisplayStart; k < rows.DisplayEnd; ++k) {
            const HeardList::Line& line = heard.lines()[static_cast<std::size_t>(k)];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(clockText(line.at).c_str());
            ImGui::TableNextColumn();
            drawEnds(heard, line.heard.from, line.heard.to);
            ImGui::TableNextColumn();
            drawCut(whatText(line.heard));
            ImGui::TableNextColumn();
            drawMeasured(line.heard.snr_db, 0, false);
            ImGui::TableNextColumn();
            drawMeasured(line.heard.cfo_hz, 1, true);
        }
    endTable();
}

// Under the table: the way back to the newest line, and what is chosen in full.
void MonitorPanel::below(const HeardList& heard) {
    if (scrolled_ && ImGui::Button("To the newest")) to_newest_ = true;
    if (!chosen_) return;
    if (page_ == Page::Items) {
        const std::vector<HeardItem> all = heardItems(heard);
        const auto chosen = std::ranges::find(all, *chosen_, &HeardItem::id);
        if (chosen != all.end() && chosen->part != nullptr) {
            wrappedText(sentence(streamText(*chosen->part, heard.names())));
            quietText("It is not shown before it is whole: nothing vouches for its parts.");
        } else if (chosen != all.end()) {
            itemBelow(*chosen);
        }
    }
    if (page_ == Page::Calls)
        for (const HeardList::Call& call : heard.calls())
            if (call.record.number == *chosen_) callBelow(heard, call.record);
}

void MonitorPanel::callBelow(const HeardList& heard, const monitor::CallRecord& call) {
    wrappedText(sentence(howText(call)));
    for (const monitor::StreamRecord& stream : call.streams)
        wrappedText(sentence(streamText(stream, heard.names())));
}

void MonitorPanel::itemBelow(const HeardItem& item) {
    const monitor::ItemRead* const read = item.read();
    if (read == nullptr) return;
    const std::vector<std::uint8_t>& bytes = read->item.bytes;
    const std::string& name = read->item.metadata.name;
    if (shown_ != item.id) {
        shown_ = item.id;
        viewed_ = false;
        text_ = item.isMessage() || isText(bytes) ? shownText(bytes) : std::string{};
        save_.offer(save_folder_ / pathOf(safeFileName(name)));
    }
    if (!item.isMessage()) {
        if (namesProgram(name))
            ImGui::TextColored(colour::kBad, "By its name a program: opening it may run it.");
        if (!item.line->saved.empty()) quietText(sentence(item.line->saved));
        if (const std::optional<Existing> how = save_.draw()) save_.save(bytes, *how);
        if (text_.empty()) return;
        if (ImGui::Button(viewed_ ? "Hide its text" : "View its text")) viewed_ = !viewed_;
        if (!viewed_) return;
    }
    ImGui::InputTextMultiline("##text", &text_, {-1.0F, em(5.5F)},
                              ImGuiInputTextFlags_ReadOnly | ImGuiInputTextFlags_WordWrap);
}

}  // namespace ultra::app::gui
