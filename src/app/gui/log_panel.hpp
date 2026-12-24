#pragma once

// The contact log: every message and file, both ways, what can be done with those chosen, the
// chosen one whole, and a received file's saving.

#include <cstdint>
#include <filesystem>
#include <functional>
#include <imgui.h>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "app/contact_log.hpp"
#include "app/files.hpp"
#include "app/gui/desk.hpp"

namespace ultra::app::gui {

class LogPanel {
   public:
    void draw(Desk& desk);

    // Marks `id` alone, or one more; a single marked entry is shown whole.
    void choose(std::uint64_t id);
    void chooseAlso(std::uint64_t id) { chosen_.insert(id); }
    std::vector<std::uint64_t> chosen() const { return {chosen_.begin(), chosen_.end()}; }
    // Asks first where something would be lost.
    void remove(Desk& desk, const std::vector<std::uint64_t>& ids);

    // The folder offered for a received file: the operator's own, unless another is given.
    void offerFolder(std::filesystem::path folder) { save_folder_ = std::move(folder); }

   private:
    struct Question {
        std::string text;
        std::function<void()> act;
    };

    void title(Desk& desk);
    void actions(Desk& desk);
    // Does `act` once `question` is answered with yes; at once when it is empty.
    void confirm(const std::string& question, std::function<void()> act);
    void ask();
    void table(Desk& desk, float height);
    void select(const ContactLog& log, const ImGuiMultiSelectIO& change);
    void row(const LogEntry& entry);
    void whole(const LogEntry& entry);
    void saving(const LogEntry& entry);

    std::set<std::uint64_t> chosen_;
    std::optional<Question> question_;          // not yet answered
    std::optional<std::uint64_t> newest_;       // at the last look: the table follows a newer one
    std::optional<std::uint64_t> shown_whole_;  // what the fields below are of
    std::string shown_text_;                    // the message, for the field that shows it
    std::filesystem::path save_folder_ = homeFolder();
    std::string save_to_;      // the path a received file goes to
    std::string save_result_;  // what came of the last save
    bool offer_replace_ = false;
};

}  // namespace ultra::app::gui
