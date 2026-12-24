#pragma once

// The contact log: every message and file, both ways, the chosen one whole, and a received file's
// saving.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "app/contact_log.hpp"

namespace ultra::app::gui {

class LogPanel {
   public:
    void draw(const ContactLog& log);

    void choose(std::uint64_t id);

   private:
    void table(const ContactLog& log, float height);
    void row(const LogEntry& entry);
    void chosen(const LogEntry& entry);
    void saving(const LogEntry& entry);

    std::optional<std::uint64_t> chosen_;
    std::size_t shown_ = 0;    // the entries at the last look: more, and the table follows them
    std::string shown_text_;   // the chosen message, for the field that shows it
    std::string save_to_;      // the path a received file goes to
    std::string save_result_;  // what came of the last save
    bool offer_replace_ = false;
};

}  // namespace ultra::app::gui
