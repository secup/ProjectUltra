#pragma once

// What the monitor heard (docs/design/monitor.md, The window): the stations, and beside them the
// messages and files, the calls, or every transmission.

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "app/gui/desk.hpp"
#include "app/gui/question.hpp"
#include "app/gui/save_field.hpp"
#include "app/heard_items.hpp"

namespace ultra::app::gui {

class MonitorPanel {
   public:
    enum class Page : std::uint8_t { Items, Calls, All };

    // Over the rest of the window.
    void draw(Desk& desk);

    void turnTo(Page page) { turn_to_ = page; }
    // Marks an item, by its id, or a call, by its number: what is known of it is shown.
    void choose(std::uint64_t id) { chosen_ = id; }
    std::optional<std::uint64_t> chosen() const { return chosen_; }
    // Shows the chosen file's text.
    void view(bool shown) { viewed_ = shown; }
    // The folder offered for what is saved: the operator's own, unless another is given.
    void offerFolder(const std::filesystem::path& folder) { save_folder_ = folder; }

   private:
    void stations(const HeardList& heard);
    void title(Desk& desk);
    void saveList(const HeardList& heard);
    void items(const HeardList& heard);
    void item(const HeardList& heard, const HeardItem& item);
    void calls(const HeardList& heard);
    void all(const HeardList& heard);
    void below(const HeardList& heard);
    static void callBelow(const HeardList& heard, const monitor::CallRecord& call);
    void itemBelow(const HeardItem& item);
    bool beginTable(const char* id, int columns);
    void endTable();

    Page page_ = Page::Items;
    std::optional<Page> turn_to_;  // for the next frame, asked for by us
    std::optional<std::uint64_t> chosen_;
    float below_ = 0.0F;     // how high what stands under the table was, a frame ago
    bool scrolled_ = false;  // the operator reads older lines: newer ones do not move them
    bool to_newest_ = false;
    std::optional<std::uint64_t> shown_;  // what the fields below are of
    std::string text_;                    // as it is shown; empty: it is no text
    bool viewed_ = false;                 // a file's text
    std::filesystem::path save_folder_ = homeFolder();
    SaveField save_;
    std::optional<SaveField> save_list_;  // open
    Question question_;
};

}  // namespace ultra::app::gui
