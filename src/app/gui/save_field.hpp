#pragma once

// Where something goes on the disk: a path the operator may change, Save, and what came of it. It
// never writes over a file unasked.

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>

#include "app/files.hpp"

namespace ultra::app::gui {

class SaveField {
   public:
    // Starts afresh, with this path offered.
    void offer(const std::filesystem::path& file);
    // At the cursor, to the panel's edge. How to save, when the operator has just said to.
    std::optional<Existing> draw();
    void save(std::span<const std::uint8_t> bytes, Existing existing);
    // Whether it draws a second line: something to say.
    bool says() const { return !result_.empty(); }

   private:
    std::string path_;
    std::string result_;
    bool offer_replace_ = false;
};

}  // namespace ultra::app::gui
