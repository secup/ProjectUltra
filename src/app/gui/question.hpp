#pragma once

// Asks before something is lost for good.

#include <functional>
#include <optional>
#include <string>

namespace ultra::app::gui {

class Question {
   public:
    // Does `act` once `text` is answered with Delete; at once when it is empty.
    void ask(const std::string& text, std::function<void()> act);
    // Every frame, for as long as it may be open.
    void draw();

   private:
    struct Asked {
        std::string text;
        std::function<void()> act;
    };
    std::optional<Asked> asked_;
};

}  // namespace ultra::app::gui
