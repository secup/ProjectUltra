#pragma once

// What waits to go to the host's command connection.

#include <cstddef>
#include <functional>
#include <string>
#include <utility>

namespace ultra::app::tnc {

class Replies {
   public:
    void say(const std::string& line) { text_ += line + '\r'; }
    std::string take() { return std::exchange(text_, {}); }

   private:
    std::string text_;
};

// What the operator, not the host, is told: a line of the program's own output.
using Note = std::function<void(const std::string&)>;

}  // namespace ultra::app::tnc
