#pragma once

// A host's command lines out of the bytes its connection brings, however they are cut
// (docs/design/app.md, The TNC).

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <string>

namespace ultra::app::tnc {

// Without the spaces around it; never empty unless it is too long, and its text then gone.
struct HostLine {
    std::string text;
    bool too_long = false;
};

class LineReader {
   public:
    // A line's bytes before its CR, a LF not counted. A longer one is told as such at its CR.
    static constexpr std::size_t kLongest = 4096;

    void take(std::span<const std::uint8_t> bytes);
    std::optional<HostLine> next();
    std::size_t waiting() const { return lines_.size(); }
    const std::deque<HostLine>& lines() const { return lines_; }

   private:
    void endLine();

    std::string line_;
    bool too_long_ = false;
    std::deque<HostLine> lines_;
};

}  // namespace ultra::app::tnc
