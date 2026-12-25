#include "app/tnc/line_reader.hpp"

#include <utility>

namespace ultra::app::tnc {

void LineReader::take(std::span<const std::uint8_t> bytes) {
    for (const std::uint8_t byte : bytes) {
        if (byte == '\r')
            endLine();
        else if (byte != '\n' && line_.size() < kLongest)
            line_.push_back(static_cast<char>(byte));
        else if (byte != '\n')
            too_long_ = true;
    }
}

void LineReader::endLine() {
    const std::string line = std::exchange(line_, {});
    if (std::exchange(too_long_, false)) {
        lines_.push_back({.text = {}, .too_long = true});
        return;
    }
    const std::size_t first = line.find_first_not_of(" \t");
    if (first == std::string::npos) return;
    lines_.push_back({.text = line.substr(first, line.find_last_not_of(" \t") - first + 1)});
}

std::optional<HostLine> LineReader::next() {
    if (lines_.empty()) return std::nullopt;
    HostLine line = std::move(lines_.front());
    lines_.pop_front();
    return line;
}

}  // namespace ultra::app::tnc
