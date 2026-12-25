#pragma once

// What the monitor read whole, saved into the operator's folder: only once they asked for it, and
// never opened (docs/design/monitor.md, Shape).

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>

#include "link/file_stream.hpp"

namespace ultra::app {

// Saves an item under the name its sender gave, made safe (safeFileName). A name already taken gets
// a number: "photo (2).jpg". Where it was saved; else `error`.
std::optional<std::filesystem::path> saveReceived(const std::filesystem::path& folder,
                                                  const link::DeliveredItem& item,
                                                  std::string& error);

// Whether a file can be made in `folder`: tried.
bool takesFiles(const std::filesystem::path& folder, std::string& error);

// Saves as they come, with nobody watching: so many bytes of the disk a UTC day and no more, since
// others decide what is sent. The day's count is this object's.
class ReceivedFiles {
   public:
    ReceivedFiles(std::filesystem::path folder, std::uint64_t bytes_a_day)
        : folder_(std::move(folder)), bytes_a_day_(bytes_a_day) {}

    // Where it was saved; else `error`, also for an item the day has no room for.
    std::optional<std::filesystem::path> save(const link::DeliveredItem& item,
                                              std::chrono::sys_days today, std::string& error);

   private:
    std::filesystem::path folder_;
    std::uint64_t bytes_a_day_;
    std::chrono::sys_days day_{};
    std::uint64_t saved_ = 0;
};

}  // namespace ultra::app
