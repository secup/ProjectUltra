#include "app/received_files.hpp"

#include <cstddef>

#include "app/files.hpp"

namespace ultra::app {

namespace {

// Items of one name kept side by side before the operator has to clear some away: every attempt
// looks at one more file.
constexpr std::size_t kSameName = 1000;

std::filesystem::path numbered(const std::filesystem::path& file, std::size_t number) {
    if (number == 1) return file;
    std::filesystem::path name = file.stem();
    name += " (" + std::to_string(number) + ")";
    name += file.extension();
    return file.parent_path() / name;
}

}  // namespace

std::optional<std::filesystem::path> saveReceived(const std::filesystem::path& folder,
                                                  const link::DeliveredItem& item,
                                                  std::string& error) {
    const std::filesystem::path file = folder / pathOf(safeFileName(item.metadata.name));
    for (std::size_t number = 1; number <= kSameName; ++number) {
        std::filesystem::path free = numbered(file, number);
        const Saved saved = saveWhole(free, item.bytes, Existing::Refuse, error);
        if (saved == Saved::Yes) return free;
        if (saved == Saved::Failed) return std::nullopt;
    }
    return std::nullopt;
}

std::optional<std::filesystem::path> ReceivedFiles::save(const link::DeliveredItem& item,
                                                         std::chrono::sys_days today,
                                                         std::string& error) {
    if (today != day_) {
        day_ = today;
        saved_ = 0;
    }
    if (item.bytes.size() > bytes_a_day_ - saved_) {
        error = "not saved: past the day's limit for received files";
        return std::nullopt;
    }
    const auto file = saveReceived(folder_, item, error);
    if (file) saved_ += item.bytes.size();
    return file;
}

}  // namespace ultra::app
