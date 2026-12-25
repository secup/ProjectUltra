#include "app/received_files.hpp"

#include <algorithm>
#include <cstddef>
#include <system_error>

#include "app/files.hpp"

namespace ultra::app {

namespace {

// Items of one name kept side by side before the operator has to clear some away: every attempt
// looks at one more file.
constexpr std::size_t kSameName = 1000;

// What a file takes on the disk: whole blocks, 4 kB on the usual systems, and one at least for its
// entry, or empty files would cost nothing.
constexpr std::uint64_t kDiskBlock = 4096;

std::uint64_t diskBytes(std::size_t bytes) {
    return std::max<std::uint64_t>(1, (bytes + kDiskBlock - 1) / kDiskBlock) * kDiskBlock;
}

}  // namespace

std::optional<std::filesystem::path> saveReceived(const std::filesystem::path& folder,
                                                  const link::DeliveredItem& item,
                                                  std::string& error) {
    const std::filesystem::path file = folder / pathOf(safeFileName(item.metadata.name));
    for (std::size_t number = 1; number <= kSameName; ++number) {
        std::filesystem::path free = numberedPath(file, number);
        const Saved saved = saveWhole(free, item.bytes, Existing::Refuse, error);
        if (saved == Saved::Yes) return free;
        if (saved == Saved::Failed) return std::nullopt;
    }
    return std::nullopt;
}

bool takesFiles(const std::filesystem::path& folder, std::string& error) {
    const std::filesystem::path trial = folder / "ultra-write-test";
    const Saved saved = saveWhole(trial, {}, Existing::Refuse, error);
    std::error_code ignored;
    if (saved == Saved::Yes) std::filesystem::remove(trial, ignored);
    return saved != Saved::Failed;
}

std::optional<std::filesystem::path> ReceivedFiles::save(const link::DeliveredItem& item,
                                                         std::chrono::sys_days today,
                                                         std::string& error) {
    if (today != day_) {
        day_ = today;
        saved_ = 0;
    }
    const std::uint64_t needed = diskBytes(item.bytes.size());
    if (needed > bytes_a_day_ - saved_) {
        error = "not saved: past the day's limit for received files";
        return std::nullopt;
    }
    const auto file = saveReceived(folder_, item, error);
    if (file) saved_ += needed;
    return file;
}

}  // namespace ultra::app
