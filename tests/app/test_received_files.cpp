// The files the monitor keeps: the callsigns it remembers and what it read whole.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "app/files.hpp"
#include "app/names_file.hpp"
#include "app/received_files.hpp"
#include "check.hpp"
#include "scratch.hpp"
#include "wire/station.hpp"

namespace ultra::app {

namespace {

constexpr std::chrono::sys_days kToday{std::chrono::days{20000}};

struct ScratchFolder {
    std::filesystem::path path;
    explicit ScratchFolder(const std::string& name) : path(scratchFolder() / name) {
        std::filesystem::create_directory(path);
    }
    ~ScratchFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    ScratchFolder(const ScratchFolder&) = delete;
    ScratchFolder& operator=(const ScratchFolder&) = delete;
    std::vector<std::string> names() const {
        std::vector<std::string> out;
        for (const auto& entry : std::filesystem::directory_iterator(path))
            out.push_back(pathText(entry.path().filename()));
        std::ranges::sort(out);
        return out;
    }
};

link::DeliveredItem item(const std::string& name, std::size_t bytes) {
    link::DeliveredItem out{};
    out.metadata.type = link::ContentType::File;
    out.metadata.name = name;
    out.bytes.assign(bytes, 7);
    return out;
}

}  // namespace

ULTRA_TEST(rememberedCallsignsComeBackInTheirOrder) {
    const ScratchFile file("heard.txt");
    std::string error;
    const auto none = loadNames(file.path(), error);
    CHECK(none && none->empty() && error.empty());
    std::vector<wire::Callsign> names;
    for (const char* text : {"W1AW", "VE2ABC-10", "K1ABC"})
        names.push_back(wire::makeCallsign(text).value_or(wire::Callsign{}));
    CHECK(saveNames(names, file.path(), error));
    CHECK(loadNames(file.path(), error) == names);
    file.write("W1AW\r\n\r\nVE2ABC-10\r\nK1ABC");  // as an editor may leave it
    CHECK(loadNames(file.path(), error) == names);
}

ULTRA_TEST(aLineThatIsNoCallsignIsNamedNotDropped) {
    const ScratchFile file("heard.txt");
    file.write("W1AW\nno such call\n");
    std::string error;
    CHECK(!loadNames(file.path(), error) && error.find("line 2") != std::string::npos);
    CHECK(!loadNames(scratchFolder(), error) && !error.empty());  // a folder, not a file
}

ULTRA_TEST(aReceivedFileNeverReplacesAnotherNorLeavesItsFolder) {
    const ScratchFolder folder("received");
    std::string error;
    for (const char* name : {"photo.jpg", "photo.jpg", "", "../../photo.jpg"}) {
        const auto file = saveReceived(folder.path, item(name, 10), error);
        CHECK(file && file->parent_path() == folder.path);
    }
    const std::vector<std::string> names = folder.names();
    CHECK(names.size() == 4);
    CHECK(std::ranges::count(names, "photo.jpg") == 1);
    CHECK(std::ranges::count(names, "photo (2).jpg") == 1);
    CHECK(std::ranges::count(names, "received") == 1);
    CHECK(!saveReceived(folder.path / "missing", item("a", 1), error) && !error.empty());
}

ULTRA_TEST(savingStopsAtTheDaysLimit) {
    const ScratchFolder folder("received");
    ReceivedFiles files(folder.path, 100);
    std::string error;
    CHECK(files.save(item("a", 60), kToday, error));
    CHECK(!files.save(item("b", 41), kToday, error) && !error.empty());
    CHECK(files.save(item("c", 40), kToday, error));
    CHECK(!files.save(item("d", 1), kToday, error));
    CHECK(files.save(item("e", 100), kToday + std::chrono::days{1}, error));
    CHECK(folder.names() == std::vector<std::string>({"a", "c", "e"}));
}

}  // namespace ultra::app
