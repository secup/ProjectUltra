// The files the monitor keeps: the callsigns it remembers and what it read whole.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <span>
#include <string>
#include <system_error>
#include <vector>

#include "app/files.hpp"
#include "app/names_file.hpp"
#include "app/received_files.hpp"
#include "check.hpp"
#include "monitor/names.hpp"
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

std::string textOf(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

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
    NamesFile none(file.path());
    CHECK(none.names().empty() && none.problem().empty());
    std::vector<wire::Callsign> names;
    for (const char* text : {"W1AW", "VE2ABC-10", "K1ABC"})
        names.push_back(wire::makeCallsign(text).value_or(wire::Callsign{}));
    CHECK(none.save(names, error));
    CHECK(NamesFile(file.path()).names() == names);
    file.write("W1AW\r\n\r\nVE2ABC-10\r\nK1ABC");  // as an editor may leave it
    CHECK(NamesFile(file.path()).names() == names);
}

// A slip of the operator's costs its own line, and not even that: the file is kept as it was.
ULTRA_TEST(aLineThatIsNoCallsignCostsNoOther) {
    const ScratchFolder folder("remembered");
    const std::filesystem::path path = folder.path / "heard.txt";
    const std::string written = "W1AW\nno such call\nVE2ABC\n?\nK1ABC\n";
    std::ofstream(path, std::ios::binary) << written;
    NamesFile file(path);
    CHECK(file.names().size() == 3);
    CHECK(file.problem().find("2 invalid callsigns") != std::string::npos);
    CHECK(file.problem().find("line 2") != std::string::npos);
    std::string error;
    CHECK(file.save(file.names(), error) && file.save(file.names(), error));
    CHECK(folder.names() == std::vector<std::string>({"heard (2).txt", "heard.txt"}));
    CHECK(file.problem().find("heard (2).txt") != std::string::npos);
    CHECK(textOf(folder.path / "heard (2).txt") == written);
    CHECK(textOf(path) == "W1AW\nVE2ABC\nK1ABC\n");
}

// Whatever stands in the file's place and cannot be read, here a folder, is moved, not replaced.
ULTRA_TEST(aFileThatCannotBeReadIsKept) {
    const ScratchFolder folder("remembered");
    const std::filesystem::path path = folder.path / "heard.txt";
    std::filesystem::create_directory(path);
    std::ofstream(path / "inside") << "x";
    NamesFile file(path);
    CHECK(file.names().empty() && !file.problem().empty());
    std::string error;
    CHECK(file.save(file.names(), error));
    CHECK(textOf(folder.path / "heard (2).txt" / "inside") == "x");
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
    ReceivedFiles files(folder.path, 100'000);
    std::string error;
    CHECK(files.save(item("a", 60'000), kToday, error));
    CHECK(!files.save(item("b", 41'000), kToday, error) && !error.empty());
    CHECK(files.save(item("c", 32'000), kToday, error));
    CHECK(!files.save(item("d", 8'000), kToday, error));
    CHECK(files.save(item("e", 98'000), kToday + std::chrono::days{1}, error));
    CHECK(folder.names() == std::vector<std::string>({"a", "c", "e"}));
}

// Files of nothing, or next to it, take room on the disk too.
ULTRA_TEST(emptyFilesCountTowardsTheDaysLimit) {
    const ScratchFolder folder("received");
    ReceivedFiles files(folder.path, 100'000);
    std::string error;
    for (std::size_t k = 0; k < 40; ++k)
        static_cast<void>(files.save(item("f" + std::to_string(k), k % 2), kToday, error));
    CHECK(folder.names().size() == 24);  // of 4 kB each
}

// A list longer than the monitor remembers is used in part, said so, and kept as it was written.
ULTRA_TEST(aListOfTooManyCallsignsIsKept) {
    const ScratchFolder folder("remembered");
    const std::filesystem::path path = folder.path / "heard.txt";
    std::string written;
    for (std::size_t k = 0; k < monitor::Names::kMaxNames + 1; ++k)
        written += "W" + std::to_string(k % 10) + static_cast<char>('A' + k / 260) +
                   static_cast<char>('A' + k / 10 % 26) + "\n";
    std::ofstream(path, std::ios::binary) << written;
    NamesFile file(path);
    CHECK(file.problem().find("4097 callsigns, only the last 4096") != std::string::npos);
    std::string error;
    CHECK(file.save(std::span(file.names()).last(monitor::Names::kMaxNames), error));
    CHECK(textOf(folder.path / "heard (2).txt") == written);
}

}  // namespace ultra::app
