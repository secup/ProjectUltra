// The operator's files: read to be sent, and saved without a surprise.

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <csignal>
#include <sys/resource.h>
#endif

#include "app/files.hpp"
#include "check.hpp"
#include "scratch.hpp"
#include "wire/data_frame.hpp"

namespace ultra::app {

namespace {

std::string contentOf(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

}  // namespace

ULTRA_TEST(aReceivedNameNeverLeavesTheFolderNorBreaksASystem) {
    CHECK(safeFileName("log.txt") == "log.txt");
    CHECK(safeFileName("../../etc/passwd") == "passwd" && safeFileName("C:\\a\\b.txt") == "b.txt");
    CHECK(safeFileName("..") == "received" && safeFileName("") == "received" &&
          safeFileName("folder/") == "received");
    CHECK(safeFileName(".profile") == "profile" && safeFileName("report. . ") == "report");
    CHECK(safeFileName("a:b?c\n.txt") == "a_b_c_.txt");
    CHECK(safeFileName("nul") == "_nul" && safeFileName("Com1.txt") == "_Com1.txt" &&
          safeFileName("common.txt") == "common.txt");
    CHECK(safeFileName("caf\xC3\xA9.txt") == "caf\xC3\xA9.txt");
    for (const char* device :
         {"NUL .txt", "COM\xC2\xB9.txt", "lpt\xC2\xB3", "CONIN$", "conout$.a.b"})
        CHECK(safeFileName(device) == std::string("_") + device);
    CHECK(safeFileName("COM12.txt") == "COM12.txt" && safeFileName("CONIN.txt") == "CONIN.txt");
    // What shownText writes out: turned writing, C1 controls, bytes that are no UTF-8.
    CHECK(safeFileName("photo\xE2\x80\xAEgpj.exe") == "photo_gpj.exe");
    CHECK(safeFileName("a\xC2\x9B"
                       "b\xFF"
                       "c\td") == "a_b_c_d");
}

// A name may be as long as a system takes: its copies lose the stem's end, never the ending.
ULTRA_TEST(aCopyOfTheLongestNameKeepsItsEnding) {
    const auto copied = [](const std::string& name) {
        return pathText(numberedPath(pathOf("folder") / pathOf(name), 12).filename());
    };
    CHECK(copied("photo.jpg") == "photo (12).jpg" && copied("photo") == "photo (12)");
    CHECK(copied(std::string(251, 'a') + ".txt") == std::string(246, 'a') + " (12).txt");
    // 125 letters of two bytes and one more: the cut goes back to a letter's edge.
    std::string accented = "a";
    for (int k = 0; k < 125; ++k)
        accented += "\xC3\xA9";
    CHECK(copied(accented + ".txt") == accented.substr(0, 245) + " (12).txt");
    CHECK(copied("a." + std::string(253, 'b')) == "a." + std::string(248, 'b') + " (12)");
    CHECK(safeFileName("nul." + std::string(251, 'b')).size() == 255);
}

ULTRA_TEST(aSavedFileReplacesNoneUnasked) {
    const ScratchFile file("ultra_saved_caf\xC3\xA9.txt");
    const std::vector<std::uint8_t> first{'o', 'n', 'e'};
    const std::vector<std::uint8_t> second{'t', 'w', 'o', '\n'};
    std::string error;
    CHECK(saveWhole(file.path(), first, Existing::Refuse, error) == Saved::Yes);
    CHECK(saveWhole(file.path(), second, Existing::Refuse, error) == Saved::Exists);
    CHECK(error.ends_with("already exists") && contentOf(file.path()) == "one");
    CHECK(saveWhole(file.path(), second, Existing::Replace, error) == Saved::Yes);
    CHECK(contentOf(file.path()) == "two\n");
    CHECK(saveWhole(file.path() / "under", first, Existing::Refuse, error) == Saved::Failed);
    CHECK(pathText(pathOf("caf\xC3\xA9")) == "caf\xC3\xA9");
}

// Several programs, or windows, saving under one name at once: one of them has it, whole.
ULTRA_TEST(ofManySavesOfANewFileOneWins) {
    const ScratchFile file("ultra_contended.bin");
    constexpr std::size_t kSavers = 6;
    std::vector<std::vector<std::uint8_t>> contents;
    contents.reserve(kSavers);
    for (std::size_t k = 0; k < kSavers; ++k)
        contents.emplace_back(20'000 + k, static_cast<std::uint8_t>('a' + k));
    std::vector<Saved> saved(kSavers, Saved::Failed);
    std::vector<std::thread> savers;
    savers.reserve(kSavers);
    for (std::size_t k = 0; k < kSavers; ++k)
        savers.emplace_back([&, k] {
            std::string error;
            saved[k] = saveWhole(file.path(), contents[k], Existing::Refuse, error);
        });
    for (std::thread& saver : savers)
        saver.join();
    const auto winners = std::ranges::count(saved, Saved::Yes);
    CHECK(winners == 1);
    if (winners != 1) return;
    const auto winner = std::ranges::find(saved, Saved::Yes) - saved.begin();
    const std::vector<std::uint8_t>& won = contents.at(static_cast<std::size_t>(winner));
    CHECK(contentOf(file.path()) == std::string(won.begin(), won.end()));
}

#if !defined(_WIN32)
// A disk that takes no more, as a limit on a file's size: the old file stays, and nothing partial.
ULTRA_TEST(aSaveTheDiskCannotHoldLeavesTheFolderAsItWas) {
    const std::filesystem::path folder = scratchFolder() / "ultra_full_disk";
    std::filesystem::create_directory(folder);
    const ScratchFile old("ultra_full_disk/old.bin");
    const ScratchFile fresh("ultra_full_disk/new.bin");
    old.write("the old one");
    rlimit before{};
    CHECK(getrlimit(RLIMIT_FSIZE, &before) == 0);
    rlimit small = before;
    small.rlim_cur = 5'000;
    auto* const handler = std::signal(SIGXFSZ, SIG_IGN);
    CHECK(setrlimit(RLIMIT_FSIZE, &small) == 0);
    const std::vector<std::uint8_t> large(50'000, 'x');
    std::string error;
    const Saved replaced = saveWhole(old.path(), large, Existing::Replace, error);
    const Saved made = saveWhole(fresh.path(), large, Existing::Refuse, error);
    CHECK(setrlimit(RLIMIT_FSIZE, &before) == 0);
    std::signal(SIGXFSZ, handler);
    CHECK(replaced == Saved::Failed && made == Saved::Failed);
    CHECK(error.ends_with("was not written whole"));
    CHECK(contentOf(old.path()) == "the old one");
    const std::filesystem::directory_iterator left(folder);
    CHECK(std::distance(begin(left), end(left)) == 1);
}
#endif

ULTRA_TEST(aFileToSendIsReadWholeOrNotAtAll) {
    const ScratchFile file("ultra_to_send.bin");
    std::string error;
    CHECK(!readToSend(file.path(), error) && error.starts_with("file not found"));
    CHECK(!readToSend(file.path().parent_path(), error));
    file.write("some bytes");
    const auto bytes = readToSend(file.path(), error);
    CHECK(bytes && std::string(bytes->begin(), bytes->end()) == "some bytes");
    std::filesystem::resize_file(file.path(), std::uintmax_t{wire::kStreamLimit} + 1);
    CHECK(!readToSend(file.path(), error) && error == "too large to send");
}

ULTRA_TEST(theSettingsLiveUnderTheOperatorsOwnFolder) {
    const auto home = homeFolder();
    const auto settings = settingsFolder();
    CHECK(home.is_absolute() && settings.is_absolute());
    CHECK(settings.filename() == "ProjectUltra");
}

ULTRA_TEST(aNameThatASystemWouldRunIsKnown) {
    for (const char* name :
         {"setup.exe", "photo.jpg.EXE", "run.Bat", "a/b/tool.sh", "x.exe. ", "list.xlsm",
          "Radio.app", "run.tool", "types.ps1xml", "disk.vhdx", "log.xls", "photo.jpg.webloc"})
        CHECK(namesProgram(name));
    for (const char* name : {"photo.jpg", "exe", "notes.txt", "", "schedule.exe.txt", "log"})
        CHECK(!namesProgram(name));
}

}  // namespace ultra::app
