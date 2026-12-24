// The operator's files: read to be sent, and saved without a surprise.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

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
}

ULTRA_TEST(aSavedFileReplacesNoneUnasked) {
    const ScratchFile file("ultra_saved_caf\xC3\xA9.txt");
    const std::vector<std::uint8_t> first{'o', 'n', 'e'};
    const std::vector<std::uint8_t> second{'t', 'w', 'o', '\n'};
    std::string error;
    CHECK(saveReceived(file.path(), first, Existing::Refuse, error) == Saved::Yes);
    CHECK(saveReceived(file.path(), second, Existing::Refuse, error) == Saved::Exists);
    CHECK(error.ends_with("already exists") && contentOf(file.path()) == "one");
    CHECK(saveReceived(file.path(), second, Existing::Replace, error) == Saved::Yes);
    CHECK(contentOf(file.path()) == "two\n");
    CHECK(saveReceived(file.path() / "under", first, Existing::Refuse, error) == Saved::Failed);
    CHECK(pathText(pathOf("caf\xC3\xA9")) == "caf\xC3\xA9");
}

ULTRA_TEST(aFileToSendIsReadWholeOrNotAtAll) {
    const ScratchFile file("ultra_to_send.bin");
    std::string error;
    CHECK(!readToSend(file.path(), error) && error.starts_with("there is no file at"));
    CHECK(!readToSend(file.path().parent_path(), error));
    file.write("some bytes");
    const auto bytes = readToSend(file.path(), error);
    CHECK(bytes && std::string(bytes->begin(), bytes->end()) == "some bytes");
    std::filesystem::resize_file(file.path(), std::uintmax_t{wire::kStreamLimit} + 1);
    CHECK(!readToSend(file.path(), error) && error == "it is too large to send");
}

ULTRA_TEST(theSettingsLiveUnderTheOperatorsOwnFolder) {
    const auto home = homeFolder();
    const auto settings = settingsFolder();
    CHECK(home.is_absolute() && settings.is_absolute());
    CHECK(settings.filename() == "ProjectUltra");
}

}  // namespace ultra::app
