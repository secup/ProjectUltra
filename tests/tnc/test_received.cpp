// A file from the air whose folder does not take it for a while.

#include <filesystem>
#include <string>
#include <system_error>

#include "app/files.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "scratch.hpp"

namespace ultra::app::tnc {

ULTRA_TEST(aFileItsFolderDoesNotTakeIsKeptUntilItDoes) {
    const std::filesystem::path folder = scratchFolder() / "unplugged";
    const ScratchFile file("map.bin");
    file.write("a file's bytes");
    HostPair pair(Band::Wide, folder);
    pair.connect();
    pair.alpha.send("SENDFILE " + pathText(file.path()));
    CHECK(pair.runUntil(300.0, [&] { return pair.alpha.told("FILE SENT map.bin") == 1; }));
    pair.run(60.0);
    CHECK(pair.bravo.text.find("FILE RECEIVED") == std::string::npos);
    std::ptrdiff_t told = 0;
    for (const std::string& note : pair.bravo.notes)
        told += note.find("not saved") != std::string::npos ? 1 : 0;
    CHECK(told == 1);  // not at every try
    std::filesystem::create_directory(folder);
    CHECK(pair.runUntil(20.0, [&] {
        return pair.bravo.told("FILE RECEIVED 14 " + pathText(folder / "map.bin")) == 1;
    }));
    CHECK(std::filesystem::file_size(folder / "map.bin") == 14);
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
}

}  // namespace ultra::app::tnc
