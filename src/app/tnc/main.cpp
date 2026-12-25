// ultra_tnc: the operator's station for a host program, on two TCP ports (docs/design/app.md, The
// TNC).
//
//   ultra_tnc                    the station of the settings file every frontend shares
//   ultra_tnc --settings FILE    of another one
//   ultra_tnc --list             this computer's sound devices and serial ports
//   ultra_tnc --version | --help

#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>

#include "app/card.hpp"
#include "app/files.hpp"
#include "app/program_output.hpp"
#include "app/settings_file.hpp"
#include "app/tnc/program.hpp"
#include "app/version.hpp"

namespace ultra::app::tnc {

namespace {

constexpr std::string_view kUsage =
    "usage: ultra_tnc [--settings FILE | --list | --version | --help]\n"
    "TNC for a host program, by the station's settings file.\n"
    "Ctrl+C: hang up and end. Ctrl+C twice: end at once.\n";

int fail(const std::string& why) {
    std::cerr << "ultra_tnc: " << why << "\n";
    return 1;
}

int run(const std::filesystem::path& file) {
    const ProgramOutput output;
    std::string error;
    if (file.empty()) return fail("no settings folder on this system, use --settings FILE");
    std::error_code ignored;
    if (!std::filesystem::exists(file, ignored)) {
        std::filesystem::create_directories(file.parent_path(), ignored);
        if (!createSettings(file, error)) return fail(error);
        return fail("new settings file " + pathText(file) + ": fill it in and start again");
    }
    const std::optional<Setup> setup = setupOf(file, error);
    if (!setup) return fail(error);
    const std::string why = runProgram(*setup, file, thisMachine());
    return why.empty() ? 0 : fail(why);
}

int list() {
    std::string error;
    const std::optional<std::string> devices = devicesText(error);
    if (!devices) return fail(error);
    std::cout << *devices;
    return 0;
}

}  // namespace

}  // namespace ultra::app::tnc

int main(int argc, char** argv) {
    using namespace ultra::app;
    try {
        const std::string_view asked = argc > 1 ? argv[1] : "";
        if (argc == 1) return tnc::run(usualSettingsFile());
        if (argc == 3 && asked == "--settings") return tnc::run(pathOf(argv[2]));
        if (argc == 2 && asked == "--list") return tnc::list();
        if (argc == 2 && asked == "--version") {
            std::cout << "ultra_tnc " << version() << "\n";
            return 0;
        }
        const bool help = argc == 2 && asked == "--help";
        (help ? std::cout : std::cerr) << tnc::kUsage;
        return help ? 0 : 2;
    } catch (const std::exception& failure) {
        std::cerr << "ultra_tnc: " << failure.what() << "\n";
        return 1;
    }
}
