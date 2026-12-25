#pragma once

#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <system_error>

namespace ultra::app {

// This run's own folder in the system's temporary one, gone when it ends: another run on the same
// machine has another.
inline const std::filesystem::path& scratchFolder() {
    struct Folder {
        std::filesystem::path path;
        Folder() {
            std::random_device chance;
            do {
                path = std::filesystem::temp_directory_path() /
                       ("ultra-test-" + std::to_string(chance()));
            } while (!std::filesystem::create_directory(path));  // false: it is there already
        }
        ~Folder() {
            std::error_code ignored;
            std::filesystem::remove_all(path, ignored);
        }
        Folder(const Folder&) = delete;
        Folder& operator=(const Folder&) = delete;
    };
    static const Folder folder;
    return folder.path;
}

// A file in it, gone with the test.
class ScratchFile {
   public:
    explicit ScratchFile(const std::string& name) : path_(scratchFolder() / name) { remove(); }
    ~ScratchFile() { remove(); }
    ScratchFile(const ScratchFile&) = delete;
    ScratchFile& operator=(const ScratchFile&) = delete;
    const std::filesystem::path& path() const { return path_; }
    void write(const std::string& text) const { std::ofstream(path_, std::ios::binary) << text; }

   private:
    void remove() const {
        std::error_code ignored;
        std::filesystem::remove(path_, ignored);
    }
    std::filesystem::path path_;
};

}  // namespace ultra::app
