#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

namespace ultra::app {

// A file in the system's temporary directory, gone with the test.
class ScratchFile {
   public:
    explicit ScratchFile(const std::string& name)
        : path_(std::filesystem::temp_directory_path() / name) {
        remove();
    }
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
