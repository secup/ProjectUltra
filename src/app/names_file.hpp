#pragma once

// The callsigns the monitor remembers, on disk: one a line, the least recently heard first. The
// operator can read it, and change it while nothing monitors.

#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "wire/station.hpp"

namespace ultra::app {

class NamesFile {
   public:
    // Reads the file; none yet is no problem. A line that is no callsign is left out, and the rest
    // kept.
    explicit NamesFile(std::filesystem::path file);

    const std::vector<wire::Callsign>& names() const { return names_; }
    // What could not be read, or is more than the monitor remembers (monitor::Names), in plain
    // words, and where the file was then kept; empty when everything was.
    const std::string& problem() const { return problem_; }

    // Replaces the file whole (saveWhole). One not read or not used whole is first kept under
    // another name, so nothing the operator wrote is lost; where that fails nothing is saved.
    bool save(std::span<const wire::Callsign> names, std::string& error);

   private:
    void read();

    std::filesystem::path file_;
    std::vector<wire::Callsign> names_;
    std::string problem_;
    bool unread_ = false;  // the file on the disk holds something names_ does not
};

}  // namespace ultra::app
