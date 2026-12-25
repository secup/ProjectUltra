#pragma once

// The files other stations sent, on their way to received_folder. One that cannot be written waits
// until it can, or the program ends (docs/design/app.md, The TNC).

#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/contact_log.hpp"
#include "app/tnc/replies.hpp"
#include "link/file_stream.hpp"

namespace ultra::app::tnc {

class KeptFiles {
   public:
    KeptFiles(std::filesystem::path folder, const Note& note, Replies& replies)
        : folder_(std::move(folder)), note_(note), replies_(replies) {}

    void take(const LogEntry& entry, double now);
    void update(double now);
    // The next host is not told of the files of this one's calls.
    void hostLeft();
    // The last try.
    void end();

   private:
    struct File {
        link::DeliveredItem item;
        std::string from;
        bool told = true;  // the host is, once it is saved
    };

    void save();

    std::filesystem::path folder_;
    const Note& note_;
    Replies& replies_;
    std::vector<File> waiting_;
    std::string fault_;  // said once
    std::optional<double> next_try_{};
};

}  // namespace ultra::app::tnc
