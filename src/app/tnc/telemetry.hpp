#pragma once

// What a host is told unasked: each value when it changes, and that this program is alive
// (docs/design/app.md, The TNC).

#include <cstddef>
#include <optional>
#include <string>

#include "app/station_controller.hpp"
#include "app/tnc/replies.hpp"

namespace ultra::app::tnc {

std::string snrLine(double snr_db);
std::string bitrateLine(const StationSnapshot& station);
// Only what the station measures: a count it does not keep is "none", as is anything without its
// call.
std::string statsLine(const StationSnapshot& station, std::size_t backlog);

class Telemetry {
   public:
    explicit Telemetry(Replies& replies) : replies_(replies) {}

    // A new host, which was told nothing yet.
    void begin(double now);
    void keyed(bool on) { replies_.say(on ? "PTT ON" : "PTT OFF"); }
    // The bytes that wait: a first and a last one at once, between them a few times a second.
    void backlog(std::size_t bytes, double now);
    void look(const StationSnapshot& station, double now);

   private:
    void changed(std::string& told, const std::string& line);

    Replies& replies_;
    double alive_at_ = 0.0;
    std::size_t backlog_ = 0;
    double backlog_at_ = 0.0;
    std::string snr_;
    std::string bitrate_;
    bool busy_ = false;
};

}  // namespace ultra::app::tnc
