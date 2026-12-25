#include "app/tnc/program.hpp"

#include <chrono>
#include <cstddef>
#include <iostream>
#include <memory>
#include <utility>
#include <vector>

#include "app/files.hpp"
#include "app/monitoring.hpp"
#include "app/received_files.hpp"
#include "app/settings_file.hpp"
#include "app/station_controller.hpp"
#include "app/stop_signals.hpp"
#include "app/tnc/server.hpp"
#include "app/tnc/session.hpp"
#include "app/version.hpp"
#include "app/words.hpp"

namespace ultra::app::tnc {

namespace {

void say(const std::string& text) {
    std::cout << clockText(std::chrono::system_clock::now()) << " " << text << "\n" << std::flush;
}

class Program {
   public:
    Program(const Setup& setup, const std::filesystem::path& file, const Machine& machine)
        : setup_(setup),
          station_(setup.settings, machine),
          monitoring_(station_, station_.machine(), callsignsBeside(file)),
          session_(station_, monitoring_, setup.host.received_to, say) {}

    std::string run() {
        std::string error;
        const std::unique_ptr<Server> server =
            Server::open(setup_.host.address, setup_.host.port, session_, say, error);
        if (!server) return error;
        starting_ = !setup_.settings.callsign.empty();
        if (starting_ && !station_.start(error)) return error;
        greet();
        while (goesOn()) {
            server->listen(std::chrono::milliseconds(20), seconds());
            station_.update();
            monitoring_.update();
            session_.update(seconds());
            server->send();
            tell();
        }
        session_.end();
        tell();
        stopDone();
        if (why_.empty() && alarm_) why_ = "ended, radio may be transmitting";
        return why_;
    }

   private:
    static double seconds() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void greet() const {
        const HostPlan& host = setup_.host;
        say("listening at " + host.address + ", commands on port " + std::to_string(host.port) +
            ", data on port " + std::to_string(host.port + 1));
        if (!host.address.starts_with("127.")) say("WARNING: open to other computers, no password");
        if (setup_.settings.callsign.empty()) say("no callsign, waiting for MYCALL");
        if (!setup_.settings.listen_first) say("WARNING: listen_first is off");
    }

    // False once the station is off for good: asked to stop, or by a fault of its own.
    bool goesOn() {
        const Stop asked = stopAsked();
        const Power power = station_.snapshot().power;
        const bool off = power == Power::Off;
        const bool never_on = starting_ && off;
        was_on_ = was_on_ || power == Power::On;
        starting_ = starting_ && power == Power::Connecting;
        if (asked != Stop::No) session_.stationEnds();
        if (asked != Stop::No && monitoring_.on()) monitoring_.finish();
        if (asked != Stop::No && off) return false;
        if (asked == Stop::AtOnce)
            station_.stopAtOnce();
        else if (asked == Stop::Orderly && power != Power::Stopping)
            station_.stop();
        if (asked != told_stop_) say(asked == Stop::AtOnce ? "stopping at once" : "stopping");
        told_stop_ = asked;
        why_ = monitoring_.on() ? "" : monitoring_.fault();
        if (why_.empty() && off && was_on_) why_ = station_.snapshot().fault;
        if (why_.empty() && never_on) why_ = "station did not start";
        return why_.empty();
    }

    // The station's own words, and above all that its radio may be transmitting.
    void tell() {
        for (; notices_ < station_.notices().size(); ++notices_)
            say(station_.notices()[notices_]);
        const StationSnapshot& now = station_.snapshot();
        if (now.may_transmit && !alarm_)
            say("ALARM: radio may be transmitting, unkey it by hand. " + now.alarm);
        if (!now.may_transmit && alarm_) say("radio released");
        alarm_ = now.may_transmit;
    }

    Setup setup_;
    StationController station_;
    Monitoring monitoring_;
    Session session_;
    std::size_t notices_ = 0;
    Stop told_stop_ = Stop::No;
    bool starting_ = false;  // for the first time
    bool was_on_ = false;
    bool alarm_ = false;
    std::string why_;
};

}  // namespace

// The file's settings, if a station can run on them: a callsign may still be the host's to give.
std::optional<Setup> setupOf(const std::filesystem::path& file, std::string& error) {
    SettingsSource source;
    const std::optional<OperatorSettings> read = loadSettings(file, error, &source);
    if (!read) return std::nullopt;
    Setup setup{.settings = hostSettings(*read), .host = {}};
    OperatorSettings named = setup.settings;
    if (named.callsign.empty()) named.callsign = "N0CALL";
    std::optional<HostPlan> host = planHost(named, error, source);
    if (!host) return std::nullopt;
    std::vector<std::string> fields;
    if (!planStation(named, error, source, &fields)) {
        // A setting the file does not have is on no line of it.
        if (!error.starts_with(source.file) && !fields.empty())
            error = source.file + ": " + error + ". Set " + fields.front();
        return std::nullopt;
    }
    setup.host = std::move(*host);
    if (!setup.host.received_to.empty() && !takesFiles(setup.host.received_to, error)) {
        error.insert(0, source.at("received_folder"));
        return std::nullopt;
    }
    return setup;
}

std::string runProgram(const Setup& setup, const std::filesystem::path& file,
                       const Machine& machine) {
    say("ultra_tnc " + std::string(version()) + ", settings " + pathText(file));
    watchStopSignals();
    return Program(setup, file, machine).run();
}

}  // namespace ultra::app::tnc
