// ultra_tnc: the operator's station for a host program, on two TCP ports (docs/design/app.md, The
// TNC).
//
//   ultra_tnc                    the station of the settings file every frontend shares
//   ultra_tnc --settings FILE    of another one
//   ultra_tnc --list             this computer's sound devices and serial ports
//   ultra_tnc --version | --help

#include <chrono>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "app/card.hpp"
#include "app/files.hpp"
#include "app/monitoring.hpp"
#include "app/operator_settings.hpp"
#include "app/settings_file.hpp"
#include "app/station_controller.hpp"
#include "app/tnc/server.hpp"
#include "app/tnc/session.hpp"
#include "app/tnc/stop_signals.hpp"
#include "app/version.hpp"
#include "app/words.hpp"

namespace ultra::app::tnc {

namespace {

constexpr std::string_view kUsage =
    "usage: ultra_tnc [--settings FILE | --list | --version | --help]\n"
    "Runs the station of the settings file for a host program. Everything is set in that file.\n"
    "Ctrl+C ends it after the last transmission, and pressed again at once.\n";

void say(const std::string& text) {
    std::cout << clockText(std::chrono::system_clock::now()) << " " << text << "\n" << std::flush;
}

int fail(const std::string& why) {
    std::cerr << "ultra_tnc: " << why << "\n";
    return 1;
}

struct Setup {
    OperatorSettings settings;
    HostPlan host;
};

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
    return setup;
}

class Program {
   public:
    Program(const Setup& setup, const std::filesystem::path& file)
        : setup_(setup),
          station_(setup.settings, thisMachine()),
          monitoring_(station_, station_.machine(), callsignsBeside(file)),
          session_(station_, monitoring_, setup.host.received_to, say) {}

    int run() {
        std::string error;
        const std::unique_ptr<Server> server =
            Server::open(setup_.host.address, setup_.host.port, session_, say, error);
        if (!server) return fail(error);
        if (!setup_.settings.callsign.empty() && !station_.start(error)) return fail(error);
        greet();
        while (goesOn()) {
            server->listen(std::chrono::milliseconds(20), seconds());
            station_.update();
            monitoring_.update();
            session_.update(seconds());
            server->send();
            tell();
        }
        tell();
        stopDone();
        if (why_.empty() && alarm_) why_ = "ended with a radio that may be transmitting";
        return why_.empty() ? 0 : fail(why_);
    }

   private:
    static double seconds() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void greet() const {
        const HostPlan& host = setup_.host;
        say("host commands at " + host.address + " port " + std::to_string(host.port) +
            ", data on port " + std::to_string(host.port + 1));
        if (!host.address.starts_with("127."))
            say("WARNING: other computers can connect and transmit with this station");
        if (setup_.settings.callsign.empty()) say("no callsign is set: the host gives one");
        if (!setup_.settings.listen_first)
            say("listen_first is off: calls go out whoever is on the frequency");
    }

    // False once the station is off for good: asked to stop, or by a fault of its own.
    bool goesOn() {
        const Stop asked = stopAsked();
        const Power power = station_.snapshot().power;
        const bool off = power == Power::Off;
        was_on_ = was_on_ || power == Power::On;
        if (asked != Stop::No && monitoring_.on()) monitoring_.finish();
        if (asked != Stop::No && off) return false;
        if (asked == Stop::AtOnce)
            station_.stopAtOnce();
        else if (asked == Stop::Orderly && power != Power::Stopping)
            station_.stop();
        if (asked != told_stop_) say(asked == Stop::AtOnce ? "stopped at once" : "stopping");
        told_stop_ = asked;
        why_ = monitoring_.on() ? "" : monitoring_.fault();
        if (why_.empty() && off && was_on_) why_ = station_.snapshot().fault;
        return why_.empty();
    }

    // The station's own words, and above all that its radio may be transmitting.
    void tell() {
        for (; notices_ < station_.notices().size(); ++notices_)
            say(station_.notices()[notices_]);
        const StationSnapshot& now = station_.snapshot();
        if (now.may_transmit && !alarm_)
            say("UNKEY THE RADIO BY HAND: it may be transmitting and does not answer. " +
                now.alarm);
        if (!now.may_transmit && alarm_) say("the radio is released");
        alarm_ = now.may_transmit;
    }

    Setup setup_;
    StationController station_;
    Monitoring monitoring_;
    Session session_;
    std::size_t notices_ = 0;
    Stop told_stop_ = Stop::No;
    bool was_on_ = false;
    bool alarm_ = false;
    std::string why_;
};

int run(const std::filesystem::path& file) {
    std::string error;
    if (file.empty()) return fail("this system names no place for settings: use --settings FILE");
    std::error_code ignored;
    if (!std::filesystem::exists(file, ignored)) {
        std::filesystem::create_directories(file.parent_path(), ignored);
        if (!createSettings(file, error)) return fail(error);
        return fail("there were no settings. Fill in " + pathText(file) + " and start again");
    }
    const std::optional<Setup> setup = setupOf(file, error);
    if (!setup) return fail(error);
    say("ultra_tnc " + std::string(version()) + " on " + pathText(file));
    watchStopSignals();
    return Program(*setup, file).run();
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
