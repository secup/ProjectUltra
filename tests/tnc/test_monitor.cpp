// MONITOR: a host's station that only listens, and where it saves what it reads.

#include <filesystem>
#include <string>
#include <system_error>

#include "app/files.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "scratch.hpp"
#include "three_stations.hpp"

namespace ultra::app::tnc {

ULTRA_TEST(aListeningHostHearsACallAndSavesItsFile) {
    const std::filesystem::path folder = scratchFolder() / "overheard";
    std::filesystem::create_directory(folder);
    ThreeStations on;
    Host host(HostPair::taken(on.c, hostOperator("K1ABC", Band::Wide)), {});
    const auto run = [&](double seconds, auto done) {
        return on.runUntil(seconds, [&] {
            host.look(secondsFromSamples(on.air.now()));
            return done();
        });
    };
    const auto never = [] { return false; };
    host.send("LISTEN ON");
    host.send("MONITOR ON");
    host.send("CONNECT K1ABC W1AW");
    host.send("MONITOR SAVE " + pathText(folder / "none"));
    host.send("MONITOR SAVE " + pathText(folder));
    CHECK(!run(0.5, never));
    CHECK(host.story() == "OK | OK | WRONG | WRONG | OK" && host.monitoring.on());
    CHECK(std::filesystem::is_empty(folder));
    host.forget();
    std::string error;
    CHECK(on.a.sendFile("W1AW", "notes.txt", bytesOf("overheard"), error));
    CHECK(on.a.call("W1AW", error));
    const auto saved = folder / "notes.txt";
    CHECK(run(200.0, [&] { return std::filesystem::exists(saved); }));
    CHECK(!run(1.0, never));
    CHECK(host.text.starts_with("MONITOR ") && host.told("PTT ON") == 0);
    CHECK(host.text.find("VE2ABC to ") != std::string::npos);
    CHECK(host.text.find("saved as " + pathText(saved)) != std::string::npos);
    host.forget();
    host.send("MONITOR SAVE OFF");
    host.send("MONITOR OFF");
    CHECK(!run(0.5, never));
    CHECK(host.told("OK") == 2 && !host.monitoring.on());
    CHECK(!on.c.settings().monitor_save && on.c.snapshot().power == Power::On);
    CHECK(on.c.answering() == session::Answering::Automatic);
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
}

}  // namespace ultra::app::tnc
