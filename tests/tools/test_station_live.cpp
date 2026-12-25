// station_live asked to end while it transmits: what reaches its radio's transmit switch.

#include <chrono>
#include <future>
#include <memory>

#include "check.hpp"
#include "running_computer.hpp"
#include "simulated_stations.hpp"
#include "station_live/live.hpp"

namespace ultra::live {

namespace {

// Calls W1AW, which is not there, for longer than the test takes.
struct Calling {
    std::shared_ptr<app::Rig> rig = std::make_shared<app::Rig>();
    std::future<int> run;

    Calling() {
        app::OperatorSettings settings = app::operatorOf("VE2ABC");
        settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "the radio"};
        std::string error;
        Plan plan;
        plan.station = app::planStation(settings, error).value_or(app::StationPlan{});
        CHECK(error.empty());
        plan.call = wire::makeCallsign("W1AW");
        plan.seconds = 600.0;
        run = std::async(std::launch::async,
                         [plan, rig = rig] { return live(plan, app::runningMachine(rig)); });
        CHECK(app::within(30.0, [this] { return rig->keyed.load(); }));
    }
    bool endsWithin(double seconds) const {
        return run.wait_for(std::chrono::duration<double>(seconds)) == std::future_status::ready;
    }
};

}  // namespace

ULTRA_TEST(theFirstSignalLetsTheTransmissionOutAndEnds) {
    Calling on;
    app::requestStop();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(on.rig->keyed);
    CHECK(on.endsWithin(125.0));  // the drain's two minutes and the release
    CHECK(on.run.get() == 0);
    // The short call named nobody, so the Station ID went out behind it.
    CHECK(!on.rig->keyed && on.rig->key_ups == 2);
}

ULTRA_TEST(theSecondSignalCutsItAndReleasesTheRadio) {
    Calling on;
    app::requestStop();
    app::requestStop();
    CHECK(on.endsWithin(5.0));
    CHECK(on.run.get() == 1);  // cut off
    CHECK(!on.rig->keyed && on.rig->key_ups == 1);
}

}  // namespace ultra::live
