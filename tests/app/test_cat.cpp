// A station's radio on CAT: a rigctld of the test's own, on this computer. No serial port is ever
// opened.

#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/radio_models.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

struct CatStation {
    rig::FakeRigctld rigctld;
    SimulatedComputer computer{1};
    StationController station{settingsOf(), computer.machine()};
    std::string error;

    OperatorSettings settingsOf() const {
        OperatorSettings settings = operatorOf("VE2ABC");
        settings.ptt = {.kind = audio::PttKind::Cat,
                        .port = "127.0.0.1:" + std::to_string(rigctld.port())};
        settings.radio = std::to_string(rig::kRigctld);
        return settings;
    }
    // One period of the card; whether the station asks for its radio to be keyed.
    bool period() {
        const std::vector<float> quiet(480, 0.0F);
        std::vector<float> played(480);
        const bool asked = computer.period(quiet, played);
        station.update();
        return asked;
    }
    // The card's periods until the station asks for `keyed`, and the radio has followed.
    bool runUntilKeyed(bool keyed) {
        for (int k = 0; k < 3000; ++k)
            if (period() == keyed) return within(5.0, [&] { return rigctld.keyed == keyed; });
        return false;
    }
};

}  // namespace

ULTRA_TEST(catKeysTheRadioForATransmissionAndReleasesItAfter) {
    CatStation on;
    CHECK(on.station.start(on.error));
    CHECK(!on.rigctld.keyed && on.rigctld.ptt == 0);
    CHECK(on.station.call("W1AW", on.error));
    CHECK(on.runUntilKeyed(true) && on.runUntilKeyed(false));
    CHECK(on.station.snapshot().fault.empty());
    CHECK(on.station.snapshot().slowest_command_ms.has_value());
    CHECK(on.runUntilKeyed(true));
    on.station.stopAtOnce();
    CHECK(!on.rigctld.keyed && !on.station.snapshot().may_transmit);
}

ULTRA_TEST(aRadioThatDoesNotAnswerKeepsTheStationOff) {
    CatStation on;
    on.rigctld.silent = true;
    CHECK(!on.station.start(on.error) && !on.error.empty());
    CHECK(on.station.snapshot().power == Power::Off && !on.rigctld.keyed);
}

// Its VOX keys it, and CAT only asks.
ULTRA_TEST(aRadioKeyedByItsVoxIsNeverKeyedByCat) {
    CatStation on;
    OperatorSettings settings = on.station.settings();
    settings.ptt.kind = audio::PttKind::Vox;
    CHECK(on.station.configure(settings, on.error) && on.station.start(on.error));
    CHECK(on.rigctld.reads > 0);
    CHECK(on.station.call("W1AW", on.error));
    bool sent = false;
    for (int k = 0; k < 300; ++k) {
        on.period();
        sent = sent || on.station.snapshot().transmitting;
    }
    CHECK(sent && on.station.snapshot().power == Power::On);
    CHECK(!on.station.snapshot().slowest_command_ms);
    on.station.stopAtOnce();
    CHECK(on.rigctld.key_commands == 0);
}

}  // namespace ultra::app
