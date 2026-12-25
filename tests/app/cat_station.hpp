#pragma once

// A station whose radio is a rigctld of the test's own, on this computer.

#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/radio_models.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

inline OperatorSettings keyedBy(const rig::FakeRigctld& rigctld) {
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::Cat,
                    .port = "127.0.0.1:" + std::to_string(rigctld.port())};
    settings.radio = std::to_string(rig::kRigctld);
    return settings;
}

struct CatStation {
    rig::FakeRigctld rigctld;
    SimulatedComputer computer{1};
    StationController station{settingsOf(), computer.machine()};
    std::string error;

    OperatorSettings settingsOf() const { return keyedBy(rigctld); }
    // One period of the card; whether the station asks for its radio to be keyed.
    bool period() {
        const std::vector<float> quiet(480, 0.0F);
        std::vector<float> played(480);
        const bool asked = computer.period(quiet, played);
        station.update();
        return asked;
    }
    // Reaches the radio; false when the station is off again.
    bool turnOn() {
        if (!station.start(error)) return false;
        CHECK(within(20.0, [this] {
            station.update();
            return station.snapshot().power != Power::Connecting;
        }));
        return station.snapshot().power == Power::On;
    }
    // The card's periods until the station asks for `keyed`, and the radio has followed.
    bool runUntilKeyed(bool keyed) {
        for (int k = 0; k < 3000; ++k)
            if (period() == keyed) return within(5.0, [&] { return rigctld.keyed == keyed; });
        return false;
    }
};

}  // namespace ultra::app
