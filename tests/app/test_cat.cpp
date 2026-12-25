// A station's radio on CAT: a rigctld of the test's own, on this computer. No serial port is ever
// opened.

#include <string>
#include <vector>

#include "cat_station.hpp"
#include "check.hpp"

namespace ultra::app {

ULTRA_TEST(catKeysTheRadioForATransmissionAndReleasesItAfter) {
    CatStation on;
    CHECK(on.turnOn());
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
    CHECK(!on.turnOn() && !on.station.takeRefusal().empty());
    CHECK(on.station.snapshot().power == Power::Off && !on.rigctld.keyed);
}

// Its VOX keys it, and CAT only asks.
ULTRA_TEST(aRadioKeyedByItsVoxIsNeverKeyedByCat) {
    CatStation on;
    OperatorSettings settings = on.station.settings();
    settings.ptt.kind = audio::PttKind::Vox;
    CHECK(on.station.configure(settings, on.error) && on.turnOn());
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
