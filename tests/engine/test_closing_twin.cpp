// A closing call and a station that shares its peer's address (engine.md, Closing): N15TJZU's
// Connect must not end what W1AW is still owed.

#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

ULTRA_TEST(anAddressTwinDoesNotEndAClosingCall) {
    CHECK(wire::hashCallsign(callsignOf("N15TJZU")) == wire::hashCallsign(callsignOf("W1AW")));
    Station a(settingsFor("W1AW", 1));
    Station b(settingsFor("VE2ABC", 2));
    Station twin(settingsFor("N15TJZU", 3));
    Air air{0, 11, 22};
    std::uint64_t noise = 33;
    // The twin hears nobody; B hears it beside A.
    const auto step_all = [&] {
        a.capture(b, air.at, air.noise_a, kQuiet);
        b.capture(a, air.at, air.noise_b, kQuiet);
        twin.deaf_to_peer = true;
        twin.capture(b, air.at, noise, kQuiet);
        for (std::size_t i = 0; i < kPeriod; ++i)
            b.heard[i] +=
                static_cast<float>(kPathGain * twin.airAt(air.at + static_cast<SampleTime>(i) -
                                                          b.keying.input_latency));
        twin.transmit(air.at, twin.core.period(twin.heard, twin.played));
        twin.poll();
        playCaptured(a, b, air);
    };
    const SampleTime limit = samplesFromMs(400'000);
    CHECK(a.core.sendFile(fileOf(1500, 6)) && a.core.call(callsignOf("VE2ABC")));
    while (a.answered == 0 && air.at < limit)
        step_all();
    // B hangs up. A's side is not heard while the twin calls, then its retry is.
    CHECK(b.core.hangUp());
    a.deaf_to_peer = b.deaf_to_peer = true;
    CHECK(twin.core.call(callsignOf("VE2ABC")));
    while (twin.controls_sent.empty() && air.at < limit)
        step_all();
    for (const SampleTime read = air.at + samplesFromMs(1'000); air.at < read;)
        step_all();
    CHECK(b.connected.size() == 1 && !a.saw(StationEventKind::TransferFailed));
    CHECK(twin.core.hangUp());
    a.deaf_to_peer = b.deaf_to_peer = false;
    while (!a.saw(StationEventKind::TransferFailed) && air.at < limit)
        step_all();
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    CHECK(b.connected.size() == 1);
}

}  // namespace ultra::engine
