// How long an idle station leaves its radio alone before it answers a call: the room a CAT command
// has (docs/design/rig.md, When the radio is asked).

#include <cstdint>
#include <cstdio>
#include <optional>

#include "audio/ptt.hpp"
#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rig/radio_use.hpp"
#include "session/call_types.hpp"

namespace ultra::rig {

using namespace engine::station_pair;  // NOLINT(google-build-using-namespace)

namespace {

// A station on `band` that keys as soon as any may: the least room.
engine::StationSettings prompt(const char* callsign, Band band, session::Answering answering) {
    engine::StationSettings settings = settingsFor(callsign, 1);
    settings.band = band;
    settings.short_attempts = 1;
    settings.answering = answering;
    settings.keying.command_latency = 0;
    settings.keying.tx_delay = 0;
    settings.keying.ptt_tail = 0;
    settings.keying.rx_recovery = 0;
    settings.decode_bound = 0;
    return settings;
}

// From the called station's last idle moment to its first key-up.
std::optional<SampleTime> roomBeforeTheAnswer(Band band, session::Answering answering) {
    Station caller(prompt("VE2ABC", band, answering));
    Station called(prompt("W1AW", band, answering));
    Air air{0, 11, 22, kQuiet};
    CHECK(caller.core.call(callsignOf("W1AW")));
    SampleTime idle = -1;
    std::optional<std::uint16_t> taken;  // the Connect accepted
    while (air.at < samplesFromMs(300'000)) {
        if (radioUse(called.core, answering) != RadioUse::Station) idle = air.at;
        step(caller, called, air, air.level);
        for (const engine::StationEvent& event : called.buffer) {
            const auto& incoming = event.incoming;
            if (!incoming || taken == event.seq) continue;
            taken = event.seq;
            CHECK(called.core.acceptCall(incoming->caller, event.seq, incoming->band));
        }
        if (called.core.transmitting()) return air.at - idle;
    }
    return std::nullopt;
}

}  // namespace

// A station that answers at once hears of a short call too late for a command to fit: the radio is
// not asked by itself. One whose operator accepts first answers a whole Connect, and it is.
ULTRA_TEST(onlyACallThatWaitsForItsOperatorLeavesRoomForACommand) {
    for (const Band band : {Band::Wide, Band::Narrow}) {
        const auto at_once = roomBeforeTheAnswer(band, session::Answering::Automatic);
        const auto accepted = roomBeforeTheAnswer(band, session::Answering::Ask);
        CHECK(at_once && accepted);
        if (!at_once || !accepted) return;
        std::printf("  %s: %lld ms at once, %lld ms accepted\n",
                    band == Band::Wide ? "wideband" : "500 Hz",
                    static_cast<long long>(*at_once / kSamplesPerMs),
                    static_cast<long long>(*accepted / kSamplesPerMs));
        CHECK(*at_once < audio::kLongestCommand && *accepted > 2 * audio::kLongestCommand);
    }
}

}  // namespace ultra::rig
