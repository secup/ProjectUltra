// StationCore::settled(): what a frontend waits for before it stops the card. Never while the PTT
// line is still up, nor before the radio's release has played out.

#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kPeriod = 480;

// One station alone (Inline), calling a peer that never answers: after its Connect, period by
// period, whether settled() ever came true while the line it last returned was high, or before
// the card passed the release.
struct Run {
    bool settled_with_line_up = false;
    bool settled_early = false;
    bool settled_ever = false;
};

Run callAlone(const audio::KeyingTiming& keying) {
    StationSettings settings{};
    settings.callsign = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    settings.keying = keying;
    settings.decode_bound = 4800;
    settings.seed = 1;
    StationCore core(settings);
    std::vector<float> heard(kPeriod);
    std::vector<float> played(kPeriod);
    (void)core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
    Run run;
    bool keyed = false;
    SampleTime last_audio = -1;
    for (int p = 0; p < 2000 && !(keyed && run.settled_ever); ++p) {
        const SampleTime start = core.now();
        const bool line = core.period(heard, played);
        for (std::size_t i = 0; i < kPeriod; ++i)
            if (played[i] != 0.0F) last_audio = start + static_cast<SampleTime>(i);
        keyed = keyed || line || last_audio >= 0;
        if (!keyed || !core.settled()) continue;
        run.settled_ever = true;
        run.settled_with_line_up = run.settled_with_line_up || line;
        // Its last sample is on the air output_latency after the card took it.
        run.settled_early =
            run.settled_early || core.now() < last_audio + 1 + keying.output_latency;
    }
    return run;
}

}  // namespace

ULTRA_TEST(aStationSettlesOnlyAfterItsLineIsLowAndItsAudioPlayed) {
    // PTT with no command or output latency: the period that releases still returns the line
    // high - the equality case. Then a command latency, and a buffered VOX radio.
    audio::KeyingTiming bare{};
    bare.method = audio::KeyingMethod::Ptt;
    audio::KeyingTiming slow = bare;
    slow.command_latency = 2400;
    slow.tx_delay = 720;
    slow.ptt_tail = 480;
    audio::KeyingTiming vox{};
    vox.method = audio::KeyingMethod::Vox;
    vox.vox_attack = 1440;
    vox.vox_hang = 24000;
    vox.output_latency = 9600;
    for (const audio::KeyingTiming& keying : {bare, slow, vox}) {
        const Run run = callAlone(keying);
        CHECK(run.settled_ever);
        CHECK(!run.settled_with_line_up);
        CHECK(!run.settled_early);
    }
}

}  // namespace ultra::engine
