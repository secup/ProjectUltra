// A VOX radio keeps its key through its hang (sim::Keying): a key-down whose lead starts inside
// the last one's hang continues that key and radiates from its first sample; one past it keys
// anew and loses its attack again. The duty meter's span (KeyDownReport::on_air_start) follows.

#include <cstddef>

#include "audio/playout.hpp"
#include "audio/playout_run.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

using playout_run::ones;
using playout_run::play;

namespace {

constexpr SampleTime kAttack = 300;
constexpr SampleTime kHang = 2400;
constexpr std::size_t kLead = 500;  // longer than the attack plus its ramps
constexpr std::size_t kFrames = 800;

KeyingTiming voxWith(SampleTime output_latency, SampleTime attack = kAttack) {
    return {.method = KeyingMethod::Vox,
            .output_latency = output_latency,
            .input_latency = 0,
            .command_latency = 0,
            .tx_delay = 0,
            .ptt_tail = 0,
            .vox_attack = attack,
            .vox_hang = kHang,
            .rx_recovery = 960};
}

// Two key-downs, the frames of the first due at 1200 (lead from 700 to 1200 on the air, frames
// to 2000: the radio hangs to 4400), the second's at `second`: its report and live span.
KeyDownReport secondKeyDown(SampleTime output_latency, SampleTime second) {
    Playout playout(voxWith(output_latency), 2);
    CHECK(playout.submit(ones(1200, kLead + kFrames, kLead)));
    CHECK(playout.submit(ones(second, kLead + kFrames, kLead)));
    play(playout, 32);
    KeyDownReport first{};
    KeyDownReport report{};
    CHECK(playout.takeReport(first) && playout.takeReport(report));
    CHECK(first.on_air_start == 700 + kAttack && first.released == 2000 + kHang);
    CHECK(playout.onAir().start == report.on_air_start);
    CHECK(playout.onAir().end == report.on_air_end);
    return report;
}

}  // namespace

ULTRA_TEST(aLeadInsideTheHangContinuesTheKey) {
    for (const SampleTime latency : {SampleTime{0}, SampleTime{96}}) {
        // Lead from 4399, the hang's last keyed sample: the whole lead radiates.
        const KeyDownReport inside = secondKeyDown(latency, 4399 + kLead);
        CHECK(inside.on_air_start == 4399);
        CHECK(inside.on_air_end == 4399 + kLead + kFrames);
        // Lead from 4400: the radio released; it keys anew and swallows the attack.
        const KeyDownReport past = secondKeyDown(latency, 4400 + kLead);
        CHECK(past.on_air_start == 4400 + kAttack);
    }
}

// A key-down whose audio ended inside its attack still keyed the radio there: one keyed again
// within its hang finishes that attack (on the air at 1100 + 2000), not a new one (2500 + 2000,
// then held to its frames at 4000).
ULTRA_TEST(anUnspentAttackCarriesIntoTheNextKeyDown) {
    Playout playout(voxWith(0, 2000), 2);
    CHECK(playout.submit(ones(1200, 100, 100)));  // a 100-sample tone from 1100: hangs to 3600
    CHECK(playout.submit(ones(4000, 1500 + kFrames, 1500)));  // its lead from 2500
    play(playout, 32);
    KeyDownReport first{};
    KeyDownReport second{};
    CHECK(playout.takeReport(first) && playout.takeReport(second));
    CHECK(first.on_air_start == first.on_air_end);  // ended inside the attack: nothing radiated
    CHECK(second.on_air_start == 3100);
}

}  // namespace ultra::audio
