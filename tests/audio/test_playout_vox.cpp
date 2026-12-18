// A VOX radio keeps its key through its hang (sim::Keying): a key-down whose lead starts inside
// the last one's hang, or at its release, continues that key and radiates from its first sample;
// one past it keys anew and loses its attack again. The duty meter's span (on_air_start) is held
// against the radio model fed the very air Playout played: equal on flat audio, and never later
// when a ramp's zero sample moves the radio's edge (ties meter the longer span).

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "audio/playout_run.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/keying.hpp"

namespace ultra::audio {

using playout_run::ones;
using playout_run::play;
using playout_run::Run;

namespace {

constexpr SampleTime kAttack = 300;
constexpr SampleTime kHang = 2400;
constexpr std::size_t kLead = 500;  // longer than the attack plus its ramps
constexpr std::size_t kFrames = 800;
constexpr SampleTime kRecovery = 960;

KeyingTiming voxWith(SampleTime output_latency, SampleTime attack = kAttack) {
    return {.method = KeyingMethod::Vox,
            .output_latency = output_latency,
            .input_latency = 0,
            .command_latency = 0,
            .tx_delay = 0,
            .ptt_tail = 0,
            .vox_attack = attack,
            .vox_hang = kHang,
            .rx_recovery = kRecovery};
}

// The radio's first radiated sample at or after card position `from`, in air time: the radio model
// fed every sample Playout played, one persistent instance.
SampleTime radioFirstRadiated(const Run& run, SampleTime from, SampleTime output_latency) {
    sim::Keying radio(
        sim::KeyingConfig{.mode = sim::KeyingMode::Vox,
                          .vox_attack_s = static_cast<double>(kAttack) / 48'000.0,
                          .vox_hang_s = static_cast<double>(kHang) / 48'000.0,
                          .rx_recovery_s = static_cast<double>(kRecovery) / 48'000.0});
    for (std::size_t t = 0; t < run.air.size(); ++t) {
        const bool on_air = radio.step(run.air[t], false).on_air;
        if (static_cast<SampleTime>(t) >= from && on_air && run.air[t] != 0.0F)
            return static_cast<SampleTime>(t) + output_latency;
    }
    return -1;
}

struct Second {
    KeyDownReport report{};
    SampleTime radio = -1;  // the radio model's first radiated sample of it
};

// Two key-downs, the frames of the first due at 1200 (lead from 700 to 1200 on the air, frames to
// 2000: the radio hangs to 4400), the second's lead from `lead` on the air; its first sample zero
// when `ramp_zero`.
Second secondKeyDown(SampleTime output_latency, SampleTime lead, bool ramp_zero = false) {
    Playout playout(voxWith(output_latency), 2);
    CHECK(playout.submit(ones(1200, kLead + kFrames, kLead)));
    KeyDown next = ones(lead + static_cast<SampleTime>(kLead), kLead + kFrames, kLead);
    if (ramp_zero) {
        std::vector<float> audio(kLead + kFrames, 1.0F);
        audio[0] = 0.0F;
        next.audio = std::make_unique<KeyDownAudio>(std::move(audio));
    }
    CHECK(playout.submit(std::move(next)));
    const Run run = play(playout, 32);
    KeyDownReport first{};
    Second out;
    CHECK(playout.takeReport(first) && playout.takeReport(out.report));
    CHECK(first.on_air_start == 700 + kAttack && first.released == 2000 + kHang);
    CHECK(playout.onAir().start == out.report.on_air_start);
    CHECK(playout.onAir().end == out.report.on_air_end);
    out.radio = radioFirstRadiated(run, lead - output_latency, output_latency);
    return out;
}

}  // namespace

ULTRA_TEST(aLeadInsideTheHangContinuesTheKey) {
    for (const SampleTime latency : {SampleTime{0}, SampleTime{96}}) {
        // Lead from 4399, the hang's last keyed sample, and from 4400, the release itself: the
        // radio never unkeys, and the whole lead radiates.
        for (const SampleTime lead : {SampleTime{4399}, SampleTime{4400}}) {
            const Second inside = secondKeyDown(latency, lead);
            CHECK(inside.report.on_air_start == lead && inside.radio == lead);
            CHECK(inside.report.on_air_end == lead + static_cast<SampleTime>(kLead + kFrames));
        }
        // Lead from 4401: the radio released at 4400; it keys anew and swallows the attack.
        const Second past = secondKeyDown(latency, 4401);
        CHECK(past.report.on_air_start == 4401 + kAttack && past.radio == 4401 + kAttack);
    }
}

// A lead whose first sample is a ramp's zero, at the release: the radio drops for that sample and
// keys again on the next, losing an attack, while the meter keeps the key. The meter may count
// more than the radio radiates, never less.
ULTRA_TEST(aRampZeroAtTheReleaseNeverShortensTheMeteredSpan) {
    for (const SampleTime latency : {SampleTime{0}, SampleTime{96}}) {
        for (const SampleTime lead : {SampleTime{4399}, SampleTime{4400}, SampleTime{4401}}) {
            const Second second = secondKeyDown(latency, lead, true);
            CHECK(second.radio >= 0 && second.report.on_air_start <= second.radio);
        }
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
