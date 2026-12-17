#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/air_spans.hpp"
#include "sim/keying.hpp"

namespace ultra::sim {

namespace {

// Audio and PTT active over [start, start + length), the keying run for `total` samples: what the
// radio did, as the air records it.
StationAirSpans run(const KeyingConfig& config, SampleTime start, SampleTime length,
                    SampleTime total) {
    Keying keying(config);
    AirSpanRecorder recorder;
    for (SampleTime n = 0; n < total; ++n) {
        const bool active = n >= start && n < start + length;
        const float audio = active ? 0.25f : 0.0f;
        recorder.step(n, keying.step(audio, active), audio);
    }
    return recorder.spans();
}

using Spans = std::vector<AirSpan>;

}  // namespace

ULTRA_TEST(pttKeysAfterTheCommandAndTheRelay) {
    // The audio starts with the PTT, so the command latency and the relay delay clip all of it:
    // the radio keys after the burst has been played and sends only silence.
    const KeyingConfig config{.mode = KeyingMode::Ptt,
                              .command_latency_s = 0.1,
                              .tx_delay_s = 0.015,
                              .rx_recovery_s = 0.02};
    const StationAirSpans spans = run(config, 1000, 4800, 20000);
    const SampleTime key = 1000 + samplesFromSeconds(0.1);
    const SampleTime release = key + 4800;
    CHECK((spans.keyed == Spans{{key, release}}));
    CHECK((spans.on_air == Spans{{key + samplesFromSeconds(0.015), release}}));
    CHECK((spans.clipped == Spans{{1000, 1000 + 4800}}));
    CHECK((spans.deaf == Spans{{key, release + samplesFromSeconds(0.02)}}));
}

ULTRA_TEST(instantPttIsTheLine) {
    const KeyingConfig config{.mode = KeyingMode::Ptt, .tx_delay_s = 0.0, .rx_recovery_s = 0.0};
    const StationAirSpans spans = run(config, 500, 300, 2000);
    CHECK((spans.keyed == Spans{{500, 800}}));
    CHECK((spans.on_air == Spans{{500, 800}}));
    CHECK(spans.clipped.empty());
    CHECK((spans.deaf == Spans{{500, 800}}));
}

ULTRA_TEST(voxLosesItsAttackAndHangs) {
    const KeyingConfig config{
        .mode = KeyingMode::Vox, .vox_attack_s = 0.05, .vox_hang_s = 0.5, .rx_recovery_s = 0.02};
    const StationAirSpans spans = run(config, 2000, 4800, 60000);
    const SampleTime last_audio = 2000 + 4800 - 1;
    const SampleTime released = last_audio + samplesFromSeconds(0.5) + 1;
    const SampleTime attack = samplesFromSeconds(0.05);
    CHECK((spans.keyed == Spans{{2000, released}}));
    CHECK((spans.on_air == Spans{{2000 + attack, released}}));
    CHECK((spans.clipped == Spans{{2000, 2000 + attack}}));
    CHECK((spans.deaf == Spans{{2000, released + samplesFromSeconds(0.02)}}));
}

ULTRA_TEST(voxGapInsideTheHangKeepsTheKey) {
    // Two bursts 0.2 s apart under a 0.5 s hang: one transmission, one attack lost.
    const KeyingConfig config{.mode = KeyingMode::Vox, .vox_attack_s = 0.05, .vox_hang_s = 0.5};
    Keying keying(config);
    AirSpanRecorder recorder;
    const SampleTime burst = 4800;
    const SampleTime gap = samplesFromSeconds(0.2);
    for (SampleTime n = 0; n < 2 * burst + gap; ++n) {
        const bool active = n < burst || n >= burst + gap;
        const float audio = active ? 0.25f : 0.0f;
        recorder.step(n, keying.step(audio, false), audio);
    }
    const SampleTime attack = samplesFromSeconds(0.05);
    CHECK((recorder.spans().on_air == Spans{{attack, 2 * burst + gap}}));
    CHECK((recorder.spans().clipped == Spans{{0, attack}}));
}

ULTRA_TEST(voxIgnoresThePttLine) {
    Keying keying({.mode = KeyingMode::Vox});
    for (int n = 0; n < 100; ++n)
        CHECK(!keying.step(0.0f, true).receiver_deaf);
}

}  // namespace ultra::sim
