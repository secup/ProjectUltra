#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/keying.hpp"

namespace ultra::sim {

namespace {

// The samples at which a state flag first rises and first falls again.
struct Span {
    SampleTime begin = -1;
    SampleTime end = -1;
};

struct Trace {
    Span keyed;
    Span on_air;
    Span deaf;
};

void track(Span& span, bool flag, SampleTime n) {
    if (flag && span.begin < 0) span.begin = n;
    if (!flag && span.begin >= 0 && span.end < 0) span.end = n;
}

// Audio (or PTT) active over [start, start + length), the keying run for `total` samples.
Trace run(const KeyingConfig& config, SampleTime start, SampleTime length, SampleTime total) {
    Keying keying(config);
    Trace trace;
    for (SampleTime n = 0; n < total; ++n) {
        const bool active = n >= start && n < start + length;
        const KeyState state = keying.step(active ? 0.25f : 0.0f, active);
        track(trace.keyed, state.keyed, n);
        track(trace.on_air, state.on_air, n);
        track(trace.deaf, state.receiver_deaf, n);
    }
    return trace;
}

}  // namespace

ULTRA_TEST(pttKeysAfterTheCommandAndTheRelay) {
    const KeyingConfig config{.mode = KeyingMode::Ptt,
                              .command_latency_s = 0.1,
                              .tx_delay_s = 0.015,
                              .rx_recovery_s = 0.02};
    const Trace trace = run(config, 1000, 4800, 20000);
    const SampleTime latency = samplesFromSeconds(0.1);
    CHECK(trace.keyed.begin == 1000 + latency && trace.keyed.end == 5800 + latency);
    CHECK(trace.deaf.begin == 1000 + latency);
    CHECK(trace.on_air.begin == 1000 + latency + samplesFromSeconds(0.015));
    CHECK(trace.on_air.end == 1000 + 4800 + latency);
    CHECK(trace.deaf.end == 1000 + 4800 + latency + samplesFromSeconds(0.02));
}

ULTRA_TEST(instantPttIsTheLine) {
    const KeyingConfig config{.mode = KeyingMode::Ptt, .tx_delay_s = 0.0, .rx_recovery_s = 0.0};
    const Trace trace = run(config, 500, 300, 2000);
    CHECK(trace.on_air.begin == 500 && trace.on_air.end == 800);
    CHECK(trace.deaf.begin == 500 && trace.deaf.end == 800);
}

ULTRA_TEST(voxLosesItsAttackAndHangs) {
    const KeyingConfig config{
        .mode = KeyingMode::Vox, .vox_attack_s = 0.05, .vox_hang_s = 0.5, .rx_recovery_s = 0.02};
    const Trace trace = run(config, 2000, 4800, 60000);
    const SampleTime last_audio = 2000 + 4800 - 1;
    const SampleTime released = last_audio + samplesFromSeconds(0.5) + 1;
    CHECK(trace.keyed.begin == 2000 && trace.keyed.end == released);
    CHECK(trace.deaf.begin == 2000);
    CHECK(trace.on_air.begin == 2000 + samplesFromSeconds(0.05));
    CHECK(trace.on_air.end == released);
    CHECK(trace.deaf.end == released + samplesFromSeconds(0.02));
}

ULTRA_TEST(voxGapInsideTheHangKeepsTheKey) {
    // Two bursts 0.2 s apart under a 0.5 s hang: one transmission, one attack lost.
    const KeyingConfig config{.mode = KeyingMode::Vox, .vox_attack_s = 0.05, .vox_hang_s = 0.5};
    Keying keying(config);
    const SampleTime burst = 4800;
    const SampleTime gap = samplesFromSeconds(0.2);
    SampleTime first_on_air = -1;
    bool dropped = false;
    for (SampleTime n = 0; n < 2 * burst + gap; ++n) {
        const bool active = n < burst || n >= burst + gap;
        const KeyState state = keying.step(active ? 0.25f : 0.0f, false);
        if (state.on_air && first_on_air < 0) first_on_air = n;
        dropped = dropped || (first_on_air >= 0 && !state.on_air);
    }
    CHECK(first_on_air == samplesFromSeconds(0.05));
    CHECK(!dropped);
}

ULTRA_TEST(voxIgnoresThePttLine) {
    Keying keying({.mode = KeyingMode::Vox});
    for (int n = 0; n < 100; ++n)
        CHECK(!keying.step(0.0f, true).receiver_deaf);
}

}  // namespace ultra::sim
