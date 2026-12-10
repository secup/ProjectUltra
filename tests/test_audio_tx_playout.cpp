// INV-TX-AIR-END-001: a transmission ends when its last sample is on the air, not when the transmit
// queue empties. The output device plays a callback's buffer one buffer after the callback hands it
// out (SDL double-buffers the device; measured on CoreAudio through a loopback with
// tools/measure_tx_playout: + one period + its position + 15-26 ms of device latency, which the PTT
// tail covers). Until 2026-12-10 both frontends ended the transmission at the queue's end, and the
// GUI dropped PTT 50 ms later: at the default 8192-sample period up to ~275 ms of the transmission
// was still unplayed (BUG-PTT-RELEASE-BEFORE-AIR-END).
//
// The test drives AudioEngine's own output callback body (renderOutput) with its own clock: no
// audio device is opened.
#include "gui/audio_engine.hpp"

#include <cstdint>
#include <cstdio>
#include <vector>

using ultra::gui::AudioEngine;

namespace {

int g_failed = 0;
int g_checks = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_failed;
        std::printf("FAIL: %s\n", what);
    }
}

constexpr int kFs = 48000;
constexpr int kPeriod = 8192;  // the engine's default period (AudioEngine::buffer_size_)

int64_t samplesNs(int64_t samples) { return samples * 1'000'000'000LL / kFs; }

// One device callback at time t: the engine renders a buffer of `n` samples.
std::vector<float> callback(AudioEngine& engine, int64_t t, int n = kPeriod) {
    std::vector<float> out(static_cast<size_t>(n), 1.0f);
    engine.renderOutput(out.data(), n, t);
    return out;
}

void testEndsAtTheAirNotTheQueue() {
    AudioEngine engine;
    const int64_t t0 = 1'000'000'000LL;
    const int len = 10000;  // 8192 in the first callback, 1808 in the second
    engine.queueTxSamples(std::vector<float>(static_cast<size_t>(len), 0.25f));
    check(!engine.isTxPlayedOut(t0), "a queued transmission is not played out");

    const std::vector<float> b1 = callback(engine, t0);
    check(b1.front() == 0.25f && b1.back() == 0.25f, "the first buffer carries the transmission");
    const int64_t t1 = t0 + samplesNs(kPeriod);
    const std::vector<float> b2 = callback(engine, t1);
    check(b2[1807] == 0.25f && b2[1808] == 0.0f, "the second buffer: 1808 samples, then silence");

    // The queue is empty now: the old rule ended the transmission here.
    check(engine.isTxQueueEmpty(), "the queue drained in the second callback");
    // Sample 1807 of the second buffer plays one buffer after its callback, 1808 samples in.
    const int64_t air_end = t1 + samplesNs(kPeriod + 1808);
    check(engine.txAirEndNs() == air_end, "air end = callback + one buffer + the samples handed out");
    check(!engine.isTxPlayedOut(t1 + samplesNs(1)), "not played out when the queue empties");
    check(!engine.isTxPlayedOut(air_end - 1'000'000), "not played out 1 ms before its air end");
    check(engine.isTxPlayedOut(air_end), "played out at its air end");
}

void testDrainAtBufferBoundary() {
    AudioEngine engine;
    const int64_t t0 = 5'000'000'000LL;
    engine.queueTxSamples(std::vector<float>(static_cast<size_t>(kPeriod), 0.5f));
    callback(engine, t0);
    check(engine.isTxQueueEmpty(), "a one-period transmission drains in one callback");
    check(engine.txAirEndNs() == t0 + samplesNs(2 * kPeriod), "a full buffer ends two periods out");
    // The next callback hands out silence: the air end does not move.
    callback(engine, t0 + samplesNs(kPeriod));
    check(engine.txAirEndNs() == t0 + samplesNs(2 * kPeriod), "silence does not move the air end");
}

void testBackToBackTransmissionsExtend() {
    AudioEngine engine;
    const int64_t t0 = 9'000'000'000LL;
    engine.queueTxSamples(std::vector<float>(1000, 0.5f));
    callback(engine, t0);
    const int64_t first_end = engine.txAirEndNs();
    // A reply queued before the first is on the air plays in the next buffer.
    engine.queueTxSamples(std::vector<float>(3000, 0.5f));
    check(!engine.isTxPlayedOut(first_end), "a queued second transmission keeps it keyed");
    const int64_t t1 = t0 + samplesNs(kPeriod);
    callback(engine, t1);
    check(engine.txAirEndNs() == t1 + samplesNs(kPeriod + 3000), "the second transmission's air end");
    check(!engine.isTxPlayedOut(first_end + 1), "keyed past the first transmission's end");
}

void testClearKeepsWhatWasHandedOut() {
    AudioEngine engine;
    const int64_t t0 = 13'000'000'000LL;
    engine.queueTxSamples(std::vector<float>(20000, 0.5f));
    callback(engine, t0);
    engine.clearTxQueue();  // Stop TX: the rest is dropped, the buffer already handed out still plays
    check(engine.isTxQueueEmpty(), "the queue is cleared");
    check(!engine.isTxPlayedOut(t0 + samplesNs(kPeriod)), "the handed-out buffer is still playing");
    check(engine.isTxPlayedOut(t0 + samplesNs(2 * kPeriod)), "played out after the handed-out buffer");
}

void testIdleIsPlayedOut() {
    AudioEngine engine;
    check(engine.isTxPlayedOut(0), "nothing transmitted: played out");
    callback(engine, 1'000'000'000LL);
    check(engine.isTxPlayedOut(1'000'000'000LL), "silence only: played out");
}

}  // namespace

int main() {
    testEndsAtTheAirNotTheQueue();
    testDrainAtBufferBoundary();
    testBackToBackTransmissionsExtend();
    testClearKeepsWhatWasHandedOut();
    testIdleIsPlayedOut();
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 && g_checks > 0 ? 0 : 1;
}
