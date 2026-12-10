// measure_tx_playout: how late a transmission's last sample reaches the output device, against
// AudioEngine's air-end estimate (INV-TX-AIR-END-001). Needs a loopback: a virtual device that
// returns its output as an input (BlackHole on macOS, a loopback/"Stereo Mix"/VB-Cable on
// Windows, snd-aloop on Linux) or a cable from the sound card's output to its input.
//
// It plays tone bursts through AudioEngine (the production output path, the period under test),
// captures the loopback with a small input period, and reports for each burst:
//   - queue->end: when the tone's end was heard after the transmit queue emptied (what the queue
//     rule, the GUI's PTT release until 2026-12-10, missed),
//   - beyond estimate: heard end - AudioEngine::txAirEndNs() (the device's own latency past the
//     one-buffer-ahead model; the PTT tail has to cover it).
// Bursts whose heard length is not the tone's (a loopback glitch) are rejected.
//
// Usage: measure_tx_playout [--device NAME] [--period SAMPLES] [--bursts N]
//   --device  output and input device name (substring), default "BlackHole 2ch"
//   --period  AudioEngine's output period (default: the engine's default)
#include "gui/audio_engine.hpp"

#include <SDL.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace {

constexpr int kFs = 48000;
constexpr double kPi = 3.14159265358979323846;
constexpr double kToneSec = 0.30;
constexpr float kLoud = 0.05f;            // the tone is 0.5 peak; the loopback's silence is digital
constexpr int64_t kEndSilenceNs = 100'000'000;  // the end: 100 ms with nothing above kLoud

int64_t nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct Heard {
    std::mutex m;
    bool in_tone = false;
    bool ended = false;
    int64_t start_ns = 0;
    int64_t end_ns = 0;
} g_heard;

// The input callback: each sample's capture time from the buffer's delivery time (the buffer's
// last sample was recorded just before it was delivered).
void inputCallback(void*, Uint8* stream, int len) {
    const int64_t t = nowNs();
    const float* x = reinterpret_cast<const float*>(stream);
    const int n = len / static_cast<int>(sizeof(float));
    std::lock_guard<std::mutex> lock(g_heard.m);
    for (int i = 0; i < n; ++i) {
        const int64_t ti = t - static_cast<int64_t>(n - 1 - i) * 1'000'000'000LL / kFs;
        const bool loud = std::fabs(x[i]) > kLoud;
        if (loud && !g_heard.in_tone) {
            g_heard.in_tone = true;
            g_heard.start_ns = ti;
        }
        if (loud) g_heard.end_ns = ti;
        if (!loud && g_heard.in_tone && ti - g_heard.end_ns > kEndSilenceNs) {
            g_heard.in_tone = false;
            g_heard.ended = true;
        }
    }
}

int findDevice(int capture, const std::string& sub, std::string* name) {
    const int count = SDL_GetNumAudioDevices(capture);
    for (int i = 0; i < count; ++i) {
        const char* nm = SDL_GetAudioDeviceName(i, capture);
        if (nm && std::strstr(nm, sub.c_str())) {
            *name = nm;
            return i;
        }
    }
    return -1;
}

}  // namespace

int main(int argc, char** argv) {
    std::string device = "BlackHole 2ch";
    int period = 0;
    int bursts = 12;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--device" && i + 1 < argc) device = argv[++i];
        else if (a == "--period" && i + 1 < argc) period = std::atoi(argv[++i]);
        else if (a == "--bursts" && i + 1 < argc) bursts = std::atoi(argv[++i]);
        else {
            std::printf("usage: measure_tx_playout [--device NAME] [--period SAMPLES] [--bursts N]\n");
            return 2;
        }
    }

    ultra::gui::AudioEngine engine;
    if (period > 0) engine.setBufferSize(period);
    if (!engine.initialize()) {
        std::printf("SDL audio did not initialize\n");
        return 1;
    }
    std::string out_name, in_name;
    if (findDevice(0, device, &out_name) < 0 || findDevice(1, device, &in_name) < 0) {
        std::printf("no output and input device named like '%s'\n", device.c_str());
        return 1;
    }
    if (!engine.openOutput(out_name)) {
        std::printf("could not open output '%s'\n", out_name.c_str());
        return 1;
    }
    engine.startPlayback();

    SDL_AudioSpec want{}, have{};
    want.freq = kFs;
    want.format = AUDIO_F32SYS;
    want.channels = 1;
    want.samples = 256;
    want.callback = inputCallback;
    const SDL_AudioDeviceID input = SDL_OpenAudioDevice(in_name.c_str(), 1, &want, &have, 0);
    if (input == 0) {
        std::printf("could not open input '%s': %s\n", in_name.c_str(), SDL_GetError());
        return 1;
    }
    SDL_PauseAudioDevice(input, 0);
    std::printf("output '%s' period %d samples (%.1f ms); input '%s' period %d\n", out_name.c_str(),
                engine.getBufferSize(), 1000.0 * engine.getBufferSize() / kFs, in_name.c_str(),
                have.samples);
    SDL_Delay(1500);  // both streams running

    std::vector<float> tone(static_cast<size_t>(kToneSec * kFs));
    for (size_t i = 0; i < tone.size(); ++i) {
        tone[i] = 0.5f * static_cast<float>(std::sin(2.0 * kPi * 1000.0 * static_cast<double>(i) / kFs));
    }
    std::vector<double> beyond, after_queue;
    int glitched = 0;
    for (int b = 0; b < bursts; ++b) {
        {
            std::lock_guard<std::mutex> lock(g_heard.m);
            g_heard.ended = false;
        }
        engine.queueTxSamples(tone);
        int64_t queue_empty_ns = 0;
        bool heard = false;
        const int64_t deadline = nowNs() + 4'000'000'000LL;
        while (nowNs() < deadline) {
            if (queue_empty_ns == 0 && engine.isTxQueueEmpty()) queue_empty_ns = nowNs();
            {
                std::lock_guard<std::mutex> lock(g_heard.m);
                if (g_heard.ended) {
                    heard = true;
                    break;
                }
            }
            SDL_Delay(1);
        }
        int64_t start_ns, end_ns;
        {
            std::lock_guard<std::mutex> lock(g_heard.m);
            start_ns = g_heard.start_ns;
            end_ns = g_heard.end_ns;
        }
        if (!heard || queue_empty_ns == 0) {
            std::printf("burst %2d: nothing heard (is '%s' a loopback?)\n", b, device.c_str());
            ++glitched;
        } else {
            const double heard_ms = (end_ns - start_ns) / 1e6;
            if (std::fabs(heard_ms - 1000.0 * kToneSec) > 15.0) {
                std::printf("burst %2d: rejected, heard %.1f ms of a %.0f ms tone (loopback glitch)\n", b,
                            heard_ms, 1000.0 * kToneSec);
                ++glitched;
            } else {
                const double q = (end_ns - queue_empty_ns) / 1e6;
                const double e = (end_ns - engine.txAirEndNs()) / 1e6;
                after_queue.push_back(q);
                beyond.push_back(e);
                std::printf("burst %2d: queue->end %6.1f ms, beyond estimate %6.1f ms\n", b, q, e);
            }
        }
        SDL_Delay(static_cast<Uint32>(400 + 37 * b));  // vary the phase against the device period
    }
    SDL_CloseAudioDevice(input);
    if (beyond.empty()) {
        std::printf("RESULT: no clean burst (%d rejected)\n", glitched);
        return 1;
    }
    const auto [qmin, qmax] = std::minmax_element(after_queue.begin(), after_queue.end());
    const auto [emin, emax] = std::minmax_element(beyond.begin(), beyond.end());
    std::printf("RESULT period=%d bursts=%zu rejected=%d: queue->end %.1f..%.1f ms; beyond estimate "
                "%.1f..%.1f ms (the PTT tail must cover the max)\n",
                engine.getBufferSize(), beyond.size(), glitched, *qmin, *qmax, *emin, *emax);
    return 0;
}
