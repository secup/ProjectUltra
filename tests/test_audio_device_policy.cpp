// BUG-GUI-AUDIO-OPEN-NO-ENDPOINT-STALL: with no recording endpoint, SDL 2.32 WASAPI blocked the GUI
// render loop 8.0 s per SDL_OpenAudioDevice(NULL, capture). The gate refuses a default open SDL
// already counts as impossible, and AudioEngine reports that failure as "no endpoint" so the GUI
// waits for a device instead of retrying. The zero-endpoint case cannot be produced by SDL's dummy
// driver (it always lists one device per direction), so the rule is pinned on the policy function
// and the AudioEngine wiring on the dummy driver.

#include "gui/audio_device_policy.hpp"
#include "gui/audio_engine.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

using ultra::gui::AudioEngine;
using ultra::gui::AudioOpenGate;
using ultra::gui::gateAudioDeviceOpen;

namespace {

void expect(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

void test_gate_policy() {
    // The stall case: OS default requested, SDL counts zero endpoints.
    expect(gateAudioDeviceOpen("", 0) == AudioOpenGate::NoEndpoint, "empty name, 0 endpoints");
    expect(gateAudioDeviceOpen("Default", 0) == AudioOpenGate::NoEndpoint, "Default, 0 endpoints");
    // Endpoints exist: the OS has a default, open it.
    expect(gateAudioDeviceOpen("", 1) == AudioOpenGate::Attempt, "empty name, 1 endpoint");
    expect(gateAudioDeviceOpen("Default", 3) == AudioOpenGate::Attempt, "Default, 3 endpoints");
    // Backend cannot count (-1): never refuse on missing evidence.
    expect(gateAudioDeviceOpen("Default", -1) == AudioOpenGate::Attempt, "Default, unknown count");
    // A named device is resolved by SDL against its own list (fails at once if absent): not gated.
    expect(gateAudioDeviceOpen("USB Audio CODEC", 0) == AudioOpenGate::Attempt, "named, 0 endpoints");
    // "default" lower-case is a device name to SDL, not our pseudo-entry.
    expect(gateAudioDeviceOpen("default", 0) == AudioOpenGate::Attempt, "lower-case default is a name");
}

void test_engine_wiring_dummy_driver() {
    AudioEngine engine;
    expect(engine.liveDeviceCount(true) == -1, "count is unknown before initialize()");
    expect(engine.initialize(), "SDL dummy audio initializes");
    expect(engine.liveDeviceCount(true) >= 1, "dummy driver lists a capture device");
    expect(engine.liveDeviceCount(false) >= 1, "dummy driver lists a playback device");

    expect(engine.openInput("Default"), "default capture opens when an endpoint exists");
    expect(!engine.lastInputOpenNoEndpoint(), "successful open is not 'no endpoint'");
    engine.closeInput();

    const auto t0 = std::chrono::steady_clock::now();
    const bool opened = engine.openInput("ProjectUltra no such device");
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    expect(!opened, "absent named device does not open");
    expect(!engine.lastInputOpenNoEndpoint(), "absent named device is a device failure, not 'no endpoint'");
    expect(secs < 1.0, "absent named device fails without stalling");

    expect(engine.openOutput("Default"), "default playback opens when an endpoint exists");
    engine.shutdown();
}

}  // namespace

int main() {
    // Deterministic, host-independent devices; must be set before SDL initializes audio.
#ifdef _WIN32
    _putenv_s("SDL_AUDIODRIVER", "dummy");
#else
    setenv("SDL_AUDIODRIVER", "dummy", 1);
#endif
    try {
        test_gate_policy();
        test_engine_wiring_dummy_driver();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << "\n";
        return 1;
    }
    std::cout << "AudioDevicePolicy: all tests passed\n";
    return 0;
}
