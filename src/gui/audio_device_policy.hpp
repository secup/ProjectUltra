#pragma once
#include <string>

namespace ultra {
namespace gui {

// Whether to call SDL_OpenAudioDevice at all (BUG-GUI-AUDIO-OPEN-NO-ENDPOINT-STALL).
//
// SDL_OpenAudioDevice(NULL, ...) asks the backend for the OS default endpoint. When the OS has no
// active endpoint in that direction (USB radio interface unplugged, headset off), SDL 2.32's WASAPI
// backend blocks 8.0 s before failing with "Element not found" (measured; opening a present
// device takes 20 ms). The GUI calls it from the render loop, which also drains RX audio and
// ticks the protocol (INV-GUI-LOOP-001), so each such attempt would freeze the window for 8 s.
//
// SDL already knows: its endpoint list is kept current by hotplug and SDL_GetNumAudioDevices reads
// it at no cost. Zero endpoints means a default open cannot succeed, so it is not attempted.
//
//   requested   device name; "" or "Default" means the OS default (SDL name NULL)
//   live_count  SDL_GetNumAudioDevices() for that direction; -1 means the backend cannot tell,
//               and the open is attempted
//
// A named device is never gated here: SDL resolves a name against its own list and fails at once
// when it is absent, so there is no stall to avoid.
enum class AudioOpenGate {
    Attempt,     // call SDL_OpenAudioDevice
    NoEndpoint,  // the OS has no endpoint in this direction; do not call
};

inline bool isDefaultAudioDeviceName(const std::string& name) {
    return name.empty() || name == "Default";
}

inline AudioOpenGate gateAudioDeviceOpen(const std::string& requested, int live_count) {
    if (isDefaultAudioDeviceName(requested) && live_count == 0) {
        return AudioOpenGate::NoEndpoint;
    }
    return AudioOpenGate::Attempt;
}

}  // namespace gui
}  // namespace ultra
