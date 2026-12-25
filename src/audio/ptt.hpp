#pragma once

// How the radio is keyed besides its VOX (docs/design/audio.md, PTT): a serial port's RTS or DTR
// line, CAT through a running rigctld, or CAT through Hamlib (module rig). A PttSwitch is one such
// command path; PttLine (ptt_line.hpp) drives it from the station's PTT and drops it on every
// fault.

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio {

enum class PttKind : std::uint8_t { Vox, SerialRts, SerialDtr, Rigctld, Cat };

// The station's keying method follows from the operator's choice; there is no second setting.
constexpr KeyingMethod keyingMethodOf(PttKind kind) {
    return kind == PttKind::Vox ? KeyingMethod::Vox : KeyingMethod::Ptt;
}

struct PttConfig {
    PttKind kind = PttKind::Vox;
    std::string port{};              // serial: as listSerialPorts names it
    std::string host = "127.0.0.1";  // rigctld's
    std::uint16_t tcp_port = 4532;
    friend bool operator==(const PttConfig&, const PttConfig&) = default;
};

// Whether `config` and `timing` can key one radio: both VOX, or neither.
constexpr bool keyingAgrees(const PttConfig& config, const KeyingTiming& timing) {
    return keyingMethodOf(config.kind) == timing.method;
}

// The timing of a radio keyed through `kind`, whose slowest command takes `slowest`: how fast one
// may be is not known, so a release is given no credit for being late.
constexpr KeyingTiming keyedThrough(PttKind kind, SampleTime slowest, KeyingTiming timing) {
    timing.method = keyingMethodOf(kind);
    timing.command_latency = kind == PttKind::Vox ? 0 : slowest;
    timing.command_spread = timing.command_latency;
    return timing;
}

// A command latency to start from (KeyingTiming::command_latency) until PttLine::slowestCommand
// has measured one: the line's poll, which an operating system's timer can stretch to 16 ms, and
// for CAT its round trip to the radio, 50-150 ms on common rigs and never a constant.
constexpr SampleTime firstCommandLatency(PttKind kind) {
    switch (kind) {
        case PttKind::Vox:
            return 0;
        case PttKind::SerialRts:
        case PttKind::SerialDtr:
            return samplesFromMs(20);
        case PttKind::Rigctld:
        case PttKind::Cat:
            return samplesFromMs(200);
    }
    return 0;
}

// The longest PttSwitch::set may block, the path's own retries included.
inline constexpr SampleTime kLongestCommand = samplesFromMs(1000);

// One path to the radio's transmit switch, used by one thread.
class PttSwitch {
   public:
    virtual ~PttSwitch() = default;
    // Keys or releases the radio; false when the command did not get through or was refused, and
    // the radio's state is then unknown. Blocks for kLongestCommand at most.
    virtual bool set(bool keyed) = 0;
    // Called over and over while the radio is released and no command is due: a path that also asks
    // the radio about itself does it here, one command a call. A key-up waits for its return, so it
    // blocks only while the station is known to key nothing; kLongestCommand at most.
    virtual void rest() {}
};

// Opens the path with the radio released; none, and `error`, when it cannot. Vox has no path, and
// Cat's is module rig's (rig::Radio::open).
// A serial port is opened with RTS and DTR both low, and stays so but for the line that keys. What
// cannot be promised: between a POSIX open and the first ioctl the driver raises both lines for
// some microseconds to a millisecond, and a USB adapter may pulse them when it is plugged in; an
// interface that keys on such a pulse needs its radio off, or its line set to the other one.
std::unique_ptr<PttSwitch> openPtt(const PttConfig& config, std::string& error);

// The serial ports the system lists, by the name openPtt takes. Listing opens none.
std::vector<std::string> listSerialPorts();

}  // namespace ultra::audio
