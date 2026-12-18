#pragma once

// When a simulated radio transmits, and when its receiver is deaf. A real radio keys by PTT (a CAT
// command or an RTS/DTR line) or by VOX, and neither is instant:
//
// - PTT: the command reaches the radio command_latency_s after the station asserts it (CAT
//   0.1-0.5 s, RTS/DTR ~1 ms). From then the receiver is deaf; the T/R relay and PA take
//   tx_delay_s (5-30 ms) before audio reaches the air, and audio in that time is lost. Release
//   stops the transmission at once (after the same command latency).
// - VOX: the first non-zero audio sample after silence keys the radio (the modem's idle output is
//   exact digital silence), but the first vox_attack_s of audio never reaches the air. The radio
//   stays keyed vox_hang_s after the last non-zero sample, deaf all that time.
//
// After either releases, the receiver stays deaf rx_recovery_s while the relay returns and the
// receiver settles (~20 ms).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::sim {

enum class KeyingMode : std::uint8_t { Ptt, Vox };

struct KeyingConfig {
    KeyingMode mode = KeyingMode::Ptt;
    double command_latency_s = 0.0;  // PTT only
    double tx_delay_s = 0.015;       // PTT only: IC-7300 ~15 ms, FT-891 ~20 ms
    double vox_attack_s = 0.0;       // VOX only
    double vox_hang_s = 0.0;         // VOX only
    double rx_recovery_s = 0.020;
};

struct KeyState {
    // The transmitter is keyed: T/R in transmit, the receiver muted. On SSB the PA radiates and
    // dissipates only while audio passes (on_air); keyed with no audio, it sends nothing.
    bool keyed;
    bool on_air;         // this sample of the station's audio reaches the air
    bool receiver_deaf;  // the station's receiver hears nothing
};

class Keying {
   public:
    explicit Keying(const KeyingConfig& config);

    // One sample: the station's audio and its PTT line (ignored under VOX).
    KeyState step(float audio, bool ptt);

   private:
    bool keyedThisSample(float audio, bool ptt);
    bool delayedPtt(bool ptt);

    KeyingConfig config_;
    SampleTime tx_delay_;
    SampleTime attack_;
    SampleTime hang_;
    SampleTime recovery_;
    std::vector<std::uint8_t> command_line_;  // the PTT command on its way to the radio
    std::size_t command_head_ = 0;
    SampleTime now_ = 0;
    bool keyed_ = false;
    SampleTime keyed_at_ = 0;
    SampleTime released_at_;
    SampleTime last_audio_ = 0;
};

}  // namespace ultra::sim
