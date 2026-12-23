#pragma once

// Two whole stations over the simulated air, as the sweeps build them (docs/design/tools.md): each
// a StationCore behind its own sim::VirtualCard and radio, told its radio's keying and its card's
// latency. Shared by connect_sweep and transfer_sweep, so both run the same stations.

#include <algorithm>
#include <optional>
#include <span>
#include <string>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sim/if_filter.hpp"
#include "sim/keying.hpp"
#include "sim/path.hpp"

namespace ultra::sweep {

inline constexpr double kPeak = 0.5;         // both radios' PEP, and the modem's transmit peak
inline constexpr double kNoiseSigma = 0.01;  // each receiver's floor; the SNR sets the signal
inline constexpr SampleTime kPttTail = 480;  // the modem holds PTT 10 ms past its audio

// The radios at both ends: B's dial above A's and B's card clock against A's, each off by half in
// opposite directions; VOX with a 500 ms hang, or PTT by CAT. B's side's dials (B, D) may move
// over air time while A's side's hold (sim::StationConfig::dial_change): one radio's clock
// jumping or drifting. Only tests set it; no sweep's command line has it, so no record shows it.
// Both receive through if_filter; the v1 comparison sets it (docs/study/parity).
struct Radios {
    double dial_hz = 0.0;
    double clock_ppm = 0.0;
    bool vox = false;
    sim::DialProfile dial_change{};
    std::optional<sim::IfFilter> if_filter = std::nullopt;
};

SampleTime samplesOf(double seconds);

// When a station's card position `at` was on the air, in seconds from the start: a card whose
// clock runs `clock_ppm` fast plays position k at air sample k / (1 + clock_ppm * 1e-6).
double airSeconds(SampleTime at, double clock_ppm);

// Whether both cards can run clock_ppm apart: each, off by half either way, resamples to the air
// and back, so both steps must stay within the resampler's range (dsp::kMaxStepOffset).
bool clockFits(double clock_ppm);

// awgn (none), good, moderate or poor; nothing for any other name.
std::optional<std::optional<sim::FadingProfile>> fadingOf(const std::string& name);

// The radio both stations use: an IC-7300-like PTT over CAT, or VOX with a 500 ms hang.
sim::KeyingConfig radioKeying(bool vox);

// What the station is told of its radio and card: the same keying, in samples, and the card's
// own buffering each way, read from the card. An IF filter's delay is not in it: no operator
// knows it.
audio::KeyingTiming stationKeying(const sim::KeyingConfig& radio, const sim::CardConfig& card);

// Station A (sign -1) or B (+1) on the air.
sim::StationConfig stationConfig(const Radios& radios, double sign);

// Both ends use the slowest supported station's read costs and event delay.
engine::StationSettings stationSettings(const char* callsign, const sim::StationConfig& config,
                                        std::uint64_t seed);

// A station as the air's card client.
class Station : public sim::CardClient {
   public:
    // Throws for settings no station may run on (validStationSettings), in every build.
    explicit Station(const engine::StationSettings& settings);
    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool more = core.period(heard, played);
        played_samples +=
            std::ranges::count_if(played, [](float sample) { return sample != 0.0F; });
        return more;
    }
    engine::StationCore core;
    SampleTime played_samples = 0;  // the card's output that was not silence: its time keyed
};

}  // namespace ultra::sweep
