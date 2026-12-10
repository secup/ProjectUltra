#pragma once

// The signal bands every waveform builds on, defined once. The in-band MEASUREMENT band (50-2950 Hz,
// the noise-referencing convention) is a different thing and lives in ultra/in_band.hpp.

namespace ultra::band_plan {

struct Band {
    float low_hz;
    float high_hz;
    constexpr float widthHz() const { return high_hz - low_hz; }
};

// The dual chirp a wideband station syncs on and measures the CFO with (PING, CONNECT, burst anchors):
// 300 -> 2700 Hz up, then down. Inside every SSB passband the modem is specified for.
inline constexpr Band kWideChirp{300.0f, 2700.0f};
inline constexpr float kWideChirpDurationMs = 500.0f;

// The 500 Hz chirp (OFDM_NARROW anchors and the narrowband MC-DPSK handshake): 1250 -> 1750 Hz, the
// centre of a 500 Hz CW/data IF filter. Each waveform sets its own sweep time.
inline constexpr Band kNarrowChirp{1250.0f, 1750.0f};

// The silence after each sweep of a dual chirp ([up][gap][down][gap]), every waveform.
inline constexpr float kChirpGapMs = 100.0f;

}  // namespace ultra::band_plan
