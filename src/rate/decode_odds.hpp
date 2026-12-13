#pragma once

// The chance a frame read at one robust rung would have decoded at another
// (docs/design/rate.md, Prediction). A frame's soft bits carry its channel's information per
// coded bit, and a code decodes where that clears its threshold, the same on every channel; so
// a frame tells, for each rung of its own modulation, whether it would have decoded there. Across
// modulations its carrier SNR does, through the two waveforms' carrier SNRs at one channel SNR.

#include <array>
#include <optional>

#include "base/rung.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rate {

// One frame as rate needs it, from rx's FrameEvidence: the rung it was read at, its soft bits'
// information per coded bit, its carrier SNR (-inf: none) and whether it decoded.
struct FrameReading {
    RungCode rung;
    double bit_information;
    double carrier_snr_db;
    bool decoded;
};

// The reading of one of rx's frame events under a chirp whose mark names `rung`: only an event
// read as that rung's data shape (a data frame decoded at it, or one every shape refused, which
// rx reports as the named burst's shape). Another shape's event (a control frame, or a frame read
// at another modulation, whose carrier SNR is on another scale) gives nullopt: its measurements
// are not the rung's, and its decode carried nothing at the rung (Codex on the rate branch).
std::optional<FrameReading> readingOf(const rx::RxEvent& event, RungCode rung);

// A decode probability that rises through x50 over `width`: 1 / (1 + e^(-(x - x50) / width)).
struct DecodeCurve {
    double x50;
    double width;
    double at(double x) const;
};

// A robust rung's decode curves, measured on the data frame (480 information bits) through
// rx::RobustReceiver, 90 frames per point on AWGN and ITU Good, Moderate and Poor
// (docs/design/rate.md, The curves): in the frame's bit information, where the four channels
// agree (pooled), and in its carrier SNR, where they do not (the worst channel's).
struct RobustCurves {
    RungCode rung;
    DecodeCurve information;
    DecodeCurve carrier_snr_db;
};

inline constexpr std::array<RobustCurves, 3> kRobustCurves = {{
    {{1}, {0.304, 0.014}, {5.48, 0.30}},
    {{2}, {0.545, 0.024}, {8.85, 0.50}},
    {{3}, {0.332, 0.014}, {2.65, 0.25}},
}};

// The curves of a robust rung; nullopt for any other code.
std::optional<RobustCurves> robustCurves(RungCode rung);

// The carrier SNR a robust modulation's frames read at 0 dB channel SNR on AWGN (the chirp's PEP
// over the noise in 3 kHz): 16-FSK keeps its whole peak power in one bin; DQPSK splits it over
// 8 carriers (9.0 dB) and averages 2.6 dB under its peak after peak control. Measured, as the
// curves (docs/design/rate.md). NaN for any other modulation.
double carrierOverChannelDb(Modulation modulation);

// The chance `frame` would have decoded at `target`: from its bit information on a rung of its
// own modulation, from its carrier SNR on another (0 when it has none). Both rungs must be robust
// (robustCurves): any other pair, an OFDM reading or an OFDM target, has odds 0 in every build.
double decodeOdds(const FrameReading& frame, RungCode target);

}  // namespace ultra::rate
