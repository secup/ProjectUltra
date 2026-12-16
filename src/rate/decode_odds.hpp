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

// A robust rung's decode curves, measured on the data frame (480 information bits) through a
// station's rx::RobustReceiver and read budget, 90 frames per point on AWGN and ITU Good, Moderate
// and Poor (docs/design/rate.md, The curves; tools/robust_fer/rate_curves.py fits them): in the
// frame's bit information and in its carrier SNR, the four channels pooled under a uniform prior
// (each channel's frames weighted alike), so the odds are calibrated over the channels rather
// than safe on the worst (an overrated rung costs a failed try, then the controller's wait; an
// underrated one is never tried).
struct RobustCurves {
    RungCode rung;
    DecodeCurve information;
    DecodeCurve carrier_snr_db;
};

inline constexpr std::array<RobustCurves, 3> kRobustCurves = {{
    {{1}, {0.264, 0.024}, {1.54, 1.54}},  // spread R3/14
    {{2}, {0.464, 0.033}, {4.82, 1.07}},  // spread R3/7
    {{3}, {0.334, 0.015}, {2.07, 0.40}},  // DQPSK R1/4
}};

// The curves of a robust rung; nullopt for any other code.
std::optional<RobustCurves> robustCurves(RungCode rung);

// The dB added to the carrier SNR of a frame read at one robust modulation to read it on
// another's scale: one entry per ordered pair of the robust rungs' modulations (a pair of one
// modulation reads bit information). Measured by rate_curves.py's shift on the curves' frames,
// every frame of each modulation pooled (docs/design/rate.md, Carrying a reading over): on AWGN
// the target's carrier SNR over the channel SNR less the source's; on each fading channel the
// target's own reading less the source's on frames of one seed, where the target's decodes are
// uncertain. Each is the mean of the four channels', the curves' uniform prior.
struct CarrierShift {
    Modulation source;
    Modulation target;
    double db;
};

inline constexpr std::array<CarrierShift, 2> kCarrierShiftDb = {{
    {Modulation::Spread, Modulation::Dqpsk, -12.96},
    {Modulation::Dqpsk, Modulation::Spread, 11.37},
}};

// kCarrierShiftDb's entry from `source` to `target`; none for any other pair.
std::optional<double> carrierShiftDb(Modulation source, Modulation target);

// The chance `frame` would have decoded at `target`: from its bit information on a rung of its
// own modulation, from its carrier SNR on another (0 when it has none). Both rungs must be robust
// (robustCurves): any other pair, an OFDM reading or an OFDM target, has odds 0 in every build.
double decodeOdds(const FrameReading& frame, RungCode target);

}  // namespace ultra::rate
