#pragma once

// The chance a frame read at one robust rung would have decoded at another
// (docs/design/rate.md, Prediction). A frame's soft bits carry its channel's information per
// coded bit, and a code decodes where that clears its threshold, the same on every channel; so
// a frame tells, for each rung of its own modulation, whether it would have decoded there. Across
// modulations its carrier SNR does, through the two waveforms' carrier SNRs at one channel SNR.

#include <array>
#include <optional>

#include "base/rung.hpp"
#include "phy/robust_family.hpp"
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
// frame's bit information, the four channels pooled, and in its carrier SNR, the worst channel's
// (fading moves a frame's carrier threshold by dB).
struct RobustCurves {
    RungCode rung;
    DecodeCurve information;
    DecodeCurve carrier_snr_db;
};

inline constexpr std::array<RobustCurves, 3> kRobustCurves = {{
    {{1}, {0.260, 0.024}, {2.83, 0.75}},  // spread R3/14
    {{2}, {0.500, 0.022}, {8.27, 0.24}},  // 16-FSK R1/2
    {{3}, {0.336, 0.016}, {3.00, 0.26}},  // DQPSK R1/4
}};

// The curves of a robust rung; nullopt for any other code.
std::optional<RobustCurves> robustCurves(RungCode rung);

// The carrier SNR each robust modem's DATA frames read at 0 dB channel SNR on AWGN (the chirp's
// PEP over the noise in 3 kHz), one row per robust modem in phy::kRobustModulations' order: 16-FSK,
// DBPSK, DQPSK, spread. Measured with the curves, the mean over each modem's AWGN frames
// (docs/design/rate.md, The curves). 16-FSK and the spread modem read on 16-FSK's bin (1024
// samples), whose ideal is 18.06 dB (10 log10(3000 x 1024 / 48000)), under it by their peak
// control; DQPSK splits its peak over 8 carriers and averages under it. DBPSK has none: it carries
// control frames only, so rate weighs no DBPSK reading (the connect pick, Open, measures its own).
inline constexpr std::array<std::optional<double>, phy::kRobustModulations.size()>
    kCarrierOverChannelDb{17.41, std::nullopt, 5.88, 17.42};

// `modulation`'s row of kCarrierOverChannelDb; none for a modulation without one (DBPSK, and
// every OFDM modulation, which has no robust row).
std::optional<double> carrierOverChannelDb(Modulation modulation);

// The chance `frame` would have decoded at `target`: from its bit information on a rung of its
// own modulation, from its carrier SNR on another (0 when it has none). Both rungs must be robust
// (robustCurves): any other pair, an OFDM reading or an OFDM target, has odds 0 in every build.
double decodeOdds(const FrameReading& frame, RungCode target);

}  // namespace ultra::rate
