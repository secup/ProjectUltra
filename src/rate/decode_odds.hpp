#pragma once

// The chance a frame read at one robust rung would have decoded at another
// (docs/design/rate.md, Prediction). A frame's soft bits carry its channel's information per
// coded bit, and a code decodes where that clears its threshold, the same on every channel; so
// a frame tells, for each rung of its own modulation, whether it would have decoded there. Across
// modulations its carrier SNR does, through the two waveforms' carrier SNRs at one channel SNR.

#include <array>
#include <cstddef>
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
    {{3}, {0.335, 0.016}, {3.00, 0.26}},  // DQPSK R1/4
}};

// The curves of a robust rung; nullopt for any other code.
std::optional<RobustCurves> robustCurves(RungCode rung);

// The dB added to a frame's carrier SNR read at one robust modem to read it on another's scale:
// row the frame's modem, column the target's, both in phy::kRobustModulations' order (16-FSK,
// DBPSK, DQPSK, spread). Measured on the curves' frames by rate_curves.py's shift (docs/design/
// rate.md, Open: Spread's multipath gain): on AWGN the target's carrier SNR over the channel SNR
// less the source's; on each fading channel the target's own reading less the source's on frames of
// one seed, where the target's decodes are uncertain. Each pair's is the lowest of the four
// channels, the one where the source reads highest against the target, so a reading carried over is
// safe on every channel, as the worst channel's curve is. None on the diagonal (a frame's own
// modulation reads its bit information) and for DBPSK, which carries control frames only.
inline constexpr std::size_t kRobustModems = phy::kRobustModulations.size();
inline constexpr std::array<std::array<std::optional<double>, kRobustModems>, kRobustModems>
    kCarrierShiftDb{{
        {{std::nullopt, std::nullopt, -12.03, -0.49}},  // from 16-FSK: DQPSK Good, spread Good
        {{std::nullopt, std::nullopt, std::nullopt, std::nullopt}},  // from DBPSK
        {{11.53, std::nullopt, std::nullopt, 10.87}},   // from DQPSK: 16-FSK AWGN, spread Good
        {{-0.97, std::nullopt, -14.23, std::nullopt}},  // from spread: 16-FSK Poor, DQPSK Good
    }};

// kCarrierShiftDb's entry from `source` to `target`; none for a pair without one, and for any
// modulation with no robust row (every OFDM one).
std::optional<double> carrierShiftDb(Modulation source, Modulation target);

// The chance `frame` would have decoded at `target`: from its bit information on a rung of its
// own modulation, from its carrier SNR on another (0 when it has none). Both rungs must be robust
// (robustCurves): any other pair, an OFDM reading or an OFDM target, has odds 0 in every build.
double decodeOdds(const FrameReading& frame, RungCode target);

}  // namespace ultra::rate
