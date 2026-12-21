#pragma once

// Which chirp a station names for its peer's next frame (docs/design/rate.md, Short chirps; the
// chirps themselves are sync's, docs/design/sync.md, Short chirps).

#include <array>
#include <span>

#include "base/rung.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/short_read.hpp"

namespace ultra::rate {

// The frames a wideband short chirp loses that the full chirp delivers, by the receiver's reading
// of the sender on the one SNR scale (PEP over the noise in 3 kHz), for the shape of the frame the
// chirp heads. Indexed by the channel's SNR: a fading channel's readings average lower (a mean of
// dB), so a lookup at a reading errs toward the full chirp. Nothing below -6 dB was measured.
struct ExtraMiss {
    double reading_db;
    double share;
};

// Spread's DATA frames (rungs 1 and 2, 160 and 80 blocks): robust_fer's paired --chirp arms, 200
// seeds a point from 92001, dial 7.3 Hz, the short chirp read at a prior on the true offset, the
// worst of the two rungs (whose frames the full chirp always delivers, so the loss is the chirp's)
// and of ITU Good, Moderate and Poor at each SNR (Good at -6 and -3 dB, Moderate at 0, Poor at +3;
// docs/design/rate.md, Short chirps). The prior off the truth by 0.9 or 5.3 Hz (its bound) loses
// the same frames: spread searches its CFO across the prior's span. Read over a 19 Hz bound (the
// widest rx reads at, from 92001 again) it loses no more but at -3 dB, 11 of 200 on Good's rung
// 2, which -3 dB's share takes; over 10 and 19 Hz at -6 dB, the same frames.
inline constexpr std::array<ExtraMiss, 4> kSpreadDataExtraMiss{{
    {.reading_db = -6.0, .share = 0.175},
    {.reading_db = -3.0, .share = 0.055},
    {.reading_db = 0.0, .share = 0.01},
    {.reading_db = 3.0, .share = 0.005},
}};

// DQPSK's DATA frame (rung 3), which reads at the prior's centre: robust_fer's paired --chirp arms
// at the prior a station keeps from the frame before (--prior previous, engine::namedChirpPrior),
// 200 seeds a point from 99001, dial 7.3 Hz, only the frames whose frame before decoded (a station
// names Short only then); the worst of ITU Good, Moderate and Poor at each SNR (Moderate at -3 and
// 0 dB, Good at +3), rounded up: 15 of 91, 11 of 182 and 7 of 185 (rate.md, Short chirps). Net
// of the frames only the short chirp delivers, each channel is within +0.9 points of zero.
inline constexpr std::array<ExtraMiss, 3> kDqpskDataExtraMiss{{
    {.reading_db = -3.0, .share = 0.165},
    {.reading_db = 0.0, .share = 0.0605},
    {.reading_db = 3.0, .share = 0.0379},
}};

// The frame shapes measured behind the short chirp, each with its table. A shape without a row was
// not measured and takes the full chirp: every OFDM rung's, and the short call's frames 3 and 4 (16
// and 24 spread blocks: their lock, drift and CFO grids are not the DATA frames', Codex on cut23).
// Every table holds at any prior rx reads a short chirp's frame at (bound under
// rx::kWideShortPriorLimitHz; past it rx reads at the chirp's own estimate, which none measured):
// spread searches its CFO across the bound and was measured up to 19 Hz, DQPSK reads at the
// prior's centre, the bound sizing nothing it reads.
struct ShortChirpLoss {
    rx::RobustShape shape;
    std::span<const ExtraMiss> table;
};
inline constexpr std::array<ShortChirpLoss, 3> kShortChirpLosses{{
    {.shape = rx::robustDataShape(*rungOfCode(RungCode{1})), .table = kSpreadDataExtraMiss},
    {.shape = rx::robustDataShape(*rungOfCode(RungCode{2})), .table = kSpreadDataExtraMiss},
    {.shape = rx::robustDataShape(*rungOfCode(RungCode{3})), .table = kDqpskDataExtraMiss},
}};

// The measured extra misses of `next`'s frames at `reading_db`: linear between its table's points,
// its last share above them, and every frame (1) below its first, without a reading (NaN) or for
// a shape kShortChirpLosses has no row for.
double shortChirpExtraMiss(const rx::RobustShape& next, double reading_db);

// Whether `next`'s table holds at the prior the station's receiver would read the named frame at,
// by its bound (engine::namedChirpPrior's): the shape has a row and rx reads at that prior (under
// rx::kWideShortPriorLimitHz). NaN: no.
bool shortChirpReadable(const rx::RobustShape& next, double prior_bound_hz);

// Whether the short chirp pays for the peer's next frame, of shape `next` (its modulation and code;
// an OFDM frame's are its rung's modulation and rx::ofdmDataCode): read as its table was measured
// (shortChirpReadable), the frames it loses beyond the full chirp's, at the station's reading of
// that peer, cost less in expected retries than the airtime it saves. reading_db: the peer's last
// frame's chirp (rx's FrameEvidence::channel_snr_db), NaN without one; prior_bound_hz: the bound
// of the prior the station's receiver would read the named frame at, +inf without one; retry_s:
// what a missed frame costs the call (the sender's wait and the full resend); saved_s: the full
// chirp's airtime less the short one's. Without a measurement (the shape's, at that prior, at a
// reading below it, or no reading), never. A band without a short chirp is the caller's
// (sync::hasShortChirp).
bool shortChirpPays(const rx::RobustShape& next, double reading_db, double prior_bound_hz,
                    double retry_s, double saved_s);

}  // namespace ultra::rate
