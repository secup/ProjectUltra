#pragma once

// Which chirp a station names for its peer's next frame (docs/design/rate.md, Short chirps; the
// chirps themselves are sync's, docs/design/sync.md, Short chirps).

#include <array>
#include <span>

#include "base/rung.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rate {

// The frames a wideband short chirp loses that the full chirp delivers, by an SNR on the one scale
// (PEP over the noise in 3 kHz), for the shape of the frame the chirp heads. The station looks a
// table up at its reading of the sender; each table says what it was indexed by.
struct ExtraMiss {
    double reading_db;
    double share;
};

// Spread's DATA frames (rungs 1 and 2, 160 and 80 blocks): robust_fer's paired --chirp arms, 200
// seeds a point from 92001, dial 7.3 Hz, the short chirp read at a prior on the true offset, the
// worst of the two rungs (whose frames the full chirp always delivers, so the loss is the chirp's)
// and of ITU Good, Moderate and Poor at each SNR (Good at -6 and -3 dB, Moderate at 0, Poor at +3;
// docs/design/rate.md, Short chirps). The prior off the truth by 0.9 or 5.3 Hz (its bound) loses
// the same frames: spread searches its CFO across the prior's span. Indexed by the channel's SNR:
// a fading channel's readings average lower (a mean of dB), so a lookup at a reading errs toward
// the full chirp. Nothing below -6 dB was measured.
inline constexpr std::array<ExtraMiss, 4> kSpreadDataExtraMiss{{
    {.reading_db = -6.0, .share = 0.175},
    {.reading_db = -3.0, .share = 0.05},
    {.reading_db = 0.0, .share = 0.01},
    {.reading_db = 3.0, .share = 0.005},
}};

// The short call's frames 3 and 4 on spread at their two codes (tx::kShortCallCodes: 160 bits on
// 224 or 336 air bits, 16 or 24 blocks), as numbers: rate sees neither wire nor tx
// (test_chirp_choice holds them to tx's table).
inline constexpr rx::RobustShape kShortCall224Shape{.modulation = Modulation::Spread,
                                                    .code = {.info_bits = 160, .air_bits = 224}};
inline constexpr rx::RobustShape kShortCall336Shape{.modulation = Modulation::Spread,
                                                    .code = {.info_bits = 160, .air_bits = 336}};

// Frames 3 and 4 at each code: transfer_sweep's station pairs, both stations naming the chirp
// (--named-chirp full and short, #368), 200 seeds from 96001 at -6 to +6 dB on ITU Good, Moderate
// and Poor, dial 7.3 Hz. Indexed by the reading the chirp was named from (3 dB bins): the worst of
// frames 3 and 4 and of the channels with 40 pairs or more, its upper 95 % bound where that
// crosses the 2.7 % a ~30 s fallback allows; at the first reading where the short chirp lost no
// frame the full one delivered, three over the pairs (none in 612 at 224's +6 dB, in 199 at 336's
// +3), held above; each share rounded up (docs/design/rate.md, Short chirps).
inline constexpr std::array<ExtraMiss, 4> kShortCall224ExtraMiss{{
    {.reading_db = -3.0, .share = 0.226},
    {.reading_db = 0.0, .share = 0.090},
    {.reading_db = 3.0, .share = 0.042},
    {.reading_db = 6.0, .share = 0.005},
}};
inline constexpr std::array<ExtraMiss, 5> kShortCall336ExtraMiss{{
    {.reading_db = -9.0, .share = 0.247},
    {.reading_db = -6.0, .share = 0.187},
    {.reading_db = -3.0, .share = 0.128},
    {.reading_db = 0.0, .share = 0.099},
    {.reading_db = 3.0, .share = 0.016},
}};

// The frame shapes measured behind the short chirp, each with its table. A shape without a row was
// not measured and takes the full chirp: DQPSK's (it reads at the prior's centre and loses
// 6-15.5 % more 5.3 Hz off it) and every OFDM rung's.
struct ShortChirpLoss {
    rx::RobustShape shape;
    std::span<const ExtraMiss> table;
};
inline constexpr std::array<ShortChirpLoss, 4> kShortChirpLosses{{
    {.shape = rx::robustDataShape(*rungOfCode(RungCode{1})), .table = kSpreadDataExtraMiss},
    {.shape = rx::robustDataShape(*rungOfCode(RungCode{2})), .table = kSpreadDataExtraMiss},
    {.shape = kShortCall224Shape, .table = kShortCall224ExtraMiss},
    {.shape = kShortCall336Shape, .table = kShortCall336ExtraMiss},
}};

// The measured extra misses of `next`'s frames at `reading_db`: linear between its table's points,
// its last share above them, and every frame (1) below its first, without a reading (NaN) or for
// a shape kShortChirpLosses has no row for.
double shortChirpExtraMiss(const rx::RobustShape& next, double reading_db);

// Whether the short chirp pays for the peer's next frame, of shape `next` (its modulation and code;
// an OFDM frame's are its rung's modulation and rx::ofdmDataCode): the frames it loses beyond the
// full chirp's, at the station's reading of that peer, cost less in expected retries than the
// airtime it saves. reading_db: the peer's last frame's chirp (rx's FrameEvidence::channel_snr_db),
// NaN without one; retry_s: what a missed frame costs the call (the sender's wait and the full
// resend); saved_s: the full chirp's airtime less the short one's. Without a measurement (the
// shape's, or at a reading below it, or no reading), never. A band without a short chirp is the
// caller's (sync::hasShortChirp).
bool shortChirpPays(const rx::RobustShape& next, double reading_db, double retry_s, double saved_s);

}  // namespace ultra::rate
