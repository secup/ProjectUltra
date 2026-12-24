#pragma once

// Which chirp a station names for its peer's next frame (docs/design/rate.md, Short chirps; the
// chirps themselves are sync's, docs/design/sync.md, Short chirps).

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <span>

#include "base/band.hpp"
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

// An OFDM burst behind the short anchor. What it loses beyond the full anchor is the anchor: a
// missed chirp loses the burst. Its lock is worse too, but does not place the burst: the
// descriptor's LTS pair does (sync::LtsPlacement; placed by the chirp alone, Poor lost up to 1
// frame in 5 more). Its members are read at the station's prior from the frame before, its LTS
// correcting within the bound, as behind the full one; a fade is the same either way. So the share
// is the short chirp's own measured miss at +3 dB: chirp_probe (sync.md, Short chirps), the 0.125 s
// sweep found 199 and 197 of 200 on Good and Poor, 3 of 200 the worst. It is held above, and below
// 3 dB, unmeasured, an OFDM burst keeps the full anchor. Against a lost burst's retry (some 20 s)
// it pays at once: whole calls at 3 to 10 dB are faster for it (rate.md, Short chirps).
inline constexpr std::array<ExtraMiss, 1> kOfdmAnchorExtraMiss{{
    {.reading_db = 3.0, .share = 0.015},
}};

// The same at 500 Hz, behind its own short anchor: chirp_probe, 200 seeds a point from 27910001,
// what the short chirp misses beyond the full one, the worst of ITU Good, Moderate and Poor (Good
// at each; sync.md, Short chirps). The lock of either length spreads inside the prefix's spare
// half.
inline constexpr std::array<ExtraMiss, 3> kNarrowOfdmAnchorExtraMiss{{
    {.reading_db = -3.0, .share = 0.025},
    {.reading_db = 0.0, .share = 0.02},
    {.reading_db = 3.0, .share = 0.005},
}};

// Spread's DATA frames at 500 Hz: robust_fer's paired --chirp arms at the prior a station keeps
// from the frame before, behind a 1250-1750 Hz IF filter, 200 seeds a point from 27940001, dial 7.3
// Hz; the worst of the two rungs and of ITU Good, Moderate and Poor at each SNR (10 of 200 at -6
// dB, 2 at -3; none of 200 at 0 is taken as one). The longer sweep finds what wideband's misses.
inline constexpr std::array<ExtraMiss, 3> kNarrowSpreadDataExtraMiss{{
    {.reading_db = -6.0, .share = 0.05},
    {.reading_db = -3.0, .share = 0.01},
    {.reading_db = 0.0, .share = 0.005},
}};

// The short call's frames 3 and 4, whose shape their code gives: 160 information bits in 224 or 336
// (16 or 24 spread blocks). robust_fer --control short-chirp: frame 3 at first contact, behind each
// chirp on one draw, at the prior the station keeps from the call signature it decoded before; 200
// seeds a point from 81001, dial 7.3 Hz, clocks 100 ppm; the worst of ITU Good, Moderate and Poor
// at each SNR, rounded up. None of 200 lost is taken as one (336 at +3 dB); none was lost at 10 dB
// at either code (docs/design/rate.md, Short chirps).
inline constexpr std::array<ExtraMiss, 3> kShortCall224ExtraMiss{{
    {.reading_db = -3.0, .share = 0.164},
    {.reading_db = 0.0, .share = 0.066},
    {.reading_db = 3.0, .share = 0.01},
}};
inline constexpr std::array<ExtraMiss, 3> kShortCall336ExtraMiss{{
    {.reading_db = -3.0, .share = 0.0602},
    {.reading_db = 0.0, .share = 0.0153},
    {.reading_db = 3.0, .share = 0.005},
}};

// The same at 500 Hz, whose short call takes the 336-bit code alone (rate::shortControlCode): 200
// seeds a point from 27950001 behind a 1250-1750 Hz IF filter, rounded up (15 of 187 at -3 dB and 5
// of 191 at 0; at +3 the worst of +3 and +10 dB, 2 of 198). Most of these are the fades' luck,
// which the next frame's other start draws again: net of the frames only the short chirp delivers,
// no channel loses.
inline constexpr std::array<ExtraMiss, 3> kNarrowShortCall336ExtraMiss{{
    {.reading_db = -3.0, .share = 0.0803},
    {.reading_db = 0.0, .share = 0.0262},
    {.reading_db = 3.0, .share = 0.0102},
}};

// The frame shapes behind the short chirp, each with its table: one row per DATA rung
// (rx::dataShapeOf: spread's and DQPSK's measured frames, OFDM's anchor), then the short call's two
// (tx::shortCallCode). A shape without a row takes the full chirp. Every table holds at any prior
// rx reads a short chirp's frame at (bound under rx::kWideShortPriorLimitHz; past it rx reads at
// the chirp's own estimate, which none measured): spread searches its CFO across the bound and was
// measured up to 19 Hz, DQPSK and OFDM read at the prior's centre (OFDM's LTS correcting within the
// bound).
struct ShortChirpLoss {
    rx::RobustShape shape;
    std::span<const ExtraMiss> table;
};

// A rung's table: OFDM's anchor, or its robust modulation's measured frames.
constexpr std::span<const ExtraMiss> shortChirpTableOf(const Rung& rung) {
    if (isOfdm(rung)) return kOfdmAnchorExtraMiss;
    if (rung.modulation == Modulation::Spread) return kSpreadDataExtraMiss;
    assert(rung.modulation == Modulation::Dqpsk);
    return kDqpskDataExtraMiss;
}

inline constexpr std::array<ShortChirpLoss, kRungs.size() + 2> kWideShortChirpLosses = [] {
    std::array<ShortChirpLoss, kRungs.size() + 2> rows{};
    for (std::size_t k = 0; k < kRungs.size(); ++k)
        rows[k] = {.shape = rx::dataShapeOf(kRungs[k]), .table = shortChirpTableOf(kRungs[k])};
    rows[kRungs.size()] = {
        .shape = {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 224}},
        .table = kShortCall224ExtraMiss};
    rows[kRungs.size() + 1] = {
        .shape = {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 336}},
        .table = kShortCall336ExtraMiss};
    return rows;
}();

// 500 Hz's: one row per DATA rung the band carries, then the short call's one code.
inline constexpr std::size_t kNarrowRungs = static_cast<std::size_t>(
    std::ranges::count_if(kRungs, [](const Rung& rung) { return carries(Band::Narrow, rung); }));
inline constexpr std::array<ShortChirpLoss, kNarrowRungs + 1> kNarrowShortChirpLosses = [] {
    std::array<ShortChirpLoss, kNarrowRungs + 1> rows{};
    std::size_t k = 0;
    for (const Rung& rung : kRungs)
        if (carries(Band::Narrow, rung.code))
            rows[k++] = {.shape = rx::dataShapeOf(rung),
                         .table = isOfdm(rung)
                                      ? std::span<const ExtraMiss>(kNarrowOfdmAnchorExtraMiss)
                                      : std::span<const ExtraMiss>(kNarrowSpreadDataExtraMiss)};
    rows[k] = {
        .shape = {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 336}},
        .table = kNarrowShortCall336ExtraMiss};
    return rows;
}();

// The measured extra misses of `next`'s frames at `reading_db`: linear between its table's points,
// its last share above them, and every frame (1) below its first, without a reading (NaN) or for
// a shape `band` has no row for.
double shortChirpExtraMiss(Band band, const rx::RobustShape& next, double reading_db);

// Whether `next`'s table holds at the prior the station's receiver would read the named frame at,
// by its bound (engine::namedChirpPrior's): the shape has a row and, wideband, rx reads at that
// prior (under rx::kWideShortPriorLimitHz). At 500 Hz any prior: past the short chirp's own 2 Hz
// bound rx reads at the chirp's estimate, whose errors (1.3 Hz rms on Poor) and bound the LTS
// corrects as it does the full chirp's. NaN or infinite: no.
bool shortChirpReadable(Band band, const rx::RobustShape& next, double prior_bound_hz);

// What the choice weighs: a missed frame's cost to the call (the sender's wait and the full
// resend) and the full chirp's airtime less the short one's.
struct ChirpTrade {
    double retry_s;
    double saved_s;
};

// Whether the short chirp pays for the peer's next frame, of shape `next` (its modulation and code;
// an OFDM frame's are its rung's modulation and rx::ofdmDataCode): read as its table was measured
// (shortChirpReadable), the frames it loses beyond the full chirp's, at the station's reading of
// that peer, cost less in expected retries than the airtime it saves. reading_db: the peer's last
// frame's chirp (rx's FrameEvidence::channel_snr_db), NaN without one; prior_bound_hz: the bound
// of the prior the station's receiver would read the named frame at, +inf without one. Without a
// measurement (the shape's, at that prior, at a reading below it, or no reading), never.
bool shortChirpPays(Band band, const rx::RobustShape& next, double reading_db,
                    double prior_bound_hz, ChirpTrade trade);

}  // namespace ultra::rate
