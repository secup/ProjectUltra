#pragma once

// Which chirp a station names for its peer's next frame (docs/design/rate.md, Short chirps; the
// chirps themselves are sync's, docs/design/sync.md, Short chirps).

#include <array>

namespace ultra::rate {

// The frames a wideband short chirp loses that the full chirp delivers, by the receiver's reading
// of the sender on the one SNR scale (PEP over the noise in 3 kHz): robust_fer's paired --chirp
// arms, 200 seeds a point from 92001, dial 7.3 Hz, the short chirp read at a prior on the true
// offset, rungs 1 and 2 (whose frames the full chirp always delivers, so the loss is the chirp's),
// the worst of ITU Good, Moderate and Poor at each SNR (Good at -6 and -3 dB, Moderate at 0, Poor
// at +3; docs/design/rate.md, Short chirps). The prior off the truth by 0.9 or 5.3 Hz (its bound)
// loses the same frames on those rungs at -3 and 0 dB. Indexed by the channel's SNR: a fading
// channel's readings average lower (a mean of dB), so a lookup at a reading errs toward the full
// chirp. Nothing below -6 dB was measured.
struct ExtraMiss {
    double reading_db;
    double share;
};
inline constexpr std::array<ExtraMiss, 4> kShortChirpExtraMiss{{
    {.reading_db = -6.0, .share = 0.175},
    {.reading_db = -3.0, .share = 0.05},
    {.reading_db = 0.0, .share = 0.01},
    {.reading_db = 3.0, .share = 0.005},
}};

// kShortChirpExtraMiss at `reading_db`: linear between its points, its last share above them, and
// every frame (1) below its first or without a reading (NaN).
double shortChirpExtraMiss(double reading_db);

// Whether the short chirp pays for the peer's next frame: the frames it loses beyond the full
// chirp's, at the station's reading of that peer, cost less in expected retries than the airtime
// it saves. reading_db: the peer's last frame's chirp (rx's FrameEvidence::channel_snr_db), NaN
// without one; retry_s: what a missed frame costs the call (the sender's wait and the full
// resend); saved_s: the full chirp's airtime less the short one's. Without a reading, or below
// the lowest measured one, never. A band without a short chirp is the caller's
// (sync::hasShortChirp).
bool shortChirpPays(double reading_db, double retry_s, double saved_s);

}  // namespace ultra::rate
