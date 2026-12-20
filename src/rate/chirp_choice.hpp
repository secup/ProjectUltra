#pragma once

// Which chirp a station names for its peer's next frame (docs/design/rate.md, Short chirps; the
// chirps themselves are sync's, docs/design/sync.md, Short chirps).

#include <array>

namespace ultra::rate {

// The frames a wideband short chirp is missed on beyond the full chirp's, by the receiver's
// reading of the sender on the one SNR scale (PEP over the noise in 3 kHz): chirp_probe, 200
// paired seeds a point, dial 7.3 Hz, each channel's short against its own full chirp, the worst
// of ITU Good, Moderate and Poor at each reading (Poor at every one: short found 158 / 188 / 194
// / 197 of 200, full 199 / 200 / 200 / 200). Nothing below -6 dB was measured.
struct ExtraMiss {
    double reading_db;
    double share;
};
inline constexpr std::array<ExtraMiss, 4> kShortChirpExtraMiss{{
    {.reading_db = -6.0, .share = 0.205},
    {.reading_db = -3.0, .share = 0.06},
    {.reading_db = 0.0, .share = 0.03},
    {.reading_db = 3.0, .share = 0.015},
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
