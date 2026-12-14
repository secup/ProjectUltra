#pragma once

// An OFDM burst as it goes on the air (docs/design/link.md, The OFDM burst; M5 slice 1): the
// anchor (the geometry's dual chirp), then the members back to back, at the places
// sync::ofdmBurstPlaces gives (rx reads them there). Slice 1 sends no descriptor.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"

namespace ultra::tx {

// Where a rendered burst's frames lie: sync's places, shifted by the band filter's precursor, and
// the rendered key-down's length (its tail counted once). link keys the ACK from `total`.
struct OfdmBurstLayout {
    sync::OfdmBurstPlaces places;
    std::size_t lead;   // the anchor's first sample in the rendered burst: the filter's precursor
    std::size_t total;  // the rendered key-down: lead + places.end() + the filter's tail
};

// A burst of `members` frames of `member`'s shape at its geometry's held band (ofdmBand at
// ofdmBandTransitionHz): the filter's precursor and tail are its taps' halves.
OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members);

struct OfdmBurst {
    std::vector<float> samples;
    OfdmBurstLayout layout;
};

// The burst at `peak` (its analytic envelope's largest value, within kLimitTolerance): the anchor
// in `order`, then one member per entry of `airs` (each tables.shape's air bits, packed as
// fec::Codec::encode writes them), at the geometry's held band and the rung's held clip and limit
// (ofdmClip). Member 0 renders with the chirp (ofdmKeyDown), the rest alone (ofdmFrameOnAir), and
// assembleMembers joins them with every chirp and LTS a reference. `rung` names the clip; it must
// be an OFDM rung of tables.shape's geometry.
// A join whose limiter ran out of runs (LimitOutcome::reached false) keeps a PEP over `peak`;
// holdPeak then brings the whole burst down by one common gain (Codex on 3df290a3).
OfdmBurst ofdmBurst(const phy::OfdmTables& tables, RungCode rung,
                    std::span<const std::vector<std::uint8_t>> airs, sync::ChirpOrder order,
                    double peak);

// The common gain a key-down takes when its envelope (envelopePeak) is over `peak`: every sample
// scaled by peak / that envelope, so references and data keep their ratio, nothing moves and the
// length holds; audio at or under `peak` is left as it is. Returns the gain applied (1 if none).
double holdPeak(std::vector<float>& audio, double peak);

}  // namespace ultra::tx
