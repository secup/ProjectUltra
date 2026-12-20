#pragma once

// Where an OFDM burst's frames sit (docs/design/link.md, The OFDM burst): the anchor (the dual
// chirp), the descriptor, then the members back to back. tx renders a burst at these places and
// rx reads it at them, so both take them from here and neither restates the arithmetic. Offsets
// count from the chirp's first sample on the sender's clock; the receiver scales them by the
// session's clock ratio. The band filter's lead and tail are tx's and lie outside them.

#include <cstddef>

#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"

namespace ultra::sync {

struct OfdmBurstPlaces {
    std::size_t anchor_samples;      // the dual chirp: both sweeps and both gaps
    std::size_t descriptor_samples;  // the descriptor's frame; 0 for a burst without one
    std::size_t member_samples;      // one member: phy's frame, its LTS pair included
    std::size_t members;

    // Member k's first LTS sample, from the chirp's first sample.
    constexpr std::size_t memberStart(std::size_t k) const {
        return anchor_samples + descriptor_samples + k * member_samples;
    }
    // The last member's end: where the burst's frames end, before the filter's tail.
    constexpr std::size_t end() const { return memberStart(members); }
};

// The band of an OFDM geometry's anchor chirp: the 500 Hz geometry's, or the wideband one.
Band ofdmChirpBand(const phy::OfdmGeometry& geometry);
// The anchor's chirp on an OFDM geometry at `length`: chirpOf(ofdmChirpBand(geometry), length), so
// a short anchor exists only where the band has a short chirp (wideband).
const ChirpGeometry& ofdmChirp(const phy::OfdmGeometry& geometry,
                               ChirpLength length = ChirpLength::Full);

// The dual chirp's length as dualChirp renders it, either order.
std::size_t anchorSamples(const ChirpGeometry& anchor);

// A burst of `members` frames of `member`'s shape, after its geometry's anchor at `anchor` length
// and a descriptor of `descriptor_samples` (phy::frameSamples of the descriptor's shape, or 0
// without one).
OfdmBurstPlaces ofdmBurstPlaces(const phy::OfdmShape& member, std::size_t members,
                                std::size_t descriptor_samples,
                                ChirpLength anchor = ChirpLength::Full);
// The same burst without its anchor (S7, a chirpless burst: link.md, The anchor): the descriptor
// first, offsets from its first sample. rx finds it by its LTS pair (LtsSearch).
OfdmBurstPlaces ofdmChirplessPlaces(const phy::OfdmShape& member, std::size_t members,
                                    std::size_t descriptor_samples);

}  // namespace ultra::sync
