#pragma once

// How long a transfer's first burst is (link.md, The opening).

#include <cstddef>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "link/turn_timing.hpp"

namespace ultra::engine {

// The most slots an OFDM burst at `first` takes before the peer's first usable word, where one
// burst cannot carry all that is owed: link::kOpeningSlots when one more member there moves fewer
// bytes in its air than the rung rate::connectPick reads from `peer_snr_db` moves in the same time,
// its turns counted; else the whole window, as without a reading. `peer_snr_db` is this station's
// of the peer (its last frame's chirp's channel SNR), `timing` this station's as the sender.
std::size_t openingSlots(Band band, RungCode first, double peer_snr_db, link::PeerTiming timing);

}  // namespace ultra::engine
