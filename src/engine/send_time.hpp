#pragma once

// How long a send should take, told before it is made (engine.md, The expected time).

#include <cstddef>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "link/turns.hpp"

namespace ultra::engine {

struct SendEstimate {
    double setup_s = 0.0;  // from the call's first sample to the first DATA
    double data_s = 0.0;   // from there to the last byte's receipt
    RungCode rung = kNoRung;
};

// What a call that carries `stream_bytes` should take on a channel that reads `channel_snr_db`
// (rx::FrameEvidence::channel_snr_db: StationStatus::heard_snr_db, of an earlier call or of this
// one). None without a reading or bytes, or where no rung's frame ever gets through. The
// size is that of the encoded stream (link::encodeItem); a short call's callsign item is added
// here.
std::optional<SendEstimate> expectedSend(Band band, double channel_snr_db, std::size_t stream_bytes,
                                         link::PeerTiming timing);

}  // namespace ultra::engine
