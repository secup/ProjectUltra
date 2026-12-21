#pragma once

// The chirp a receiver names for the next frame it awaits from its peer (sync.md, the receiver
// names it): one rule for every naming site, the short call's frames and every DATA burst's
// anchor alike.

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::session {

// Short where `band` has a short chirp and rate's verdict pays: the frame's shape `next` missed
// behind it at this station's reading of the peer (`reading_db`, the chirp's channel SNR) costs
// less in expected retries (`retry` each) than the two chirps' difference saves.
sync::ChirpLength chirpFor(Band band, const rx::RobustShape& next, double reading_db,
                           SampleTime retry);

// The same verdict for a DATA burst's anchor at `rung`: its frame's shape (an OFDM rung's
// modulation and data code, a robust rung's data shape). Full for an unknown rung.
sync::ChirpLength dataChirpFor(Band band, RungCode rung, double reading_db, SampleTime retry);

}  // namespace ultra::session
