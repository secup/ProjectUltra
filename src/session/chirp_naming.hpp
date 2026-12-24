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

// What a station knows of its peer when it names the peer's next chirp: its reading (the chirp's
// channel SNR, rx's FrameEvidence::channel_snr_db) and the bound of the CFO prior its receiver
// would read a Short chirp at (the engine's namedChirpPrior: +inf without one).
struct PeerReading {
    double channel_snr_db;
    double prior_bound_hz;
};

// The chirp a peer's one-bit request names.
constexpr sync::ChirpLength chirpNamed(bool named_short) {
    return named_short ? sync::ChirpLength::Short : sync::ChirpLength::Full;
}

// Short where rate's verdict pays (rate::shortChirpPays): the frame's
// shape `next` missed behind it, at the reading and the prior, costs less in expected retries
// (`retry` each) than the two chirps' difference saves.
sync::ChirpLength chirpFor(Band band, const rx::RobustShape& next, PeerReading reading,
                           SampleTime retry);

// The same verdict for a DATA burst's anchor at `rung`: its frame's shape (an OFDM rung's
// modulation and data code, a robust rung's data shape). Full for an unknown rung.
sync::ChirpLength dataChirpFor(Band band, RungCode rung, PeerReading reading, SampleTime retry);

}  // namespace ultra::session
