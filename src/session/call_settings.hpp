#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "sync/chirp.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// What a caller weighs before its first burst: the cap the answer named, its own stream, that
// answer's chirp as it read it, and when the callee hears again.
struct FirstBurstOffer {
    RungCode cap;
    std::size_t bytes;
    double channel_snr_db;
    SampleTime callee_deaf_after;
};

struct CallSettings {
    wire::Callsign me;
    // The run's seed; each station's back-off and seq stream mixes in its own hash, so stations
    // given one seed still draw apart, and a simulated run replays exactly. A real station seeds
    // from its clock: a call's ACK key holds its seq (wire.md), so a restart on the same seed
    // would give its first call the last run's first key.
    std::uint64_t seed = 0;
    // The band this station calls on (session.md, The call's band). It answers on its caller's.
    Band band = Band::Wide;
    int attempts = 6;  // Connects per call, the first included: at least 1
    // How long after its frames end on the air this station hears again (audio's deafAfterBound):
    // announced, rounded up to 10 ms, in its Connect and ConnectAck. At most 2550 ms.
    SampleTime deaf_after = 0;
    // How late after its not_before a reply's chirp may start: the engine gives
    // kMaxAnswerLateness, the protocol's envelope (tests may give less).
    SampleTime reply_slack = 0;
    // The operator's data rung for its calls, kNoRung or a rung of the catalog: a caller's Connect
    // names it (its forced rung) and an answerer names a Connect's forced rung, else this one.
    // kNoRung, the default: the answerer picks (rate's connect pick), kFirstDataRung where it
    // cannot.
    RungCode data_rung = kNoRung;
    // Short calls tried before the full Connect series (session.md, A short call): 0 here, full
    // only, for session's own tests; a station's default is one (engine::StationSettings). Any
    // short step that fails goes straight to the full Connect.
    int short_attempts = 0;
    // The full rate of a rung (rate's LadderRate entry) given the caller's deaf-after (its Connect
    // or frame 3 announces it; the engine's turn arithmetic): the answerer's pick reads it, rate's
    // connectPick on the call's chirp, long or short. Unset: no pick.
    std::function<double(Band, RungCode, SampleTime caller_deaf_after)> full_rate = nullptr;
    // The engine prices the announced stream with the caller's geometry and both announced
    // deaf-afters. Omit when only the full-rate estimate is available.
    std::function<link::DeliveryCost(Band, RungCode, std::size_t, link::PeerTiming, double)>
        delivery_cost = nullptr;
    // What a lost first DATA burst on a rung costs the call (the engine's: the sender's wait for
    // the ACK that never comes, then the burst again), given the caller's deaf-after: what the
    // answerer names that burst's anchor by (CallControl::nameDataChirp). Unset: the Full anchor.
    std::function<SampleTime(Band, RungCode, SampleTime caller_deaf_after)> first_burst_retry =
        nullptr;
    // Whether a caller may send DATA straight behind this station's answer signature, and up to
    // which rung (rate's firstBurstCap at the engine's times), from the call's chirp SNR and the
    // caller's deaf-after. Unset, or none: the call goes on with frames 3 and 4.
    std::function<std::optional<RungCode>(Band, double channel_snr_db,
                                          SampleTime caller_deaf_after)>
        first_burst_cap = nullptr;
    // The grantee's longest first burst at a rung and the longest answer to it (link::grantSpan),
    // the same at both stations. Unset: this station hands no turn over.
    std::function<link::GrantTiming(Band, RungCode, SampleTime granter_deaf_after,
                                    SampleTime grantee_deaf_after)>
        grant_timing = nullptr;
    // The rung a caller's first burst takes under the answer's offer, or none: frame 3 goes (the
    // engine's chosenFirstBurst). Unset: this station never sends one.
    std::function<std::optional<RungCode>(Band, const FirstBurstOffer&)> first_burst_rung = nullptr;
    // A measurement override, like a forced data rung: the chirp this station names for frames 3
    // and 4 (CallControl::nameChirp), whatever rate would pick, still Full on a band without the
    // short chirp. Unset, the default: rate names them. The first DATA anchor stays rate's.
    std::optional<sync::ChirpLength> named_chirp = std::nullopt;
};

}  // namespace ultra::session
