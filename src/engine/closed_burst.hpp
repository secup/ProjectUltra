#pragma once

// A burst the data receiver closed: what the call trace records of it (Settled), the anchor the
// receiver names for the sender's next burst (session.md, Every later DATA burst's anchor: the one
// naming rule, session/chirp_naming.hpp), and an answer turned into a Close.

#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_receiver.hpp"
#include "engine/receiver_request.hpp"
#include "link/turns.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

// The closed burst's events as rx reported them, `refused` the members wire would not parse, on a
// stream `input_latency` behind the air.
struct ClosedBurst {
    const std::vector<rx::RxEvent>* events;
    const std::vector<bool>* refused;
    SampleTime input_latency;
};

// An OFDM burst's descriptor verdict, decoded or lost: no member.
bool isDescriptor(const rx::RxEvent& event);

// The burst as the call trace records it (Settled): members wire refused count as undecoded, as
// rate counts them.
BurstSettled settlementOf(ClosedBurst burst, std::uint32_t rx_burst);

// The ACK turned into a Close (the transfer ends: a hang-up, a caller that is not the call's): it
// names no next burst, neither its anchor as optional nor its chirp.
void closeAck(AckJob& ack);

// The peer frame the next burst's anchor is named Short from, or none for Full: the burst's last
// decoded frame, when the rule names Short at `rung` (the one the ACK commands, or the sender's
// own) on the burst's chirp reading, at the prior that frame gives the receiver from the ACK's
// latest end (`ack_end`, air time), and at what the burst lost costs the call (missedTurnSamples).
std::optional<HeardChirp> nextBurstNamedFrom(Band band, const link::PeerTiming& timing,
                                             ClosedBurst burst, RungCode rung, SampleTime ack_end);

}  // namespace ultra::engine
