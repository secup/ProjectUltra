#include "engine/closed_burst.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/receiver_request.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/chirp_naming.hpp"
#include "sync/chirp.hpp"

namespace ultra::engine {

namespace {

// The last frame decoded of a burst on `band` and accepted, as a peer frame a name is read from:
// its air start, CFO and span. None when no frame of the burst decoded (a descriptor's event is no
// frame).
std::optional<HeardChirp> lastDecoded(Band band, ClosedBurst burst) {
    const std::vector<rx::RxEvent>& events = *burst.events;
    for (std::size_t i = events.size(); i-- > 0;) {
        const rx::RxEvent& event = events[i];
        if (event.kind != rx::RxEventKind::FrameDecoded || (*burst.refused)[i]) continue;
        return HeardChirp{.band = band,
                          .start = event.evidence.start - burst.input_latency,
                          .cfo_hz = event.evidence.cfo_hz,
                          .span_hz = event.evidence.cfo_span_hz};
    }
    return std::nullopt;
}

}  // namespace

bool isDescriptor(const rx::RxEvent& event) {
    return event.kind == rx::RxEventKind::DescriptorDecoded ||
           event.kind == rx::RxEventKind::DescriptorLost;
}

BurstSettled settlementOf(ClosedBurst burst, std::uint32_t rx_burst) {
    const std::vector<rx::RxEvent>& events = *burst.events;
    const std::vector<bool>& refused = *burst.refused;
    const SampleTime input_latency = burst.input_latency;
    assert(!events.empty());
    BurstSettled settled{.rx_burst = rx_burst,
                         .chirp_at = events.front().evidence.start - input_latency,
                         .read_rung = std::nullopt,
                         .descriptor_rung = std::nullopt,
                         .descriptor_epoch = std::nullopt,
                         .decoded = 0,
                         .failed = 0};
    for (std::size_t i = 0; i < events.size(); ++i) {
        const rx::RxEvent& event = events[i];
        if (isDescriptor(event)) {
            if (event.kind == rx::RxEventKind::DescriptorDecoded && event.descriptor) {
                settled.descriptor_rung = event.descriptor->rung;
                settled.descriptor_epoch = event.descriptor->move_epoch;
            }
            continue;
        }
        if (!settled.read_rung) settled.read_rung = rx::rungOfShape(event.modulation, event.code);
        const bool decoded = event.kind == rx::RxEventKind::FrameDecoded && !refused[i];
        ++(decoded ? settled.decoded : settled.failed);
    }
    return settled;
}

std::optional<HeardChirp> nextBurstNamedFrom(Band band, const link::PeerTiming& timing,
                                             ClosedBurst burst, RungCode rung, SampleTime ack_end) {
    const std::optional<HeardChirp> frame = lastDecoded(band, burst);
    if (!frame) return std::nullopt;
    // The burst's chirp reading: its first event's (none on a burst found without a chirp, which
    // names Full).
    const session::PeerReading reading{
        .channel_snr_db = burst.events->front().evidence.channel_snr_db,
        .prior_bound_hz = namedChirpPrior(*frame, ack_end).bound_hz};
    const SampleTime retry =
        missedTurnSamples(band, rung, timing.peer_deaf_after, timing.my_deaf_after);
    if (session::dataChirpFor(band, rung, reading, retry) != sync::ChirpLength::Short)
        return std::nullopt;
    return frame;
}

void closeAck(AckJob& ack) {
    ack.word.type = wire::AckType::Close;
    ack.word.anchor_optional = false;
    ack.word.next_short = false;
    ack.named_from.reset();
}

}  // namespace ultra::engine
