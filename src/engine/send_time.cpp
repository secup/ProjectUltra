#include "engine/send_time.hpp"

#include <cmath>
#include <cstddef>
#include <optional>

#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "engine/ofdm_wishes.hpp"
#include "rate/connect_pick.hpp"
#include "rate/finish_time.hpp"
#include "rate/frame_sends.hpp"
#include "rate/ladder_rate.hpp"
#include "tx/signature_tx.hpp"
#include "wire/reply_timing.hpp"
#include "wire/signature.hpp"

namespace ultra::engine {

namespace {

// A short call's, every frame read at the first try: the two signatures, frames 3 and 4, and a
// turn behind each.
SampleTime setupSamples(Band band, link::PeerTiming timing) {
    const SampleTime turns = timing.my_deaf_after + timing.peer_deaf_after + 2 * wire::kReplyGuard;
    return tx::signatureSamples(band, wire::SignatureKind::Call) +
           tx::signatureSamples(band, wire::SignatureKind::Answer) + turns +
           firstBurstTimes(band, timing.my_deaf_after, timing.peer_deaf_after, 1).setup;
}

}  // namespace

std::optional<SendEstimate> expectedSend(Band band, double channel_snr_db, std::size_t stream_bytes,
                                         link::PeerTiming timing) {
    if (stream_bytes == 0) return std::nullopt;
    const OfdmCall call{.band = band,
                        .first = kNoRung,
                        .payload_bytes = stream_bytes,
                        .full_rate = rate::ladderOf([&](RungCode rung) {
                            return fullRate(band, rung, timing.my_deaf_after,
                                            timing.peer_deaf_after);
                        })};
    std::optional<SendEstimate> best;
    for (const Rung& rung : kRungs) {
        const auto sends = rate::connectSends(band, channel_snr_db, rung.code);
        if (!sends || !carries(band, rung.code)) continue;
        const auto each = static_cast<std::size_t>(frameBytes(band, rung.code));
        const double data = rate::finishSeconds(rungBursts(call, rung.code), *sends,
                                                {.fresh = (stream_bytes + each - 1) / each});
        if (std::isfinite(data) && (!best || data < best->data_s))
            best = SendEstimate{.setup_s = secondsFromSamples(setupSamples(band, timing)),
                                .data_s = data,
                                .rung = rung.code};
    }
    return best;
}

}  // namespace ultra::engine
