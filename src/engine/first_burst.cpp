#include "engine/first_burst.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "engine/data_geometry.hpp"
#include "engine/opening.hpp"
#include "fec/codec.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

RungCode firstBurstRung(Band band, RungCode cap, std::size_t bytes) {
    const auto members = [&](RungCode rung) {
        const auto each = static_cast<std::size_t>(frameBytes(band, rung));
        return (bytes + each - 1) / each;
    };
    if (members(cap) > dataWindow(band, cap)) return cap;
    RungCode best = cap;
    for (const RungCode rung : kOfdmRungCodes)
        if (rung.value < best.value && members(rung) == members(cap)) best = rung;
    return best;
}

rate::FirstBurstTimes firstBurstTimes(Band band, SampleTime caller_deaf_after,
                                      SampleTime callee_deaf_after, std::size_t members) {
    const RungCode rung = kOfdmRungCodes.front();
    const auto chirp =
        sync::hasShortChirp(band) ? sync::ChirpLength::Short : sync::ChirpLength::Full;
    const SampleTime turns = caller_deaf_after + callee_deaf_after + 2 * wire::kReplyGuard;
    SampleTime setup = turns;
    for (const tx::ShortCallCode& code : tx::kShortCallCodes)
        setup += tx::robustFrameSamples(band, tx::kControlModulation, code.spec.air_bits, chirp);
    const SampleTime wait = missedTurnSamples(band, rung, caller_deaf_after, callee_deaf_after) -
                            fullBurstSamples(band, rung);
    return {.setup = setup,
            .member = dataBurstSamples(band, rung, 2) - dataBurstSamples(band, rung, 1),
            .failed = wait + dataBurstSamples(band, rung, members)};
}

namespace {

// The slots a first burst of `bytes` puts on the air at `rung`.
std::size_t firstBurstSlots(Band band, RungCode rung, const session::FirstBurstOffer& offer,
                            SampleTime caller_deaf_after) {
    const std::size_t window = streamWindow(band, rung, offer.bytes);
    const link::PeerTiming timing{caller_deaf_after, offer.callee_deaf_after};
    const link::DeliveryCost burst = link::deliveryCost(
        offer.bytes, senderRungs(band, rung), window, timing, {.full_turn = 0, .member_loss = 0.0});
    return burst.rounds > 1 ? openingSlots(band, rung, offer.channel_snr_db, timing)
                            : burst.last_slots;
}

}  // namespace

std::optional<RungCode> chosenFirstBurst(Band band, const session::FirstBurstOffer& offer,
                                         SampleTime caller_deaf_after) {
    // A lower rung can need more slots, whose loss costs more: each is checked at its own.
    std::optional<RungCode> cap = offer.cap;
    while (cap) {
        const RungCode rung = firstBurstRung(band, *cap, offer.bytes);
        const std::size_t slots = firstBurstSlots(band, rung, offer, caller_deaf_after);
        if (slots <= kWideOfdmLastFrameFloor) return rung;
        cap = rate::firstBurstCap(
            offer.channel_snr_db,
            firstBurstTimes(band, caller_deaf_after, offer.callee_deaf_after, slots));
        if (cap && cap->value >= rung.value) return rung;
    }
    return std::nullopt;
}

bool connectBeatsLateAnswer(Band band, RungCode rung, const link::PeerTiming& timing,
                            SampleTime late_by) {
    // From the burst's end. The path delays both ends' view of the other alike, so it cancels.
    const SampleTime keyed =
        link::afterLatestAnswer(link::replyWindow(0, timing.my_deaf_after),
                                tx::ackShapeFor(rung).rendered_samples, timing.peer_deaf_after);
    const SampleTime read =
        keyed + session::CallControl::longFrameSamples(band) + 2 * wire::kMaxAnswerLateness;
    return read <= link::replyNotBefore(late_by, timing.my_deaf_after);
}

rx::FirstContact firstBurstOpener(Band band, RungCode cap, const wire::CalledStation& called) {
    return [called, band,
            cap](std::span<const std::uint8_t> info) -> std::optional<rx::FirstBurst> {
        const std::optional<wire::ControlFrame> frame = wire::openCallBurst(info, called);
        if (!frame) return std::nullopt;
        const auto& head = std::get<wire::CallBurst>(frame->body);
        if (head.rung.value > cap.value || !bandCarries(band, head.rung)) return std::nullopt;
        const fec::CodeSpec code = rx::dataShapeOf(*rungOfCode(head.rung)).code;
        const std::uint32_t data =
            wire::dataKey(wire::callPairKey(frame->from, called.me, called.key), frame->seq);
        return rx::FirstBurst{
            .from = frame->from,
            .descriptor = {.frames = head.frames,
                           .codewords =
                               static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
                           .rung = head.rung,
                           .full_anchor = true,
                           .window_base = 0,
                           .move_epoch = 0},
            .accepts = [data](std::span<const std::uint8_t> block, const fec::CodeSpec& spec) {
                return rx::isDataCode(spec) && wire::infoBlockAccepts(block, &data);
            }};
    };
}

}  // namespace ultra::engine
