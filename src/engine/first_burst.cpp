#include "engine/first_burst.hpp"

#include <array>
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
#include "rate/short_answer.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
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

const tx::ShortCallCode& shortCodeAt(Band band, double bit_information) {
    std::array<rate::CodeOption, tx::kShortCallCodes.size()> options{};
    for (std::size_t i = 0; i < options.size(); ++i)
        options[i] = {.info_bits = tx::kShortCallCodes[i].spec.info_bits,
                      .air_bits = tx::kShortCallCodes[i].spec.air_bits};
    return tx::kShortCallCodes.at(rate::shortControlCode(band, bit_information, options));
}

rate::FirstBurstTimes firstBurstTimes(Band band, SampleTime caller_deaf_after,
                                      SampleTime callee_deaf_after, std::size_t members) {
    const RungCode rung = kOfdmRungCodes.front();
    const SampleTime turns = caller_deaf_after + callee_deaf_after + 2 * wire::kReplyGuard;
    SampleTime setup = turns;
    // Frames 3 and 4: one at the code the best reading names, one at the worst's.
    for (const double information : {1.0, 0.0})
        setup += tx::robustFrameSamples(band, tx::kControlModulation,
                                        shortCodeAt(band, information).spec.air_bits,
                                        sync::ChirpLength::Short);
    const SampleTime wait = missedTurnSamples(band, rung, caller_deaf_after, callee_deaf_after) -
                            fullBurstSamples(band, rung);
    return {.setup = setup,
            .member = dataBurstSamples(band, rung, 2) - dataBurstSamples(band, rung, 1),
            .failed = wait + dataBurstSamples(band, rung, members)};
}

std::size_t loneFrameSlots(Band band) {
    return tailFloor(band, kOfdmRungCodes.front(), 1, sync::ChirpLength::Full);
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
        if (slots <= loneFrameSlots(band)) return rung;
        cap = rate::firstBurstCap(
            band, offer.channel_snr_db,
            firstBurstTimes(band, caller_deaf_after, offer.callee_deaf_after, slots));
        if (cap && cap->value >= rung.value) return rung;
    }
    return std::nullopt;
}

rx::FirstContact firstBurstOpener(Band band, RungCode cap, const wire::CalledStation& called) {
    return [called, band,
            cap](std::span<const std::uint8_t> info) -> std::optional<rx::FirstBurst> {
        const std::optional<wire::ControlFrame> frame = wire::openCallBurst(info, called);
        if (!frame) return std::nullopt;
        const auto& head = std::get<wire::CallBurst>(frame->body);
        if (head.rung.value > cap.value || !carries(band, head.rung)) return std::nullopt;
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
