#include "engine/data_geometry.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/units.hpp"
#include "link/arq.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "sync/burst_places.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

std::size_t capacityOf(Band band, RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(band, rung)));
}

// A robust rung's catalog entry, on a band that carries it.
const Rung& robustRung(Band band, RungCode code) {
    const Rung* rung = rungOfCode(code);
    assert(rung != nullptr && !isOfdm(*rung) && carries(band, *rung));
    (void)band;
    return *rung;
}

std::optional<rx::OfdmDataShape> ofdmData(Band band, RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    assert(entry != nullptr);
    if (!isOfdm(*entry)) return std::nullopt;
    const std::optional<rx::OfdmDataShape> data = rx::ofdmDataShape(phy::ofdmOf(band), rung);
    assert(data.has_value());
    return data;
}

}  // namespace

std::size_t dataBlockBytes(Band band, RungCode rung) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return fec::infoBytes(data->code);
    return rx::kDataInfoBits / 8;
}

SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members, bool anchored,
                            sync::ChirpLength chirp) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return static_cast<SampleTime>(
            tx::ofdmBurstLayout(data->shape, members, true, anchored, chirp).total);
    const rx::RobustShape shape = rx::robustDataShape(robustRung(band, rung));
    return tx::robustBurstSamples(band, shape.modulation, shape.code.air_bits, members, chirp);
}

SampleTime chirpToEndSamples(Band band, RungCode rung, std::size_t members,
                             sync::ChirpLength chirp) {
    const SampleTime burst = dataBurstSamples(band, rung, members, true, chirp);
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return burst - static_cast<SampleTime>(tx::ofdmBurstLayout(data->shape, 1, true).lead);
    return burst;
}

SampleTime chirpToEndSamples(Band band, RungCode rung) {
    return chirpToEndSamples(band, rung, dataWindow(band, rung));
}

std::optional<std::size_t> announcedMembers(const rx::RxEvent& head) {
    if (head.kind != rx::RxEventKind::DescriptorDecoded || !head.descriptor) return std::nullopt;
    return head.descriptor->frames;
}

SampleTime heardChirpToEnd(Band band, RungCode rung, std::size_t members, double clock_ratio,
                           sync::ChirpLength chirp) {
    const SampleTime nominal = chirpToEndSamples(band, rung, members, chirp);
    return static_cast<SampleTime>(std::llround(static_cast<double>(nominal) * clock_ratio));
}

SampleTime anchorStart(const rx::FrameEvidence& evidence, Band band) {
    if (evidence.acquired != rx::Acquired::Structure) return evidence.start;
    const double anchor =
        static_cast<double>(sync::anchorSamples(sync::ofdmChirp(phy::ofdmOf(band))));
    return evidence.start - static_cast<SampleTime>(std::llround(anchor * evidence.clock_ratio));
}

rx::ReplyWindow chirplessWindow(Band band, SampleTime ack_end, SampleTime deaf_after,
                                SampleTime input_latency) {
    const link::ReplyWindow window = link::replyWindow(ack_end, deaf_after);
    const tx::OfdmDescriptorShape descriptor = tx::ofdmDescriptorShape(phy::ofdmOf(band));
    const auto lead =
        static_cast<SampleTime>(tx::ofdmBurstLayout(descriptor.shape, 1, true, false).lead);
    return {.from = window.earliest + lead + input_latency,
            .to = window.latest + lead + input_latency};
}

std::size_t dataWindow(Band band, RungCode rung) {
    assert(carries(band, rung) && dataBurstSamples(band, rung, 1) <= kMaxBurstSamples);
    std::size_t window = 1;
    while (window < link::kMaxWindow &&
           dataBurstSamples(band, rung, window + 1) <= kMaxBurstSamples)
        ++window;
    return window;
}

std::size_t tailFloor(Band band, RungCode rung, std::size_t due, sync::ChirpLength chirp) {
    const std::size_t window = dataWindow(band, rung);
    if (!isOfdm(*rungOfCode(rung))) return window;
    if (band == Band::Narrow) return std::min(due, window);
    if (due > 1) return std::min(kWideOfdmTailFloor, window);
    return chirp == sync::ChirpLength::Short ? 1 : std::min(kWideOfdmLastFrameFloor, window);
}

std::size_t streamWindow(Band band, RungCode rung, std::size_t payload_bytes) {
    const std::size_t window = dataWindow(band, rung);
    const bool unknown =
        payload_bytes == 0 || payload_bytes >= std::numeric_limits<std::uint16_t>::max();
    if (unknown || band != Band::Wide || !isOfdm(*rungOfCode(rung))) return window;
    const RungCode lowest = kOfdmRungCodes.front();
    const std::size_t each = capacityOf(band, lowest);
    const std::size_t frames = (payload_bytes + each - 1) / each;
    return std::min(window,
                    std::max(frames, tailFloor(band, lowest, frames, sync::ChirpLength::Full)));
}

link::SenderRungs senderRungs(Band band, RungCode first) {
    return {
        .first = first,
        .capacity = [band](RungCode rung) { return capacityOf(band, rung); },
        .tail = {
            .burst = [band](RungCode rung,
                            std::size_t slots) { return dataBurstSamples(band, rung, slots); },
            .ack = [band](RungCode rung) { return tx::ackShapeFor(band, rung).rendered_samples; },
            .floor =
                [band](RungCode rung, std::size_t due, bool short_chirp) {
                    return tailFloor(
                        band, rung, due,
                        short_chirp ? sync::ChirpLength::Short : sync::ChirpLength::Full);
                }},
        .band = band,
    };
}

SampleTime fullBurstSamples(Band band, RungCode rung) {
    return dataBurstSamples(band, rung, dataWindow(band, rung));
}

rx::BurstExpectation burstExpectation(Band band, RungCode rung) {
    return {.member = rx::robustDataShape(robustRung(band, rung)),
            .members = dataWindow(band, rung)};
}

rx::OfdmBurstExpectation ofdmBurstExpectation(Band band, RungCode rung, sync::ChirpOrder order,
                                              wire::StationHash to,
                                              const rate::OfdmReducer* reducer) {
    // tx's one definition of the descriptor, on the call's geometry.
    const tx::OfdmDescriptorShape descriptor = tx::ofdmDescriptorShape(phy::ofdmOf(band));
    return {.geometry = &phy::ofdmOf(band),
            .descriptor_shape = descriptor.shape,
            .descriptor_code = descriptor.code,
            .settled_rung = rung,
            .window = dataWindow(band, rung),
            .from = wire::kNoStation,
            .to = to,
            .order = order,
            .accepts = {},
            .reducer = reducer};
}

SampleTime turnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                       SampleTime acker_deaf_after) {
    const tx::AckShape& ack = tx::ackShapeFor(band, rung);
    const SampleTime acker_ready = sender_deaf_after + wire::kReplyGuard + ack.rendered_samples +
                                   acker_deaf_after + wire::kReplyGuard;
    const link::ReplyWindow window = link::replyWindow(0, sender_deaf_after);
    const SampleTime decided = tx::ackSyncOfAudioStart(window.latest) + ack.sync_to_end;
    return fullBurstSamples(band, rung) + std::max(acker_ready, decided);
}

SampleTime missedTurnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                             SampleTime acker_deaf_after) {
    const link::ReplyWindow window = link::replyWindow(0, sender_deaf_after);
    return link::afterLatestAnswer(window, tx::ackShapeFor(band, rung).rendered_samples,
                                   acker_deaf_after) +
           fullBurstSamples(band, rung);
}

link::GrantTiming grantTiming(Band band, RungCode rung, SampleTime granter_deaf_after,
                              SampleTime grantee_deaf_after) {
    link::GrantTiming timing{.granter_deaf_after = granter_deaf_after,
                             .grantee_deaf_after = grantee_deaf_after,
                             .burst = 0,
                             .answer = 0,
                             .grant = session::CallControl::longFrameSamples(band)};
    for (const Rung& each : kRungs) {
        if (each.code.value > rung.value || !carries(band, each)) continue;
        timing.burst = std::max(timing.burst, fullBurstSamples(band, each.code));
        timing.answer = std::max(timing.answer, tx::ackShapeFor(band, each.code).rendered_samples);
    }
    return timing;
}

const tx::AckShape* unprovenAckShape(Band band, RungCode highest) {
    if (highest == kNoRung) return nullptr;
    const tx::AckShape& shape = tx::ackShapeFor(band, highest);
    const SampleTime end = chirpToEndSamples(band, highest);
    for (const Rung& rung : kRungs)
        if (rung.code.value < highest.value && carries(band, rung) &&
            (tx::ackShapeFor(band, rung.code).code != shape.code ||
             chirpToEndSamples(band, rung.code) != end))
            return nullptr;
    return &shape;
}

double frameBytes(Band band, RungCode rung) {
    return static_cast<double>(capacityOf(band, rung));
}

double fullRate(Band band, RungCode rung, SampleTime sender_deaf_after,
                SampleTime acker_deaf_after) {
    if (!carries(band, rung)) return 0.0;
    const std::size_t frame_bytes = capacityOf(band, rung);
    const double bytes = static_cast<double>(dataWindow(band, rung) * frame_bytes);
    return bytes * kSampleRateHz /
           static_cast<double>(turnSamples(band, rung, sender_deaf_after, acker_deaf_after));
}

std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates) {
    assert(frame_render_bound > 0);
    const auto frames = static_cast<std::size_t>(std::max<SampleTime>(air, 0) / frame_render_bound);
    if (frames < 2) return 0;  // the head and at least one member, or nothing
    return std::min(candidates, frames - 1);
}

rate::OfdmRatePolicy ofdmRatePolicy(Band band) {
    const RungCode rung = kOfdmRungCodes.front();  // a band's members are all as long
    const double member_s = secondsFromSamples(fullBurstSamples(band, rung)) /
                            static_cast<double>(dataWindow(band, rung));
    return {.horizon_s = 60.0,
            .cost = {.up_s = member_s, .down_s = member_s, .retry_up_s = member_s},
            .bound = {}};
}

}  // namespace ultra::engine
