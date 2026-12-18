#include "engine/data_geometry.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <optional>

#include "base/units.hpp"
#include "link/arq.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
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

// A robust rung's catalog entry, on the one band its modems exist for.
const Rung& robustRung(Band band, RungCode code) {
    const Rung* rung = rungOfCode(code);
    assert(rung != nullptr && !isOfdm(*rung) && band == Band::Wide);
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

bool bandCarries(Band band, RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    if (entry == nullptr) return false;
    switch (band) {
        case Band::Wide:
            return true;
        case Band::Narrow:
            return isOfdm(*entry);
    }
    return false;
}

std::size_t dataBlockBytes(Band band, RungCode rung) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return fec::infoBytes(data->code);
    return rx::kDataInfoBits / 8;
}

SampleTime dataBurstSamples(Band band, RungCode rung, std::size_t members, bool anchored) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return static_cast<SampleTime>(
            tx::ofdmBurstLayout(data->shape, members, true, anchored).total);
    const rx::RobustShape shape = rx::robustDataShape(robustRung(band, rung));
    return tx::robustBurstSamples(band, shape.modulation, shape.code.air_bits, members);
}

SampleTime chirpToEndSamples(Band band, RungCode rung, std::size_t members) {
    const SampleTime burst = dataBurstSamples(band, rung, members);
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(band, rung))
        return burst - static_cast<SampleTime>(tx::ofdmBurstLayout(data->shape, 1, true).lead);
    return burst;
}

SampleTime chirpToEndSamples(Band band, RungCode rung) {
    return chirpToEndSamples(band, rung, dataWindow(band, rung));
}

std::size_t callWindow(Band band, RungCode rung, std::optional<std::size_t> ofdm_cap) {
    const std::size_t window = dataWindow(band, rung);
    if (!ofdm_cap || !isOfdm(*rungOfCode(rung))) return window;
    assert(*ofdm_cap >= 1);
    return std::min(window, *ofdm_cap);
}

std::optional<std::size_t> announcedMembers(const rx::RxEvent& head) {
    if (head.kind != rx::RxEventKind::DescriptorDecoded || !head.descriptor) return std::nullopt;
    return head.descriptor->frames;
}

SampleTime heardChirpToEnd(Band band, RungCode rung, std::size_t members, double clock_ratio) {
    const SampleTime nominal = chirpToEndSamples(band, rung, members);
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
    assert(bandCarries(band, rung) && dataBurstSamples(band, rung, 1) <= kMaxBurstSamples);
    std::size_t window = 1;
    while (window < link::kMaxWindow &&
           dataBurstSamples(band, rung, window + 1) <= kMaxBurstSamples)
        ++window;
    return window;
}

std::size_t tailFloor(Band band, RungCode rung, std::size_t window) {
    if (band != Band::Wide || !isOfdm(*rungOfCode(rung))) return window;
    return std::min(kWideOfdmTailFloor, window);
}

link::SenderRungs senderRungs(Band band, RungCode first, std::optional<std::size_t> ofdm_cap) {
    return {
        .first = first,
        .capacity = [band](RungCode rung) { return capacityOf(band, rung); },
        .tail = {.burst = [band](RungCode rung,
                                 std::size_t slots) { return dataBurstSamples(band, rung, slots); },
                 .ack = [](RungCode rung) { return tx::ackShapeFor(rung).rendered_samples; },
                 .floor =
                     [band, ofdm_cap](RungCode rung) {
                         return tailFloor(band, rung, callWindow(band, rung, ofdm_cap));
                     }}};
}

SampleTime fullBurstSamples(Band band, RungCode rung) {
    return dataBurstSamples(band, rung, dataWindow(band, rung));
}

rx::BurstExpectation burstExpectation(Band band, RungCode rung) {
    return {.member = rx::robustDataShape(robustRung(band, rung)),
            .members = dataWindow(band, rung)};
}

SampleTime turnSamples(Band band, RungCode rung, SampleTime sender_deaf_after,
                       SampleTime acker_deaf_after, std::optional<std::size_t> ofdm_cap) {
    const tx::AckShape& ack = tx::ackShapeFor(rung);
    const SampleTime acker_ready = sender_deaf_after + wire::kReplyGuard + ack.rendered_samples +
                                   acker_deaf_after + wire::kReplyGuard;
    const link::ReplyWindow window = link::replyWindow(0, sender_deaf_after);
    const SampleTime decided = tx::ackSyncOfAudioStart(window.latest) + ack.sync_to_end;
    return dataBurstSamples(band, rung, callWindow(band, rung, ofdm_cap)) +
           std::max(acker_ready, decided);
}

const tx::AckShape* unprovenAckShape(Band band, RungCode highest,
                                     std::optional<std::size_t> ofdm_cap) {
    if (highest == kNoRung) return nullptr;
    const auto full_end = [band, ofdm_cap](RungCode rung) {
        return chirpToEndSamples(band, rung, callWindow(band, rung, ofdm_cap));
    };
    const tx::AckShape& shape = tx::ackShapeFor(highest);
    const SampleTime end = full_end(highest);
    for (const Rung& rung : kRungs)
        if (rung.code.value < highest.value && bandCarries(band, rung.code) &&
            (tx::ackShapeFor(rung.code).code != shape.code || full_end(rung.code) != end))
            return nullptr;
    return &shape;
}

double fullRate(Band band, RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after,
                std::optional<std::size_t> ofdm_cap) {
    const std::size_t frame_bytes = capacityOf(band, rung);
    const double bytes = static_cast<double>(callWindow(band, rung, ofdm_cap) * frame_bytes);
    return bytes * kSampleRateHz /
           static_cast<double>(
               turnSamples(band, rung, sender_deaf_after, acker_deaf_after, ofdm_cap));
}

std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates) {
    assert(frame_render_bound > 0);
    const auto frames = static_cast<std::size_t>(std::max<SampleTime>(air, 0) / frame_render_bound);
    if (frames < 2) return 0;  // the head and at least one member, or nothing
    return std::min(candidates, frames - 1);
}

}  // namespace ultra::engine
