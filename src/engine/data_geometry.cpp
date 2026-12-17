#include "engine/data_geometry.hpp"

#include <algorithm>
#include <cassert>
#include <optional>

#include "base/units.hpp"
#include "link/arq.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

const Rung& robustRung(RungCode code) {
    const Rung* rung = rungOfCode(code);
    assert(rung != nullptr && rung->waveform != Waveform::Ofdm);
    return *rung;
}

}  // namespace

std::vector<RungCode> robustDataRungs() {
    std::vector<RungCode> rungs;
    for (const Rung& rung : kRungs)
        if (rung.waveform != Waveform::Ofdm) rungs.push_back(rung.code);
    return rungs;
}

namespace {

std::optional<rx::OfdmDataShape> ofdmData(RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    assert(entry != nullptr);
    if (entry->waveform != Waveform::Ofdm) return std::nullopt;
    const std::optional<rx::OfdmDataShape> data = rx::ofdmDataShape(kDataOfdmGeometry, rung);
    assert(data.has_value());
    return data;
}

}  // namespace

std::size_t dataBlockBytes(RungCode rung) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(rung))
        return fec::infoBytes(data->code);
    return rx::kDataInfoBits / 8;
}

SampleTime dataBurstSamples(RungCode rung, std::size_t members) {
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(rung))
        return static_cast<SampleTime>(tx::ofdmBurstLayout(data->shape, members, true).total);
    const rx::RobustShape shape = rx::robustDataShape(robustRung(rung));
    return tx::robustBurstSamples(shape.modulation, shape.code.air_bits, members);
}

SampleTime chirpToEndSamples(RungCode rung) {
    const SampleTime full = fullBurstSamples(rung);
    if (const std::optional<rx::OfdmDataShape> data = ofdmData(rung))
        return full - static_cast<SampleTime>(tx::ofdmBurstLayout(data->shape, 1, true).lead);
    return full;
}

std::size_t dataWindow(RungCode rung) {
    std::size_t window = 1;
    while (window < link::kMaxWindow && dataBurstSamples(rung, window + 1) <= kMaxBurstSamples)
        ++window;
    return window;
}

SampleTime fullBurstSamples(RungCode rung) {
    return dataBurstSamples(rung, dataWindow(rung));
}

rx::BurstExpectation burstExpectation(RungCode rung) {
    return {.member = rx::robustDataShape(robustRung(rung)), .members = dataWindow(rung)};
}

SampleTime turnSamples(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after) {
    const tx::AckShape& ack = tx::ackShapeFor(rung);
    const SampleTime acker_ready = sender_deaf_after + wire::kReplyGuard + ack.rendered_samples +
                                   acker_deaf_after + wire::kReplyGuard;
    const link::ReplyWindow window = link::replyWindow(0, sender_deaf_after);
    const SampleTime decided = tx::ackSyncOfAudioStart(window.latest) + ack.sync_to_end;
    return fullBurstSamples(rung) + std::max(acker_ready, decided);
}

const tx::AckShape* unprovenAckShape(RungCode highest) {
    if (highest == kNoRung) return nullptr;
    const tx::AckShape& shape = tx::ackShapeFor(highest);
    const SampleTime end = chirpToEndSamples(highest);
    for (const Rung& rung : kRungs)
        if (rung.code.value < highest.value &&
            (tx::ackShapeFor(rung.code).code != shape.code || chirpToEndSamples(rung.code) != end))
            return nullptr;
    return &shape;
}

double fullRate(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after) {
    const std::size_t frame_bytes =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(rung)));
    const double bytes = static_cast<double>(dataWindow(rung) * frame_bytes);
    return bytes * kSampleRateHz /
           static_cast<double>(turnSamples(rung, sender_deaf_after, acker_deaf_after));
}

std::size_t framesRenderedAhead(SampleTime air, SampleTime frame_render_bound,
                                std::size_t candidates) {
    assert(frame_render_bound > 0);
    const auto frames = static_cast<std::size_t>(std::max<SampleTime>(air, 0) / frame_render_bound);
    if (frames < 2) return 0;  // the head and at least one member, or nothing
    return std::min(candidates, frames - 1);
}

}  // namespace ultra::engine
