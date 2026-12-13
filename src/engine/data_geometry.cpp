#include "engine/data_geometry.hpp"

#include <algorithm>
#include <cassert>

#include "base/units.hpp"
#include "link/arq.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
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

SampleTime dataBurstSamples(RungCode rung, std::size_t members) {
    const rx::RobustShape shape = rx::robustDataShape(robustRung(rung));
    return tx::robustBurstSamples(shape.modulation, shape.code.air_bits, members);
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
    const SampleTime acker_ready = sender_deaf_after + wire::kReplyGuard +
                                   tx::renderedAckSamples() + acker_deaf_after + wire::kReplyGuard;
    const link::ReplyWindow window = link::replyWindow(0, sender_deaf_after);
    const SampleTime decided = tx::ackEndOfSync(tx::ackSyncOfAudioStart(window.latest));
    return fullBurstSamples(rung) + std::max(acker_ready, decided);
}

double fullRateBps(RungCode rung, SampleTime sender_deaf_after, SampleTime acker_deaf_after) {
    constexpr std::size_t kPayloadBits =
        wire::dataCapacityBytes(wire::contentBytes(rx::kDataInfoBits / 8)) * 8;
    const double bits = static_cast<double>(dataWindow(rung) * kPayloadBits);
    return bits * kSampleRateHz /
           static_cast<double>(turnSamples(rung, sender_deaf_after, acker_deaf_after));
}

}  // namespace ultra::engine
