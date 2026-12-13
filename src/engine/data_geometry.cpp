#include "engine/data_geometry.hpp"

#include <cassert>

#include "base/units.hpp"
#include "link/arq.hpp"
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

double fullRateBps(RungCode rung, const link::PeerTiming& timing) {
    constexpr std::size_t kPayloadBits =
        wire::dataCapacityBytes(wire::contentBytes(rx::kDataInfoBits / 8)) * 8;
    const SampleTime turn = fullBurstSamples(rung) + timing.my_deaf_after + wire::kReplyGuard +
                            tx::renderedAckSamples() + timing.peer_deaf_after + wire::kReplyGuard;
    const double bits = static_cast<double>(dataWindow(rung) * kPayloadBits);
    return bits * kSampleRateHz / static_cast<double>(turn);
}

}  // namespace ultra::engine
