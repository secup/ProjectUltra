#include "tx/ack_tx.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "phy/robust.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

namespace {

// Only rungs with measured return-path margin belong here. The full code covers all others.
constexpr std::array<RungCode, 0> kShortAckRungs{};

AckShape makeAckShape(std::size_t air_bits) {
    const auto tones = static_cast<SampleTime>(phy::ackSamples(air_bits));
    const SampleTime sync_to_end = tones + static_cast<SampleTime>(kPeakControlTailSamples);
    return {.code = {.info_bits = wire::kAckBlockBytes * 8, .air_bits = air_bits},
            .rendered_samples = static_cast<SampleTime>(kAckLeadSamples) + sync_to_end,
            .sync_to_end = sync_to_end};
}

}  // namespace

const AckShape& ackShapeFor(RungCode acknowledged) {
    static const AckShape full = makeAckShape(phy::kAckAirBits);
    if (std::ranges::find(kShortAckRungs, acknowledged) != kShortAckRungs.end())
        return shortAckShape();
    return full;
}

const AckShape& shortAckShape() {
    // Half the coded symbols at four bits per tone. The sync and the sealed word stay whole.
    static const AckShape shape = makeAckShape(phy::kAckAirBits / 2);
    return shape;
}

std::vector<float> renderAck(Band band, const wire::AckWord& word, std::uint32_t key,
                             const AckShape& shape, double peak) {
    const std::array<std::uint8_t, wire::kAckBlockBytes> block = wire::sealAck(word, key);
    std::vector<std::uint8_t> air(fec::airBytes(shape.code));
    fec::Codec(shape.code).encode(block, air);
    std::vector<float> tones;
    phy::ackModulate(phy::airBitsOf(air, shape.code.air_bits), 1.0, tones);
    return controlPeak(tones, constantEnvelopeControl(band), peak).samples;
}

}  // namespace ultra::tx
