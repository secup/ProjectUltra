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

AckShape makeAckShape(Band band, std::size_t air_bits) {
    const auto tones = static_cast<SampleTime>(phy::ackSamples(air_bits, band));
    const SampleTime sync_to_end = tones + static_cast<SampleTime>(kPeakControlTailSamples);
    return {.code = {.info_bits = wire::kAckBlockBytes * 8, .air_bits = air_bits},
            .rendered_samples = static_cast<SampleTime>(kAckLeadSamples) + sync_to_end,
            .sync_to_end = sync_to_end};
}

// A shape's row per band, in Band's order.
using PerBand = std::array<AckShape, kBands.size()>;
PerBand perBand(std::size_t air_bits) {
    PerBand shapes{};
    for (const Band band : kBands)
        shapes.at(static_cast<std::size_t>(band)) = makeAckShape(band, air_bits);
    return shapes;
}

}  // namespace

const AckShape& ackShapeFor(Band band, RungCode acknowledged) {
    static const PerBand full = perBand(phy::kAckAirBits);
    if (std::ranges::find(kShortAckRungs, acknowledged) != kShortAckRungs.end())
        return shortAckShape(band);
    return full.at(static_cast<std::size_t>(band));
}

const AckShape& shortAckShape(Band band) {
    // Half the coded symbols at four bits per tone. The sync and the sealed word stay whole.
    static const PerBand half = perBand(phy::kAckAirBits / 2);
    return half.at(static_cast<std::size_t>(band));
}

std::vector<float> renderAck(Band band, const wire::AckWord& word, std::uint32_t key,
                             const AckShape& shape, double peak) {
    const std::array<std::uint8_t, wire::kAckBlockBytes> block = wire::sealAck(word, key);
    std::vector<std::uint8_t> air(fec::airBytes(shape.code));
    fec::Codec(shape.code).encode(block, air);
    std::vector<float> tones;
    phy::ackModulate(phy::airBitsOf(air, shape.code.air_bits), 1.0, tones, band);
    return controlPeak(tones, constantEnvelopeControl(band), peak).samples;
}

}  // namespace ultra::tx
