#include "tx/ack_tx.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

std::vector<float> renderAck(const wire::AckWord& word, std::uint32_t key, double peak) {
    const std::array<std::uint8_t, wire::kAckBlockBytes> block = wire::sealAck(word, key);
    std::vector<std::uint8_t> air(kAckCode.air_bits / 8);
    fec::Codec(kAckCode).encode(block, air);
    std::vector<std::uint8_t> bits(kAckCode.air_bits);  // one bit per element, MSB-first
    for (std::size_t i = 0; i < bits.size(); ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    std::vector<float> tones;
    phy::ackModulate(bits, 1.0, tones);
    return controlPeak(tones, robustPeakControl(Modulation::Fsk16), peak).samples;
}

SampleTime ackEndOfSync(SampleTime sync_start) {
    return sync_start + renderedAckSamples() - static_cast<SampleTime>(kAckLeadSamples);
}

SampleTime renderedAckSamples() {
    return static_cast<SampleTime>(phy::ackSamples(kAckCode.air_bits)) +
           2 * static_cast<SampleTime>(kPeakControlTailSamples);
}

}  // namespace ultra::tx
