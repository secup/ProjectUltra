#include "tx/control_tx.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <variant>
#include <vector>

#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/peak_control.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::tx {

fec::CodeSpec controlCode(Modulation modulation, std::size_t content_bytes) {
    assert(content_bytes == wire::kShortContentBytes || content_bytes == wire::kLongContentBytes);
    const std::size_t air =
        content_bytes == wire::kLongContentBytes ? kLongControlAirBits : kShortControlAirBits;
    fec::CodeSpec spec{};
    spec.info_bits = (content_bytes + wire::kCrcBytes) * 8;
    // fec accepts whole bytes. Rounding only to spread's 14-bit blocks would leave
    // 658 bits in the short frame. The LCM is the smallest step satisfying both.
    const std::size_t step = std::lcm(phy::robustBitsPerSymbol(modulation), std::size_t{8});
    spec.air_bits = phy::robustAirBits(modulation, (air + step - 1) / step * step);
    return spec;
}

std::optional<fec::CodeSpec> shortCallCode(wire::ControlCode choice) {
    // Each spread block carries 14 bits. The study uses 16 or 24 whole blocks
    // (both also whole bytes) for the same 16 content bytes and CRC.
    constexpr std::size_t kInfo = (wire::kShortContentBytes + wire::kCrcBytes) * 8;
    switch (choice) {
        case wire::ControlCode::Bits224:
            return fec::CodeSpec{kInfo, 224};
        case wire::ControlCode::Bits336:
            return fec::CodeSpec{kInfo, 336};
    }
    return std::nullopt;
}

std::optional<fec::CodeSpec> controlCode(Modulation modulation, const wire::FrameBody& body,
                                         std::optional<wire::ControlCode> selection) {
    if (wire::isShortCall(body)) {
        if (modulation != kControlModulation || !selection) return std::nullopt;
        return shortCallCode(*selection);
    }
    if (selection) return std::nullopt;
    return controlCode(modulation, wire::controlContentBytes(body));
}

std::optional<TxFrame> controlTxFrame(const wire::ControlFrame& frame, Modulation modulation,
                                      std::optional<wire::ControlCode> selection) {
    if (wire::isShortCall(frame.body) && !wire::validShortCall(frame)) return std::nullopt;
    const auto spec = controlCode(modulation, frame.body, selection);
    if (!spec) return std::nullopt;
    const std::size_t content_bytes = wire::controlContentBytes(frame.body);
    std::vector<std::uint8_t> content(content_bytes);
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(content_bytes + wire::kCrcBytes);
    wire::sealInfoBlock(content, wire::pairKey(frame.from, frame.to), block);
    TxFrame out{};
    out.modulation = modulation;
    out.air.resize((spec->air_bits + 7) / 8);
    out.air_bits = spec->air_bits;
    fec::Codec(*spec).encode(block, out.air);
    return out;
}

std::vector<std::uint8_t> ofdmDescriptorAir(const wire::ControlFrame& frame) {
    assert(std::holds_alternative<wire::Descriptor>(frame.body) && frame.seq == 0);
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(wire::kShortContentBytes + wire::kCrcBytes);
    wire::sealInfoBlock(content, wire::pairKey(frame.from, frame.to), block);
    const fec::CodeSpec spec = ofdmDescriptorShape(phy::kWideOfdm).code;
    std::vector<std::uint8_t> air((spec.air_bits + 7) / 8);
    fec::Codec(spec).encode(block, air);
    return air;
}

SampleTime robustFrameSamples(Modulation modulation, std::size_t air_bits) {
    return robustBurstSamples(modulation, air_bits, 1);
}

SampleTime robustBurstSamples(Modulation modulation, std::size_t air_bits, std::size_t members) {
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(sync::kWideChirp);
    const auto symbols = static_cast<SampleTime>(phy::robustSymbols(modulation, air_bits));
    return chirp +
           static_cast<SampleTime>(members) * symbols *
               static_cast<SampleTime>(phy::kRobustSymbolSamples) +
           static_cast<SampleTime>(kPeakControlTailSamples);
}

}  // namespace ultra::tx
