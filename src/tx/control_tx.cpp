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
    for (const ShortCallCode& code : kShortCallCodes)
        if (code.choice == choice) return code.spec;
    return std::nullopt;
}

std::optional<fec::CodeSpec> controlCode(Modulation modulation, const wire::FrameBody& body,
                                         std::optional<wire::ControlCode> selection) {
    if (wire::isShortCall(body)) {
        if (modulation != kControlModulation || !selection) return std::nullopt;
        return shortCallCode(*selection);
    }
    if (selection || wire::headsBurst(body)) return std::nullopt;
    return controlCode(modulation, wire::controlContentBytes(body));
}

std::optional<TxFrame> controlTxFrame(const wire::ControlFrame& frame, Modulation modulation,
                                      std::optional<wire::ControlCode> selection,
                                      std::uint32_t callee_key) {
    if (wire::isShortCall(frame.body) && !wire::validShortCall(frame)) return std::nullopt;
    const auto spec = controlCode(modulation, frame.body, selection);
    if (!spec) return std::nullopt;
    const std::size_t content_bytes = wire::controlContentBytes(frame.body);
    std::vector<std::uint8_t> content(content_bytes);
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(content_bytes + wire::kCrcBytes);
    wire::sealInfoBlock(content, wire::controlKey(frame, callee_key), block);
    TxFrame out{};
    out.modulation = modulation;
    out.air.resize(fec::airBytes(*spec));
    out.air_bits = spec->air_bits;
    fec::Codec(*spec).encode(block, out.air);
    return out;
}

namespace {

// The block in a burst's descriptor place: `frame` packed, sealed with `key` and encoded.
std::vector<std::uint8_t> descriptorBlockAir(const wire::ControlFrame& frame, std::uint32_t key) {
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(wire::kShortBlockBytes);
    wire::sealInfoBlock(content, key, block);
    const fec::CodeSpec spec = kDescriptorCode;
    std::vector<std::uint8_t> air(fec::airBytes(spec));
    fec::Codec(spec).encode(block, air);
    return air;
}

}  // namespace

std::vector<std::uint8_t> ofdmDescriptorAir(const wire::ControlFrame& frame) {
    assert(std::holds_alternative<wire::Descriptor>(frame.body) && frame.seq == 0);
    return descriptorBlockAir(frame, wire::pairKey(frame.from, frame.to));
}

std::vector<std::uint8_t> callBurstAir(const wire::ControlFrame& frame, std::uint32_t callee_key) {
    assert(std::holds_alternative<wire::CallBurst>(frame.body));
    return descriptorBlockAir(frame, wire::controlKey(frame, callee_key));
}

SampleTime robustFrameSamples(Band band, Modulation modulation, std::size_t air_bits,
                              sync::ChirpLength length) {
    return robustBurstSamples(band, modulation, air_bits, 1, length);
}

SampleTime robustBurstSamples(Band band, Modulation modulation, std::size_t air_bits,
                              std::size_t members, sync::ChirpLength length) {
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(sync::chirpOf(band, length));
    const auto symbols = static_cast<SampleTime>(phy::robustSymbols(modulation, air_bits));
    return chirp +
           static_cast<SampleTime>(members) * symbols *
               static_cast<SampleTime>(phy::kRobustSymbolSamples) +
           static_cast<SampleTime>(kPeakControlTailSamples);
}

}  // namespace ultra::tx
