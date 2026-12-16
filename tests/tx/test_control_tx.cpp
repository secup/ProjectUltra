// Control frames on the air: their codes, their airtimes, and a round trip through the decoder.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "phy/robust.hpp"
#include "phy/robust_family.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::tx {

namespace {

wire::ControlFrame connectFrame() {
    wire::Connect connect{};
    connect.caller = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    connect.waveform_mask = 0x07;
    connect.deaf_after_ms = 450;
    wire::ControlFrame frame{};
    frame.seq = 7;
    frame.from = wire::hashCallsign(connect.caller);
    frame.to = wire::hashCallsign(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
    frame.body = connect;
    return frame;
}

// The control frame's code round trip on `m` (aControlFrameDecodesToItsContent).
void checkControlRoundTrip(Modulation m) {
    const wire::ControlFrame frame = connectFrame();
    const TxFrame tx = controlTxFrame(frame, m);
    std::vector<fec::Llr> llrs(tx.air_bits);
    for (std::size_t i = 0; i < tx.air_bits; ++i)
        llrs[i] = ((tx.air[i / 8] >> (7 - i % 8)) & 1U) != 0 ? -8.0F : 8.0F;
    const fec::CodeSpec spec = controlCode(m, wire::kLongContentBytes);
    fec::Codec codec(spec);
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    const std::uint32_t key = wire::pairKey(frame.from, frame.to);
    const fec::DecodeOutcome outcome =
        codec.decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    CHECK(outcome.stop == fec::DecodeStop::Accepted);
    std::vector<std::uint8_t> content(wire::kLongContentBytes);
    wire::openInfoBlock(block, content);
    std::vector<std::uint8_t> expected(wire::kLongContentBytes);
    wire::packControl(frame, expected);
    CHECK(content == expected);
    // The first-contact check accepts it too, for its addressee only.
    CHECK(wire::firstContactAccepts(block, &frame.to));
    CHECK(!wire::firstContactAccepts(block, &frame.from));
}

}  // namespace

ULTRA_TEST(controlCodesAreTheProbedShapes) {
    const fec::CodeSpec fsk_long = controlCode(Modulation::Fsk16, wire::kLongContentBytes);
    CHECK(fsk_long.info_bits == 320 && fsk_long.air_bits == 1296);
    const fec::CodeSpec dbpsk_short = controlCode(Modulation::Dbpsk, wire::kShortContentBytes);
    CHECK(dbpsk_short.info_bits == 160 && dbpsk_short.air_bits == 648);
    const fec::CodeSpec dqpsk_short = controlCode(Modulation::Dqpsk, wire::kShortContentBytes);
    CHECK(dqpsk_short.info_bits == 160 && dqpsk_short.air_bits == 656);
    // Spread's block holds 14 bits: 648 is 46.3 blocks, so 47 (658) is whole blocks but not whole
    // bytes. The fewest blocks that are both: 48 (672), and 96 (1344) for the long frame.
    CHECK(controlCode(Modulation::Spread, wire::kShortContentBytes).air_bits == 672);
    CHECK(controlCode(Modulation::Spread, wire::kLongContentBytes).air_bits == 1344);
}

ULTRA_TEST(everyRobustControlCodeIsWholeSymbolsAndBytesFromTheBlock) {
    for (const Modulation m : phy::kRobustModulations)
        for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes}) {
            const fec::CodeSpec spec = controlCode(m, bytes);
            const std::size_t block =
                bytes == wire::kShortContentBytes ? kShortControlAirBits : kLongControlAirBits;
            const std::size_t unit = phy::robustBitsPerSymbol(m);
            CHECK(fec::isValid(spec) && spec.air_bits % unit == 0 && spec.air_bits >= block);
            // The fewest: one unit less is short of the block or not whole bytes.
            const std::size_t less = spec.air_bits - unit;
            CHECK(less < block || less % 8 != 0);
        }
}

ULTRA_TEST(airtimesMatchTheSessionTable) {
    // docs/design/session.md, checked there against frame_probe.
    CHECK(robustFrameSamples(Modulation::Fsk16, 1296) == 390400);
    CHECK(robustFrameSamples(Modulation::Dbpsk, 1296) == 225536);
    CHECK(robustFrameSamples(Modulation::Fsk16, 648) == 224512);
    CHECK(robustFrameSamples(Modulation::Dbpsk, 648) == 142592);
    CHECK(robustFrameSamples(Modulation::Dqpsk, 656) == 101632);
}

ULTRA_TEST(airtimeIsTheRenderedLength) {
    for (const Modulation m : phy::kRobustModulations) {
        const TxFrame frame = controlTxFrame(connectFrame(), m);
        const std::vector<float> audio = robustFrame(m, frame.air, frame.air_bits, 0.5);
        CHECK(static_cast<SampleTime>(audio.size()) == robustFrameSamples(m, frame.air_bits));
    }
}

ULTRA_TEST(aBurstsAirtimeIsItsRenderedLength) {
    // One chirp and one tail per burst, every member's symbols: link's window rule reads this.
    for (const Modulation m : phy::kRobustModulations) {
        const TxFrame frame = controlTxFrame(connectFrame(), m);
        for (std::size_t n = 1; n <= 3; ++n) {
            const std::vector<std::vector<std::uint8_t>> members(n, frame.air);
            const std::vector<float> audio = robustBurst(m, members, frame.air_bits, 0.5);
            CHECK(static_cast<SampleTime>(audio.size()) ==
                  robustBurstSamples(m, frame.air_bits, n));
        }
    }
}

ULTRA_TEST(aControlFrameDecodesToItsContent) {
    // Noiseless air bits as strong LLRs: the decoder accepts the block with the pair key, and it
    // opens to the frame that was packed, on every robust modulation's code.
    for (const Modulation m : phy::kRobustModulations)
        checkControlRoundTrip(m);
}

}  // namespace ultra::tx
