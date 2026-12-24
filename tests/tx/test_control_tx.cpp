// Control frames on the air: their codes, their airtimes, and a round trip through the decoder.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/bits.hpp"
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

// Every frame here goes to W1AW's call: sealed to its callsign (wire::callPairKey).
std::uint32_t calleeKey() {
    return wire::callsignKey(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
}

wire::ControlFrame connectFrame() {
    wire::Connect connect{};
    connect.caller = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    connect.waveform_mask = robustWaveformMask();
    connect.deaf_after_ms = 450;
    wire::ControlFrame frame{};
    frame.seq = 7;
    frame.from = wire::hashCallsign(connect.caller);
    frame.to = wire::hashCallsign(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
    frame.body = connect;
    return frame;
}

// Read the transmitted bits independently with the expected code.
void checkControlRoundTrip(const wire::ControlFrame& frame, Modulation m,
                           std::optional<wire::ControlCode> selection, fec::CodeSpec spec) {
    const auto encoded = controlTxFrame(frame, m, selection, calleeKey());
    CHECK(encoded.has_value());
    if (!encoded) return;
    const TxFrame& tx = *encoded;
    CHECK(tx.modulation == m && tx.air_bits == spec.air_bits);
    CHECK(tx.air.size() * 8 == spec.air_bits);
    if (tx.air.size() * 8 != spec.air_bits || tx.air_bits != spec.air_bits) return;
    std::vector<fec::Llr> llrs(tx.air_bits);
    for (std::size_t i = 0; i < tx.air_bits; ++i)
        llrs[i] = bitOf(tx.air, i) != 0 ? -8.0F : 8.0F;
    fec::Codec codec(spec);
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    const std::uint32_t key = wire::callPairKey(frame.from, frame.to, calleeKey());
    const fec::DecodeOutcome outcome =
        codec.decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    CHECK(outcome.stop == fec::DecodeStop::Accepted);
    std::vector<std::uint8_t> content(wire::controlContentBytes(frame.body));
    wire::openInfoBlock(block, content);
    std::vector<std::uint8_t> expected(content.size());
    wire::packControl(frame, expected);
    CHECK(content == expected);
    const wire::CalledStation callee{frame.to, calleeKey()};
    const wire::CalledStation caller{frame.from, calleeKey()};
    CHECK(wire::firstContactAccepts(block, &callee) ==
          std::holds_alternative<wire::Connect>(frame.body));
    CHECK(!wire::firstContactAccepts(block, &caller));
}

}  // namespace

ULTRA_TEST(controlCodesAreTheProbedShapes) {
    static_assert(kControlModulation == Modulation::Spread);
    const fec::CodeSpec dqpsk_short = controlCode(Modulation::Dqpsk, wire::kShortContentBytes);
    CHECK(dqpsk_short.info_bits == 160 && dqpsk_short.air_bits == 656);
    // Spread's block holds 14 bits: 648 is 46.3 blocks, so 47 (658) is whole blocks but not whole
    // bytes. The fewest blocks that are both: 48 (672), and 96 (1344) for the long frame.
    const fec::CodeSpec short_code = controlCode(kControlModulation, wire::kShortContentBytes);
    CHECK(short_code.info_bits == 160 && short_code.air_bits == 672);
    const fec::CodeSpec long_code = controlCode(kControlModulation, wire::kLongContentBytes);
    CHECK(long_code.info_bits == 320 && long_code.air_bits == 1344);
}

ULTRA_TEST(everyRobustControlCodeIsWholeSymbolsAndBytesFromTheBlock) {
    for (const Modulation m : phy::kRobustModulations)
        for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes}) {
            const fec::CodeSpec spec = controlCode(m, bytes);
            const std::size_t block =
                bytes == wire::kShortContentBytes ? kShortControlAirBits : kLongControlAirBits;
            const std::size_t unit = phy::robustBitsPerSymbol(Band::Wide, m);
            CHECK(fec::isValid(spec) && spec.air_bits % unit == 0 && spec.air_bits >= block);
            CHECK(spec.air_bits % 8 == 0);
            for (std::size_t bits = block; bits < spec.air_bits; ++bits)
                CHECK(bits % unit != 0 || bits % 8 != 0);
        }
}

ULTRA_TEST(airtimesMatchTheSessionTable) {
    // docs/design/session.md, checked there against frame_probe.
    CHECK(robustFrameSamples(Band::Wide, Modulation::Spread, 1344) == 353536);
    CHECK(robustFrameSamples(Band::Wide, Modulation::Spread, 672) == 206080);
    CHECK(robustFrameSamples(Band::Wide, Modulation::Dqpsk, 656) == 101632);
}

ULTRA_TEST(airtimeIsTheRenderedLength) {
    for (const Modulation m : phy::kRobustModulations) {
        const auto encoded = controlTxFrame(connectFrame(), m, std::nullopt, calleeKey());
        CHECK(encoded.has_value());
        if (!encoded) return;
        const TxFrame& frame = *encoded;
        for (const sync::ChirpLength length : {sync::ChirpLength::Full, sync::ChirpLength::Short}) {
            const std::vector<std::vector<std::uint8_t>> one{frame.air};
            const std::vector<float> audio = robustBurst(
                m, one, frame.air_bits, 0.5,
                {.band = Band::Wide, .order = sync::ChirpOrder::UpDown, .length = length});
            CHECK(static_cast<SampleTime>(audio.size()) ==
                  robustFrameSamples(Band::Wide, m, frame.air_bits, length));
        }
    }
}

ULTRA_TEST(aBurstsAirtimeIsItsRenderedLength) {
    // One chirp and one tail per burst, every member's symbols: link's window rule reads this.
    for (const Modulation m : phy::kRobustModulations) {
        const auto encoded = controlTxFrame(connectFrame(), m, std::nullopt, calleeKey());
        CHECK(encoded.has_value());
        if (!encoded) return;
        const TxFrame& frame = *encoded;
        for (const sync::ChirpLength length : {sync::ChirpLength::Full, sync::ChirpLength::Short})
            for (std::size_t n = 1; n <= 3; ++n) {
                const std::vector<std::vector<std::uint8_t>> members(n, frame.air);
                const std::vector<float> audio = robustBurst(
                    m, members, frame.air_bits, 0.5,
                    {.band = Band::Wide, .order = sync::ChirpOrder::UpDown, .length = length});
                CHECK(static_cast<SampleTime>(audio.size()) ==
                      robustBurstSamples(Band::Wide, m, frame.air_bits, n, length));
            }
    }
}

ULTRA_TEST(aControlFrameDecodesToItsContent) {
    // Noiseless air bits as strong LLRs: the decoder accepts the block with the pair key, and it
    // opens to the frame that was packed, on every robust modulation's code.
    for (const Modulation m : phy::kRobustModulations)
        checkControlRoundTrip(connectFrame(), m, std::nullopt,
                              controlCode(m, wire::kLongContentBytes));
}

ULTRA_TEST(theShortCallCodeComesFromThePrecedingTurn) {
    const auto base = connectFrame();
    // The short request asks for the 336-bit reply even if it arrives in 224 bits.
    const wire::ControlFrame call{
        base.seq, base.from, base.to,
        wire::ShortConnect{robustWaveformMask(), kNoRung, 0, 450, wire::ControlCode::Bits336}};
    const wire::ControlFrame answer{
        base.seq, base.to, base.from,
        wire::ShortConnectAck{RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Unmeasured, 170}};
    for (const auto& frame : {call, answer}) {
        CHECK(!controlTxFrame(frame, kControlModulation, std::nullopt, calleeKey()));
        for (const auto choice : {wire::ControlCode::Bits224, wire::ControlCode::Bits336}) {
            const bool shorter = choice == wire::ControlCode::Bits224;
            const fec::CodeSpec expected{160, shorter ? 224U : 336U};
            CHECK(shortCallCode(choice) == expected);
            CHECK(controlCode(kControlModulation, frame.body, choice) == expected);
            CHECK(!controlTxFrame(frame, Modulation::Dqpsk, choice, calleeKey()));
            checkControlRoundTrip(frame, kControlModulation, choice, expected);
            const auto encoded = controlTxFrame(frame, kControlModulation, choice, calleeKey());
            CHECK(encoded.has_value());
            if (!encoded) continue;
            const auto audio =
                robustFrame(Band::Wide, kControlModulation, encoded->air, encoded->air_bits, 0.5);
            // 58,624 samples of chirp and tail plus 16 or 24 blocks of 3,072.
            const SampleTime samples = shorter ? 107776 : 132352;
            CHECK(robustFrameSamples(Band::Wide, kControlModulation, expected.air_bits) == samples);
            CHECK(static_cast<SampleTime>(audio.size()) == samples);
        }
    }
}

ULTRA_TEST(aReservedOrMisplacedChoiceCannotProduceAFrame) {
    const auto base = connectFrame();
    const wire::ControlFrame close{base.seq, base.to, base.from, wire::Disconnect{}};
    const wire::ControlFrame call{
        base.seq, base.from, base.to,
        wire::ShortConnect{robustWaveformMask(), kNoRung, 0, 450, wire::ControlCode::Bits224}};
    for (unsigned i = 0; i < 256; ++i) {
        const auto choice = static_cast<wire::ControlCode>(i);
        CHECK(!controlTxFrame(base, kControlModulation, choice, calleeKey()));
        CHECK(!controlTxFrame(close, kControlModulation, choice, calleeKey()));
        if (i == 1 || i == 2) continue;
        CHECK(!shortCallCode(choice));
        CHECK(!controlTxFrame(call, kControlModulation, choice, calleeKey()));
        auto bad = call;
        std::get<wire::ShortConnect>(bad.body).answer_code = choice;
        CHECK(!controlTxFrame(bad, kControlModulation, wire::ControlCode::Bits336, calleeKey()));
    }
    const wire::ControlFrame missing{base.seq, base.to, base.from, wire::ShortConnectAck{}};
    CHECK(!controlTxFrame(missing, kControlModulation, wire::ControlCode::Bits224, calleeKey()));
    const wire::ControlFrame full{base.seq, base.to, base.from, wire::ConnectAck{}};
    CHECK(controlCode(kControlModulation, full.body, std::nullopt) ==
          controlCode(kControlModulation, wire::kLongContentBytes));
    checkControlRoundTrip(close, kControlModulation, std::nullopt, {160, 672});
}

ULTRA_TEST(aTurnOverIsSentOnlyIfAReceiverWouldTakeIt) {
    const auto sent = [](const wire::TurnOver& turn) {
        const wire::ControlFrame frame{7, wire::StationHash{1}, wire::StationHash{2}, turn};
        return controlTxFrame(frame, kControlModulation, std::nullopt, calleeKey()).has_value();
    };
    constexpr wire::TurnOver kGrant{wire::TurnWord::Grant, 1, 1, RungCode{1}, 0};
    CHECK(sent(kGrant));
    wire::TurnOver bad = kGrant;
    bad.word = static_cast<wire::TurnWord>(2);
    CHECK(!sent(bad));
    bad = kGrant;
    bad.attempt = 0;
    CHECK(!sent(bad));
}

}  // namespace ultra::tx
