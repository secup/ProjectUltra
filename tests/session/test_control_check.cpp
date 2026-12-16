// Acceptance is part of the decode. A CRC that passes at another air length must leave the
// candidate open for its actual code.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "rx/air.hpp"
#include "session/control_check.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

namespace {

constexpr Modulation kControl = tx::kControlModulation;
constexpr wire::StationHash kMe{0xeffaa8};
constexpr wire::StationHash kPeer{0xb4dc2c};
// Two shorter rates carrying the same 16 bytes and CRC. They must never accept a Disconnect.
constexpr fec::CodeSpec kShorter{160, 224};
constexpr fec::CodeSpec kOther{160, 336};

std::vector<std::uint8_t> sealed(const wire::ControlFrame& frame) {
    std::vector<std::uint8_t> content(wire::controlContentBytes(frame.body));
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, wire::pairKey(frame.from, frame.to), block);
    return block;
}

wire::ControlFrame call() {
    wire::Connect connect{};
    connect.caller = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    connect.waveform_mask = robustWaveformMask();
    return {7, kPeer, kMe, connect};
}

}  // namespace

ULTRA_TEST(theControlCheckRefusesAnotherCodeBeforeTheFrameIsAccepted) {
    const ControlCheck peer(Acceptance::FromPeer, kMe, kPeer, std::nullopt);
    const ControlCheck first(Acceptance::FirstContact, kMe, wire::kNoStation, std::nullopt);
    const auto close = sealed({7, kPeer, kMe, wire::Disconnect{}});
    const auto connect = sealed(call());
    const auto short_code = tx::controlCode(kControl, wire::kShortContentBytes);
    const auto long_code = tx::controlCode(kControl, wire::kLongContentBytes);
    CHECK(peer(close, short_code));
    CHECK(!peer(close, kShorter) && !peer(close, kOther));
    CHECK(!peer(close, {long_code.info_bits, short_code.air_bits}));
    CHECK(!first(close, short_code));
    CHECK(first(connect, long_code) && peer(connect, long_code));
    const fec::CodeSpec wrong{long_code.info_bits, short_code.air_bits};
    CHECK(!peer(connect, wrong) && !first(connect, wrong));
    CHECK(!peer({}, short_code));
    // A long kind in a short block still fails with a valid pair CRC.
    auto malformed = close;
    const auto key = wire::pairKey(kPeer, kMe);
    wire::sealInfoBlock(std::array<std::uint8_t, wire::kShortContentBytes>{}, key, malformed);
    CHECK(wire::infoBlockAccepts(malformed, &key));
    CHECK(!peer(malformed, short_code));
    const ControlCheck reverse(Acceptance::FromPeer, kPeer, kMe, std::nullopt);
    CHECK(!reverse(close, short_code));
    const ControlCheck off(Acceptance::None, kMe, kPeer, std::nullopt);
    CHECK(!off(connect, long_code));
}

ULTRA_TEST(theFullExchangeRefusesBothStudyKindsEvenWithTheRightKey) {
    const ControlCheck peer(Acceptance::FromPeer, kMe, kPeer, std::nullopt);
    const ControlCheck first(Acceptance::FirstContact, kMe, wire::kNoStation, std::nullopt);
    const auto request = sealed(
        {7, kPeer, kMe,
         wire::ShortConnect{robustWaveformMask(), kNoRung, 0, 450, wire::ControlCode::Bits336}});
    const auto reply = sealed(
        {7, kPeer, kMe,
         wire::ShortConnectAck{RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Unmeasured, 170}});
    const auto key = wire::pairKey(kPeer, kMe);
    const auto ordinary = tx::controlCode(kControl, wire::kShortContentBytes);
    for (const auto& block : {request, reply}) {
        CHECK(wire::infoBlockAccepts(block, &key));
        for (const auto code : {kShorter, kOther, ordinary}) {
            CHECK(!peer(block, code));
            CHECK(!first(block, code));
        }
    }
}

// Isolate the two coded turns from session timing. Read the transmitter's actual
// waveform with both shapes in the search, under just the selected code and pair key.
ULTRA_TEST(bothShortFramesDecodeOnEitherSelectedCode) {
    const wire::ControlFrame request{
        7, kPeer, kMe,
        wire::ShortConnect{robustWaveformMask(), kNoRung, 0, 450, wire::ControlCode::Bits336}};
    const wire::ControlFrame reply{
        7, kMe, kPeer,
        wire::ShortConnectAck{RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Unmeasured, 170}};
    const std::array<rx::RobustShape, 2> shapes{{{kControl, kShorter}, {kControl, kOther}}};
    for (const auto& frame : {request, reply}) {
        const auto key = wire::pairKey(frame.from, frame.to);
        for (const auto choice : {wire::ControlCode::Bits224, wire::ControlCode::Bits336}) {
            const auto selected = tx::shortCallCode(choice);
            const auto encoded = tx::controlTxFrame(frame, kControl, choice);
            CHECK(selected && encoded);
            if (!selected || !encoded) continue;
            const auto signal =
                tx::robustFrame(kControl, encoded->air, encoded->air_bits, rx::test::kPeak);
            std::vector<float> audio(static_cast<std::size_t>(kSampleRateHz), 0.0F);
            audio.insert(audio.end(), signal.begin(), signal.end());
            const auto heard = rx::test::overTheAir(std::move(audio), {.snr_db = 30.0});
            const auto check = [key, code = *selected](std::span<const std::uint8_t> info,
                                                       const fec::CodeSpec& read) {
                return code == read && wire::infoBlockAccepts(info, &key);
            };
            rx::RobustReceiver receiver(sync::kWideChirp, shapes, check);
            std::vector<rx::RxEvent> events;
            receiver.push(heard.audio, events);
            CHECK(events.size() == 1);
            if (events.empty()) continue;
            CHECK(events.front().kind == rx::RxEventKind::FrameDecoded);
            CHECK(events.front().code == *selected);
            CHECK(events.front().info == sealed(frame));
        }
    }
}

ULTRA_TEST(aStrongDisconnectWaitsForItsWholeCode) {
    const auto code = tx::controlCode(kControl, wire::kShortContentBytes);
    const std::array<rx::RobustShape, 3> shapes{
        {{kControl, kShorter}, {kControl, kOther}, {kControl, code}}};
    rx::test::Transmission sent;
    rx::test::appendBlock(sent, kControl, code, 1.0, sealed({7, kPeer, kMe, wire::Disconnect{}}));
    const ControlCheck peer(Acceptance::FromPeer, kMe, kPeer, std::nullopt);
    for (const double gain : {-40.0, 0.0, 10.0}) {
        const auto heard = rx::test::overTheAir(sent.audio, {.snr_db = 30.0, .rx_gain_db = gain});
        std::array<bool, 3> tried{};
        const auto check = [&](std::span<const std::uint8_t> info, const fec::CodeSpec& read) {
            for (std::size_t i = 0; i < shapes.size(); ++i)
                if (shapes[i].code == read) tried[i] = true;
            return peer(info, read);
        };
        rx::RobustReceiver receiver(sync::kWideChirp, shapes, check);
        std::vector<rx::RxEvent> events;
        receiver.push(heard.audio, events);
        CHECK(tried[0] && tried[1] && tried[2]);
        const auto score = rx::test::score(sent, heard.delay, events);
        CHECK(score.decoded == 1 && score.joined == 0 && score.unmatched == 0);
    }
}

// A wrong known kind makes the pinned pass fail. Only the matching code pays that read.
ULTRA_TEST(knownBitsApplyOnlyToTheirCode) {
    const auto code = tx::controlCode(kControl, wire::kShortContentBytes);
    const rx::RobustShape shape{kControl, code};
    rx::test::Transmission sent;
    rx::test::appendBlock(sent, kControl, code, 1.0, sealed({7, kPeer, kMe, wire::Disconnect{}}));
    const auto heard = rx::test::overTheAir(sent.audio, {.snr_db = 30.0});
    const ControlCheck peer(Acceptance::FromPeer, kMe, kPeer, std::nullopt);
    for (const auto mask_code : {kOther, code}) {
        rx::KnownBlock known{.code = mask_code,
                             .values = std::vector<std::uint8_t>(sent.infos[0].size()),
                             .mask = std::vector<std::uint8_t>(sent.infos[0].size())};
        known.mask[0] = 0xFF;
        known.values[0] = sent.infos[0][0] ^ 1U;
        rx::RobustReceiver receiver(sync::kWideChirp, std::span(&shape, 1), peer);
        receiver.setExpectation({.accepts = peer, .known = {known}}, 0);
        std::vector<rx::RxEvent> events;
        receiver.push(heard.audio, events);
        CHECK(events.size() == 1 && events[0].info == sent.infos[0]);
        CHECK(receiver.work().reads == (mask_code == code ? 2U : 1U));
    }
}

ULTRA_TEST(twoRefusedShortFramesLeaveTheNextFullCallIntact) {
    const auto full = tx::controlCode(kControl, wire::kLongContentBytes);
    const std::array<rx::RobustShape, 3> shapes{
        {{kControl, kShorter}, {kControl, kOther}, {kControl, full}}};
    rx::test::Transmission sent;
    const auto close = sealed({7, kPeer, kMe, wire::Disconnect{}});
    rx::test::appendBlock(sent, kControl, kShorter, 1.0, close);
    rx::test::appendBlock(sent, kControl, kOther, 1.0, close);
    rx::test::appendBlock(sent, kControl, full, 1.0, sealed(call()));
    const auto heard = rx::test::overTheAir(sent.audio, {.snr_db = 30.0});
    const ControlCheck peer(Acceptance::FromPeer, kMe, kPeer, std::nullopt);
    rx::RobustReceiver receiver(sync::kWideChirp, shapes, peer);
    std::vector<rx::RxEvent> events;
    receiver.push(heard.audio, events);
    const auto score = rx::test::score(sent, heard.delay, events);
    CHECK(score.decoded == 1 && score.joined == 0 && score.unmatched == 0);
    CHECK(std::ranges::count(events, rx::RxEventKind::FrameFailed, &rx::RxEvent::kind) == 2);
    CHECK(!events.empty() && events.back().info == sent.infos.back());
    // Each failure retains one reading per shape, including the two full-length attempts.
    // A fresh Connect withdraws its own shorter readings and proves neither failure a copy.
    CHECK(receiver.heldReceptions() == 2 * shapes.size());
}

// A signature passes only at its kind's code, for the station awaited: a call to this station
// while it takes them, the callee's answer while its window is open.
ULTRA_TEST(aSignaturePassesOnlyForTheAwaitedStation) {
    const wire::StationHash me{0x123456};
    const wire::StationHash callee{0xABCDEF};
    const auto call = wire::packSignature({wire::SignatureKind::Call, me, 7, std::nullopt});
    const auto answer =
        wire::packSignature({wire::SignatureKind::Answer, callee, 7, wire::ControlCode::Bits336});
    const fec::CodeSpec call_code = tx::signatureCode(wire::SignatureKind::Call);
    const fec::CodeSpec answer_code = tx::signatureCode(wire::SignatureKind::Answer);
    const SignatureCheck both(me, true, callee);
    CHECK(both(call, call_code) && both(answer, answer_code));
    CHECK(!both(call, answer_code) && !both(answer, call_code));
    CHECK(!SignatureCheck(me, false, callee)(call, call_code));
    CHECK(!SignatureCheck(me, true, wire::kNoStation)(answer, answer_code));
    CHECK(!SignatureCheck(callee, true, me)(call, call_code));  // a call to another station
    CHECK(!SignatureCheck(me, true, me)(answer, answer_code));  // another callee's answer
    CHECK(!SignatureCheck(me, false, wire::kNoStation).awaitsAny());
}

}  // namespace ultra::session
