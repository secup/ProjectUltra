// A session opened by the acceptance: the receiver's drift model starts again for a new peer.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <variant>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "engine/station_impl.hpp"
#include "fec/codec.hpp"
#include "phy/robust_family.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/band_receiver.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr rx::RobustShape kMember{.modulation = Modulation::Dqpsk,
                                  .code = {.info_bits = 480, .air_bits = 1296}};
constexpr wire::StationHash kMe{0x123456};
constexpr wire::StationHash kPeer{0x654321};

// Three bursts of three DQPSK members, a second apart, through a card 200 ppm fast; `infos` gets
// every member's block.
std::vector<float> driftedBursts(std::vector<std::vector<std::uint8_t>>& infos) {
    const fec::Codec codec(kMember.code);
    std::uint64_t state = 77;
    std::vector<float> audio(static_cast<std::size_t>(kSampleRateHz), 0.0F);
    for (int burst = 0; burst < 3; ++burst) {
        std::vector<std::vector<std::uint8_t>> airs;
        for (int k = 0; k < 3; ++k) {
            std::vector<std::uint8_t> info(kMember.code.info_bits / 8);
            for (std::uint8_t& byte : info)
                byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
            std::vector<std::uint8_t> air(kMember.code.air_bits / 8);
            codec.encode(info, air);
            infos.push_back(std::move(info));
            airs.push_back(std::move(air));
        }
        const std::vector<float> one =
            tx::robustBurst(kMember.modulation, airs, kMember.code.air_bits, 0.5, {Band::Wide});
        audio.insert(audio.end(), one.begin(), one.end());
        audio.resize(audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
    }
    dsp::Resampler card({.passband_hz = 3000.0, .error_db = 60.0}, kSampleRateHz,
                        1.0 / (1.0 + 200e-6));
    std::vector<float> heard;
    card.process(audio, heard);
    return heard;
}

}  // namespace

ULTRA_TEST(aNewPeersAcceptanceStartsTheDriftModelAgain) {
    std::vector<std::vector<std::uint8_t>> infos;
    const std::vector<float> heard = driftedBursts(infos);
    const rx::Acceptance sent = [&infos](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
        for (const std::vector<std::uint8_t>& one : infos)
            if (std::equal(info.begin(), info.end(), one.begin(), one.end())) return true;
        return false;
    };
    rx::RobustReceiver receiver(Band::Wide, std::span(&kMember, 1), sent);
    receiver.setExpectation({.accepts = sent,
                             .known = {},
                             .burst = rx::BurstExpectation{.member = kMember, .members = 3}},
                            0);
    std::vector<rx::RxEvent> events;
    receiver.push(heard, events);
    receiver.finish(events);
    CHECK(std::abs(receiver.clockRatio() - (1.0 + 200e-6)) < 3e-6);
    const auto end = static_cast<SampleTime>(heard.size());
    // Listening for first contact, or for nothing, keeps the model: no session opened.
    applyAcceptance(receiver, {session::Acceptance::FirstContact, wire::kNoStation, end},
                    {.me = kMe});
    applyAcceptance(receiver, {session::Acceptance::None, wire::kNoStation, end}, {.me = kMe});
    CHECK(receiver.clockRatio() != 1.0);
    // A call to (or from) a peer opens one: its sound card is another.
    applyAcceptance(receiver, {session::Acceptance::FromPeer, kPeer, end}, {.me = kMe});
    CHECK(receiver.clockRatio() == 1.0);
}

ULTRA_TEST(aRenewedCallWithTheSamePeerIsAnotherSession) {
    // The peer calls anew while connected; the acceptance stays FromPeer with the same peer, and
    // only the call's seq tells the engine to open a session.
    const AcceptanceRequest call{
        .kind = session::Acceptance::FromPeer, .peer = kPeer, .from = 100, .call_seq = 0x1234};
    AcceptanceRequest later = call;
    later.from = 900;  // the same call, a later step
    CHECK(sameAcceptance(call, later));
    AcceptanceRequest renewed = later;
    renewed.call_seq = 0x4321;
    CHECK(!sameAcceptance(call, renewed));
    AcceptanceRequest other = call;
    other.peer = kMe;
    CHECK(!sameAcceptance(call, other));
    // Outside a call the seq is stale and means nothing.
    const AcceptanceRequest idle{.kind = session::Acceptance::FirstContact, .call_seq = 1};
    AcceptanceRequest idle_later = idle;
    idle_later.call_seq = 2;
    CHECK(sameAcceptance(idle, idle_later));
}

ULTRA_TEST(anAckWindowIsSetUntilTheStreamPassesItsHistory) {
    // Judged where the receiver applies it, on its own stream position. A window the stream passed
    // by kIdleHistory exactly is still searched whole; one sample more is not set, and its burst's
    // answer is a miss.
    const std::array listening{rx::BandListening{.band = Band::Wide, .shapes = {kMember}}};
    rx::BandReceiver receiver(
        listening, [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    rx::AckReceiver acks{Band::Wide};
    ReceiverRequest window{};
    window.kind = ReceiverRequest::Kind::AckWindow;
    window.window = {
        .from = 1000,
        .to = 2000,
        .cfo_hz = 0.0,
        .accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; },
        .code = tx::ackShapeFor(Band::Wide, kNoRung).code};
    const SampleTime last = 1000 + rx::AckReceiver::kIdleHistory;
    CHECK(applyRequest(receiver, acks, window, {.me = kMe}, last));
    CHECK(!applyRequest(receiver, acks, window, {.me = kMe}, last + 1));
    // Every other request holds whenever it comes.
    ReceiverRequest acceptance{};
    acceptance.acceptance = {session::Acceptance::FirstContact, wire::kNoStation, last + 1};
    CHECK(applyRequest(receiver, acks, acceptance, {.me = kMe}, last + 1));
}

ULTRA_TEST(aConnectOnADataOnlyModulationIsIgnored) {
    wire::Connect connect{};
    connect.caller = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    connect.waveform_mask = robustWaveformMask();
    const auto from = wire::hashCallsign(connect.caller);
    const wire::ControlFrame call{7, from, kMe, connect};
    std::vector<std::uint8_t> content(wire::controlContentBytes(call.body));
    wire::packControl(call, content);
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.info.resize(content.size() + wire::kCrcBytes);
    const wire::CalledStation me{kMe, 0x5EA1ED01U};  // its callsign key, arbitrary here
    wire::sealInfoBlock(content, wire::callPairKey(from, kMe, me.key), event.info);
    CHECK(wire::firstContactAccepts(event.info, &me));
    event.modulation = Modulation::Dqpsk;
    CHECK(!decodedControl(event));
    event.modulation = Modulation::Spread;
    const auto parsed = decodedControl(event);
    CHECK(parsed && parsed->from == from && parsed->to == kMe && parsed->seq == call.seq);
    event.kind = rx::RxEventKind::FrameFailed;
    CHECK(!decodedControl(event));
}

ULTRA_TEST(aDisconnectRequiresTheShortSpreadShape) {
    const wire::ControlFrame close{9, kPeer, kMe, wire::Disconnect{}};
    std::array<std::uint8_t, wire::kShortContentBytes> content{};
    wire::packControl(close, content);
    const std::uint32_t key = wire::pairKey(kPeer, kMe);
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.modulation = Modulation::Spread;
    CHECK(!decodedControl(event));
    event.info.resize(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, event.info);
    CHECK(wire::infoBlockAccepts(event.info, &key));
    const auto parsed = decodedControl(event);
    CHECK(parsed && std::holds_alternative<wire::Disconnect>(parsed->body) &&
          parsed->seq == close.seq);
    event.modulation = Modulation::Dqpsk;
    CHECK(!decodedControl(event));
    // Same peer, same prefix, but a DATA-sized block with its own valid check.
    event.modulation = Modulation::Spread;
    std::array<std::uint8_t, wire::contentBytes(kMember.code.info_bits / 8)> data{};
    wire::packControl(close, std::span(data).first(content.size()));
    event.info.resize(data.size() + wire::kCrcBytes);
    wire::sealInfoBlock(data, key, event.info);
    CHECK(wire::infoBlockAccepts(event.info, &key));
    CHECK(!decodedControl(event));
}

ULTRA_TEST(theCallsFramesAreReadWithinTheStationsBudget) {
    // A Connect or an answer is read like any frame (rx.md, Read budget): its other CFO reading and
    // a retried one's join are reads within decode_bound, the same budget a call's data carries.
    StationSettings slow{};
    slow.decode_bound = 18'144;
    slow.decode_costs = kSlowestStationDecodeCosts;
    const rx::ReadBudget budget = readBudget(slow);
    for (const session::Acceptance kind :
         {session::Acceptance::None, session::Acceptance::FirstContact,
          session::Acceptance::FromPeer}) {
        const rx::Expectation expected = callExpectation({.kind = kind, .peer = kPeer, .from = 0},
                                                         {.me = kMe, .budget = budget});
        CHECK(expected.read_budget.has_value());
        if (!expected.read_budget) continue;
        CHECK(expected.read_budget->decode_bound == slow.decode_bound);
        // The whole table: rx charges each frame its own modem's row.
        for (std::size_t row = 0; row < phy::kRobustModulations.size(); ++row)
            CHECK(expected.read_budget->robust.at(row).read ==
                      slow.decode_costs.robust.at(row).read &&
                  expected.read_budget->robust.at(row).pass ==
                      slow.decode_costs.robust.at(row).pass);
        CHECK(expected.read_budget->ofdm.read == slow.decode_costs.ofdm.read);
        CHECK(expected.known.empty() && !expected.burst && !expected.ofdm_burst);
    }
}

}  // namespace ultra::engine
