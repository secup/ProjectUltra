// A session opened by the acceptance: the receiver's drift model starts again for a new peer.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "engine/station_impl.hpp"
#include "fec/codec.hpp"
#include "phy/robust_family.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/robust_frame.hpp"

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
            tx::robustBurst(kMember.modulation, airs, kMember.code.air_bits, 0.5);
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
    rx::RobustReceiver receiver(sync::kWideChirp, std::span(&kMember, 1), sent);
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
    // Codex on #133: the peer calls anew while connected; the acceptance stays FromPeer with the
    // same peer, and only the call's seq tells the engine to open a session.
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
    // Codex on 90b2681a: judged where the receiver applies it, on its own stream position. A window
    // the stream passed by kIdleHistory exactly is still searched whole; one sample more is not
    // set, and its burst's answer is a miss.
    rx::RobustReceiver receiver(
        sync::kWideChirp, std::span(&kMember, 1),
        [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    rx::AckReceiver acks(tx::kAckCode);
    ReceiverRequest window{};
    window.kind = ReceiverRequest::Kind::AckWindow;
    window.window = {
        .from = 1000,
        .to = 2000,
        .cfo_hz = 0.0,
        .accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; }};
    const SampleTime last = 1000 + rx::AckReceiver::kIdleHistory;
    CHECK(applyRequest(receiver, acks, window, {.me = kMe}, last));
    CHECK(!applyRequest(receiver, acks, window, {.me = kMe}, last + 1));
    // Every other request holds whenever it comes.
    ReceiverRequest acceptance{};
    acceptance.acceptance = {session::Acceptance::FirstContact, wire::kNoStation, last + 1};
    CHECK(applyRequest(receiver, acks, acceptance, {.me = kMe}, last + 1));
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
