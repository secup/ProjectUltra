#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "sim/transmitter.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/air_timeline.hpp"
#include "transfer_sweep/member_outcomes.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKind;
using engine::TraceRead;

struct SilentCard final : sim::CardClient {
    bool period(std::span<const float>, std::span<float> played) override {
        std::ranges::fill(played, 0.0F);
        return false;
    }
};

// Small trace fixture. The anchor and the receiver's local burst number are independent.
// The first frame of a new epoch is just past a wrap of the 16-bit wire seq.
struct Link {
    std::vector<CallTrace> sender;
    std::vector<CallTrace> receiver;
    SentData data;

    void send(SampleTime chirp, std::uint16_t count) {
        CallTrace burst{};
        burst.kind = TraceKind::DataKeyDown;
        burst.turn = static_cast<std::uint32_t>(sender.size() + 1);
        burst.chirp_at = chirp;
        burst.epoch = 1;
        const auto index = sender.size();
        sender.push_back(burst);
        for (std::uint16_t slot = 0; slot < count; ++slot) {
            const auto at = chirp + 1000 + SampleTime{100} * slot;
            CallTrace member{};
            member.kind = TraceKind::Member;
            member.seq = 65537;
            member.offset = 8;
            member.length = 10;
            member.slot = slot;
            data.members.push_back({index, sender.size(), at, at + 100, false});
            sender.push_back(member);
        }
    }

    void read(SampleTime at, std::uint16_t slot, TraceRead reading) {
        CallTrace row{};
        row.kind = TraceKind::MemberRead;
        row.at = at;
        row.slot = slot;
        row.read = reading;
        row.epoch = 1;
        row.seq = 1;
        row.rx_burst = 9;
        receiver.push_back(row);
    }

    void accept(SampleTime at, std::uint32_t burst) {
        CallTrace row{};
        row.kind = TraceKind::Accepted;
        row.at = at;
        row.epoch = 1;
        row.seq = 1;
        row.offset = 8;
        row.length = 10;
        row.rx_burst = burst;
        receiver.push_back(row);
    }

    void settle(SampleTime chirp, std::uint16_t count) {
        CallTrace row{};
        row.kind = TraceKind::Settled;
        row.chirp_at = chirp;
        row.at = chirp + 2000;
        row.count = count;
        row.rx_burst = 9;
        receiver.push_back(row);
    }

    MemberOutcomes outcomes(double elapsed_s = 1.0) const {
        return memberOutcomes({{sender}, {receiver}, 100, elapsed_s}, data, 0);
    }
};

}  // namespace

ULTRA_TEST(aDeafReceiverCostsExactlyTheOverlapOfAnUndecodedMember) {
    Link link;
    link.send(0, 1);
    link.read(1500, 0, TraceRead::Failed);
    link.settle(0, 1);
    const auto outcome = link.outcomes();
    CHECK(outcome.members.size() == 1 && outcome.unpaired_reads == 0);
    if (outcome.members.empty()) return;
    const auto& frame = outcome.members.front();
    CHECK((frame.span == sim::AirSpan{1000, 1100}));
    sim::StationAirSpans sender;
    sender.keyed = sender.on_air = {{0, 1100}};
    sim::StationAirSpans peer;
    peer.deaf = {{980, 1012}, {1020, 1030}, {1100, 1200}};
    const SampleTime edges[]{frame.span.begin, frame.span.end};
    const auto rows = airTimeline(sender, peer, 1200, edges);
    SampleTime deaf = 0;
    SampleTime lost = 0;
    for (const auto& row : rows) {
        if (row.span.begin < frame.span.begin || row.span.end > frame.span.end) continue;
        const MemberUse use = frame.use(row.receiver.gate.receiver_deaf);
        if (use == MemberUse::Deaf) deaf += row.span.end - row.span.begin;
        if (use == MemberUse::Lost) lost += row.span.end - row.span.begin;
    }
    CHECK(deaf == 22 && lost == 78);
}

ULTRA_TEST(aDecodedMemberSurvivesDeafnessAndOnlyTheFirstCopyEarnsCredit) {
    Link link;
    link.send(0, 4);
    link.read(1200, 0, TraceRead::Decoded);
    link.accept(1200, 9);
    link.read(1300, 1, TraceRead::Decoded);
    link.read(1400, 2, TraceRead::Refused);
    link.read(1500, 3, TraceRead::Failed);
    link.data.members.back().duplicate = true;
    link.settle(0, 4);
    const auto result = link.outcomes();
    CHECK(result.refusals == 1 && result.unpaired_reads == 0 && result.unpaired_acceptances == 0);
    CHECK(result.members.size() == 4);
    if (result.members.size() != 4) return;
    CHECK(result.members[0].accepted == 1);
    CHECK(result.members[0].use(true) == MemberUse::Useful);
    CHECK(result.members[1].use(true) == MemberUse::Redundant);
    CHECK(result.members[2].use(true) == MemberUse::Refused);
    CHECK(result.members[3].use(true) == MemberUse::Duplicate);
    link.data.members.front().duplicate = true;
    CHECK(link.outcomes().members.at(0).use(false) == MemberUse::Duplicate);
}

ULTRA_TEST(adoptionCreditsTheOriginalReadOnlyAtItsAcceptance) {
    Link link;
    link.send(0, 1);
    link.send(3000, 1);
    link.read(4500, 0, TraceRead::Decoded);
    link.settle(3000, 1);
    link.accept(6000, 10);
    const auto before = link.outcomes(airSeconds(5999, 0));
    CHECK(!before.members.at(1).accepted);
    const auto result = link.outcomes(airSeconds(6000, 0));
    CHECK(result.members.at(0).use(false) == MemberUse::Lost);
    CHECK(result.members.at(1).accepted == 2);
    CHECK(result.members.at(1).use(false) == MemberUse::Useful);
    ++link.receiver.back().offset;
    CHECK(link.outcomes().unpaired_acceptances == 1);
    --link.receiver.back().offset;
    ++link.receiver.back().call;
    CHECK(!link.outcomes().members.at(1).accepted);
    --link.receiver.back().call;
    ++link.receiver.front().epoch;
    CHECK(link.outcomes().unpaired_reads == 1);
    CHECK(link.outcomes().unpaired_acceptances == 1);
}

ULTRA_TEST(ambiguousOrAbandonedChirpsCannotStealAnAcceptance) {
    Link link;
    link.send(0, 1);
    link.read(1300, 0, TraceRead::Decoded);
    link.accept(1300, 9);
    link.read(1500, 0, TraceRead::Refused);
    link.settle(0, 1);
    const auto result = link.outcomes();
    CHECK(result.unpaired_reads == 1 && result.unpaired_acceptances == 1);
    CHECK(result.members.at(0).use(false) == MemberUse::Refused);
    link.send(wire::kReplyGuard, 1);
    const auto ambiguous = link.outcomes();
    CHECK(ambiguous.unpaired_reads == 2 && ambiguous.refusals == 1);
    CHECK(ambiguous.members.at(0).read == TraceRead::None);
}

// A settled chirp includes the radio filters' delay. Neither sound-card buffer
// contributes to the offset between the timestamps in the traces.
ULTRA_TEST(theRadiosMoveTheChirpMatchButNeverTheTransmittedFrame) {
    SilentCard a;
    SilentCard b;
    std::array<sim::CardClient*, 2> clients{&a, &b};
    const Radios radios{.clock_ppm = 100};
    std::array stations{stationConfig(radios, -1), stationConfig(radios, 1)};
    stations[1].card.output_latency_samples = 2400;
    stations[0].card.period_samples = 240;
    const sim::PairConfig paths[]{{.from = 1, .to = 0, .snr_db = 25}};
    const sim::Air air(stations, paths, clients, 1001);
    const auto delay = radioDelay(air, 1, 0);
    const sim::Transmitter tx(stations[1].transmitter);
    CHECK(delay == static_cast<SampleTime>(tx.latencySamples()));
    Link link;
    link.send(0, 1);
    link.read(delay + 1200, 0, TraceRead::Decoded);
    link.accept(delay + 1200, 9);
    link.settle(delay, 1);
    const AuditCall call{{link.sender, 50}, {link.receiver, -50}, 100, 1};
    const auto result = memberOutcomes(call, link.data, delay);
    CHECK(result.unpaired_reads == 0 && result.unpaired_acceptances == 0);
    CHECK(result.members.at(0).use(false) == MemberUse::Useful);
    CHECK((result.members.at(0).span == sim::AirSpan{1000, 1100}));
}

ULTRA_TEST(aChirpMatchUsesBothCardClocksAndCeilsTheSampleEdgesOnce) {
    Link link;
    // 200 seconds of drift put these clocks 960 samples apart, twice the reply guard.
    link.send(9600480, 1);
    link.read(9599520 + 1500, 0, TraceRead::Decoded);
    link.accept(9599520 + 1500, 9);
    link.settle(9599520, 1);
    const auto result =
        memberOutcomes({{link.sender, 50}, {link.receiver, -50}, 100, 201}, link.data, 0);
    CHECK(result.members.at(0).use(false) == MemberUse::Useful);
    CHECK((result.members.at(0).span == sim::AirSpan{9601000, 9601100}));
    CHECK(link.outcomes(201).unpaired_reads == 1);
    CHECK(airEdge(7, 0) == 7);
    CHECK(airEdge(7, -50) == 8);
    CHECK(airEdge(7, 50) == 7);
    // Exact coincidences where dividing once would be one early or one late.
    CHECK(airEdge(16778097, 125) == 16776000);
    CHECK(airEdge(73033763, 120) == 73025001);
}

}  // namespace ultra::sweep
