#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sweep_common/stations.hpp"
#include "tools/raw_stream.hpp"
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
        burst.rung = RungCode{2};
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
        row.read_rung = RungCode{2};
        row.chirp_at = chirp;
        row.at = chirp + 2000;
        row.count = count;
        row.rx_burst = 9;
        receiver.push_back(row);
    }

    MemberOutcomes outcomes(double elapsed_s = 1.0) const {
        return memberOutcomes({{sender}, {receiver}, rawStream(100), elapsed_s}, data, 0);
    }
};

}  // namespace

ULTRA_TEST(aWrongRungCannotClaimSlotsAtTheSameChirp) {
    // After an unheard step down, the receiver may still try 13 OFDM slots
    // where the transmitter sent three spread members.
    Link link;
    link.send(0, 3);
    for (std::uint16_t slot = 0; slot < 13; ++slot)
        link.read(1200 + slot, slot, TraceRead::Failed);
    link.settle(0, 0);
    link.receiver.back().failed = 13;
    link.receiver.back().read_rung = RungCode{4};
    const auto result = link.outcomes();
    CHECK(result.unpaired_reads == 13);
    CHECK(result.wrong_rung_bursts == 1);
    CHECK(link.outcomes(airSeconds(1999, 0)).wrong_rung_bursts == 0);
    link.send(wire::kReplyGuard, 1);
    CHECK(link.outcomes().wrong_rung_bursts == 0);
    CHECK(result.members.size() == 3);
    for (const auto& member : result.members) {
        CHECK(member.read == TraceRead::None);
        CHECK(member.use(false) == MemberUse::Lost);
        CHECK(member.use(true) == MemberUse::Deaf);
    }
}

ULTRA_TEST(onlyTheReadRungCanMatchMembersWithOrWithoutADescriptor) {
    Link link;
    link.send(0, 2);
    link.read(1200, 0, TraceRead::Decoded);
    link.accept(1200, 9);
    link.read(1300, 1, TraceRead::Refused);
    link.settle(0, 1);
    auto& settled = link.receiver.back();
    settled.failed = 1;
    const auto matched = link.outcomes();
    CHECK(matched.wrong_rung_bursts == 0);
    CHECK(matched.members.at(0).use(false) == MemberUse::Useful);
    CHECK(matched.members.at(1).use(false) == MemberUse::Refused);
    settled.rung = RungCode{2};
    settled.read_rung = RungCode{1};
    const auto other = link.outcomes();
    CHECK(other.wrong_rung_bursts == 1);
    CHECK(other.unpaired_reads == 2 && other.unpaired_acceptances == 1);
    CHECK(other.refusals == 1);
    CHECK(other.members.at(0).use(false) == MemberUse::Lost);
    CHECK(other.members.at(1).use(false) == MemberUse::Lost);
    settled.read_rung = kNoRung;
    CHECK(link.outcomes().unpaired_reads == 2);
    CHECK(link.outcomes().wrong_rung_bursts == 0);
}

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

// One transmission read as two bursts, one failed or refused, the other decoded: the member is the
// better read's, whichever burst came or closed first.
ULTRA_TEST(aTransmissionReadTwiceIsWhatItsBetterReadMadeOfIt) {
    for (const TraceRead worse : {TraceRead::Failed, TraceRead::Refused}) {
        for (const bool worse_first : {true, false}) {
            Link link;
            link.send(10'000, 1);
            const auto burst = [&](bool decoded) {
                const std::uint32_t number = decoded ? 10 : 9;
                const auto from = link.receiver.size();
                link.read(11'300, 0, decoded ? TraceRead::Decoded : worse);
                if (decoded) link.accept(11'300, number);
                link.settle(decoded ? 10'471 : 9'980, 1);
                for (auto i = from; i < link.receiver.size(); ++i)
                    link.receiver[i].rx_burst = number;
            };
            burst(!worse_first);
            burst(worse_first);
            const auto result = link.outcomes();
            CHECK(result.members.at(0).use(false) == MemberUse::Useful);
            CHECK(result.unpaired_reads == 1 && result.unpaired_acceptances == 0);
            CHECK(result.refusals == (worse == TraceRead::Refused ? 1 : 0));
        }
    }
    Link refused;
    refused.send(10'000, 1);
    refused.read(11'300, 0, TraceRead::Failed);
    refused.read(11'400, 0, TraceRead::Refused);
    refused.settle(10'000, 1);
    CHECK(refused.outcomes().members.at(0).use(false) == MemberUse::Refused);
}

ULTRA_TEST(ambiguousOrAbandonedChirpsCannotStealAnAcceptance) {
    Link link;
    link.send(0, 1);
    link.read(1300, 0, TraceRead::Decoded);
    link.accept(1300, 9);
    for (CallTrace& row : link.receiver)  // a burst abandoned: its number has no Settled
        ++row.rx_burst;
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
    // Only A filters its input. Reversing the path must miss the match.
    stations[0].receiver.if_filter = sim::IfFilter::design({.low_hz = 100, .high_hz = 2900});
    const sim::PairConfig paths[]{{.from = 1, .to = 0, .snr_db = 25},
                                  {.from = 0, .to = 1, .snr_db = 25}};
    const sim::Air air(stations, paths, clients, 1001);
    const auto delay = radioDelay(air, 1, 0);
    const sim::Transmitter tx(stations[1].transmitter);
    const sim::Receiver rx(stations[0].receiver, sim::Random(1001));
    const auto expected = static_cast<SampleTime>(tx.latencySamples() + rx.latencySamples());
    CHECK(static_cast<SampleTime>(rx.latencySamples()) > wire::kReplyGuard);
    CHECK(delay == expected);
    const auto reverse = radioDelay(air, 0, 1);
    CHECK(reverse == static_cast<SampleTime>(tx.latencySamples()));
    Link link;
    link.send(0, 1);
    link.read(expected + 1200, 0, TraceRead::Decoded);
    link.accept(expected + 1200, 9);
    link.settle(expected, 1);
    const AuditCall call{{link.sender, 50}, {link.receiver, -50}, rawStream(100), 1};
    CHECK(memberOutcomes(call, link.data, reverse).unpaired_reads == 1);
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
    const auto result = memberOutcomes(
        {{link.sender, 50}, {link.receiver, -50}, rawStream(100), 201}, link.data, 0);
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
