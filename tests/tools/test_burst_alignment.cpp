#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "check.hpp"
#include "transfer_sweep/burst_alignment.hpp"
#include "transfer_sweep/trace_index.hpp"

namespace ultra::sweep {

ULTRA_TEST(airClockMappingRemovesBothCardBuffersExactlyOnce) {
    // Synthetic rational clock ratio so both buffer contributions are exact.
    sim::LinkTruth truth{};
    truth.clock_ratio = 1.0009765625;
    truth.offset_samples = 2000.0;
    const auto c = alignmentOf(truth, 1024, 512, 128);
    CHECK(c.offset == 463.0);
    CHECK(c.tolerance == 128.125);
    const std::array<SampleTime, 2> sent{1024, 1024000};
    const std::array<SampleTime, 2> heard{1488, 1025463};
    const auto pairs = matchBursts(sent, heard, c);
    CHECK(pairs && pairs->settlement_for_turn[0] == 0 && pairs->settlement_for_turn[1] == 1);
}

ULTRA_TEST(unheardTurnsAndStrayChirpsDoNotShiftLaterPairings) {
    const std::array<SampleTime, 4> sent{10000, 20000, 30000, 40000};
    const std::array<SampleTime, 5> heard{2000, 9872, 21000, 30128, 45000};
    const auto pairs = matchBursts(sent, heard, {1.0, 0.0, 128.0});
    CHECK(pairs);
    if (!pairs) return;
    const auto& a = pairs->settlement_for_turn;
    const auto& b = pairs->turn_for_settlement;
    CHECK(a[0] == 1 && !a[1] && a[2] == 3 && !a[3]);
    CHECK(!b[0] && b[1] == 0 && !b[2] && b[3] == 2 && !b[4]);
    const auto missed = matchBursts(sent, {}, {1.0, 0.0, 128.0});
    const auto stray = matchBursts({}, heard, {1.0, 0.0, 128.0});
    CHECK(missed && missed->turn_for_settlement.empty());
    CHECK(stray && stray->settlement_for_turn.empty());
}

ULTRA_TEST(twoCandidatesOnEitherSideAreAmbiguous) {
    const std::array<SampleTime, 1> one{10000};
    const std::array<SampleTime, 2> near{9872, 10001};
    const std::array<SampleTime, 2> descending{12000, 10000};
    const BurstAlignment clock{1.0, 0.0, 128.0};
    CHECK(!matchBursts(one, near, clock));
    CHECK(!matchBursts(near, one, clock));
    CHECK(!matchBursts(near, descending, clock));
    CHECK(!matchBursts(descending, near, clock));
    CHECK(!matchBursts(one, one, {0.0, 1.0, 128.0}));
    CHECK(!matchBursts(one, one, {1.0, std::numeric_limits<double>::quiet_NaN(), 1.0}));
}

ULTRA_TEST(lateAnchorsUseBothSignsOfCardDrift) {
    const std::array<SampleTime, 3> sent{500000, 24000000, 86400000};
    for (const double ppm : {100., -100.}) {
        const double half = ppm * 0.5e-6;
        const double ratio = (1 + half) / (1 - half);
        sim::LinkTruth truth{};
        truth.clock_ratio = ratio;
        truth.offset_samples = 480 * ratio + 1613 * (1 + half) + 983;
        std::vector<SampleTime> heard;
        for (auto at : sent) {
            const double air = static_cast<double>(at) / (1 - half);
            heard.push_back(std::llround((air + 1613) * (1 + half)));
        }
        const auto pairs = matchBursts(sent, heard, alignmentOf(truth, 480, 983, 128));
        CHECK(pairs && pairs->turn_for_settlement[0] == 0 && pairs->turn_for_settlement[1] == 1 &&
              pairs->turn_for_settlement[2] == 2);
    }
}

ULTRA_TEST(aTurnWithNoCounterpartDoesNotClaimTheNextSettlement) {
    using Event = engine::CallTrace;
    using Kind = engine::TraceKind;
    CallLog log;
    log.clock = {1.0, 0.0, 128.0};
    for (std::uint32_t i = 1; i <= 2; ++i) {
        Event key{};
        key.call = 2;
        key.turn = i;
        key.chirp_at = SampleTime{10000} * i;
        key.count = 1;
        key.epoch = 0;
        key.rung = {4};
        Event member{};
        member.kind = Kind::Member;
        member.call = 2;
        member.turn = i;
        Event ack{};
        ack.kind = Kind::AckDisposition;
        ack.call = 2;
        ack.turn = i;
        ack.disposition = engine::TraceDisposition::Missed;
        log.sender.insert(log.sender.end(), {key, member, ack});
    }
    Event settled{};
    settled.kind = Kind::Settled;
    settled.call = 1;
    settled.rx_burst = 1;
    settled.chirp_at = 20010;
    log.receiver.push_back(settled);
    const auto index = indexTrace(log);
    CHECK(index && index->sent_rungs == "4=2");
    CHECK(index && index->pairs.size() == 1 && index->pairs.front().turn == 2 &&
          index->pairs.front().burst == 1);
    log.sender.pop_back();
    CHECK(!indexTrace(log));
}

}  // namespace ultra::sweep
