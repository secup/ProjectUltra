#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "check.hpp"
#include "link/turn_timing.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/air_cost.hpp"

namespace ultra::sweep {

namespace {

engine::CallTrace key(engine::TraceKey kind, SampleTime at, SampleTime end) {
    engine::CallTrace row{};
    row.kind = engine::TraceKind::KeyedSpan;
    row.key = kind;
    row.scheduled = row.begin = at;
    row.at = end;
    return row;
}

SampleTime samples(const AirCost& cost, AirUse use) {
    return cost.samples[static_cast<std::size_t>(use)];
}

void conserved(const AirCost& cost, SampleTime end) {
    CHECK(!cost.check.broken);
    CHECK(std::accumulate(cost.samples.begin(), cost.samples.end(), SampleTime{0}) == end);
    std::array<SampleTime, static_cast<std::size_t>(AirUse::Count)> rows{};
    for (const auto& row : cost.rows)
        rows[static_cast<std::size_t>(row.charge.use)] += row.span.end - row.span.begin;
    CHECK(rows == cost.samples);
}

// Stop between samples so this test also exercises the last partial interval.
double cutoff(SampleTime end) {
    return (static_cast<double>(end) - 0.25) / kSampleRateHz;
}

}  // namespace

ULTRA_TEST(activeDataWinsOverRecoveryAndEveryDeafEdgeStillSplitsLoss) {
    sim::StationAirSpans a;
    a.keyed = {{2, 38}};
    a.on_air = {{4, 38}};
    a.deaf = {{2, 40}};
    a.clipped = {{1, 4}, {36, 37}};
    sim::StationAirSpans b;
    b.keyed = {{40, 45}};
    b.on_air = b.keyed;
    b.deaf = {{0, 1}, {9, 10}, {12, 14}, {20, 23}, {40, 46}};
    const engine::CallTrace tx[]{key(engine::TraceKey::Data, 3, 36)};
    const engine::CallTrace rx[]{key(engine::TraceKey::Ack, 41, 44)};
    MemberOutcomes outcomes;
    outcomes.members = {{{8, 16}, false, engine::TraceRead::Decoded, 0},
                        {{16, 26}, false, engine::TraceRead::Failed, {}},
                        {{26, 29}, true, engine::TraceRead::Decoded, {}},
                        {{29, 32}, false, engine::TraceRead::Decoded, {}},
                        {{32, 35}, false, engine::TraceRead::Refused, {}}};
    const auto cost = airCost({{tx}, {rx}, rawStream(100), cutoff(50)}, outcomes, {a, 5}, {b, 2});
    conserved(cost, 50);
    CHECK(!cost.check.both_keyed && !cost.late);
    CHECK(cost.clipped == 1 && cost.survived == 1);
    CHECK(samples(cost, AirUse::Listen) == 1);
    CHECK(samples(cost, AirUse::Keying) == 10);
    CHECK(samples(cost, AirUse::DataHead) == 5);
    CHECK(samples(cost, AirUse::Useful) == 8);
    CHECK(samples(cost, AirUse::Deaf) == 3 && samples(cost, AirUse::Lost) == 7);
    CHECK(samples(cost, AirUse::Duplicate) == 3 && samples(cost, AirUse::Redundant) == 3);
    CHECK(samples(cost, AirUse::Refused) == 3 && samples(cost, AirUse::Ack) == 3);
    CHECK(samples(cost, AirUse::Close) == 4);
    for (const auto& row : cost.rows) {
        if (row.charge.use == AirUse::Deaf)
            CHECK(row.charge.member == 1 && row.charge.key == 0 && row.receiver.gate.receiver_deaf);
        if (row.charge.use == AirUse::Ack)
            CHECK(row.charge.key == 0 && row.charge.side == AirSide::Receiver);
    }
}

ULTRA_TEST(theLastReplyWindowUsesItsOwnClockAndAnnouncedDeafAfter) {
    constexpr double kPpm = -125.0;
    constexpr SampleTime kEnd = 100000;
    constexpr SampleTime kDeafAfter = 432;
    const auto release = airEdge(kEnd, kPpm);
    const auto deadline = airEdge(link::replyWindow(kEnd, kDeafAfter).latest, kPpm);
    sim::StationAirSpans a;
    a.keyed = {{deadline + 7, deadline + 12}};
    a.on_air = a.keyed;
    sim::StationAirSpans b;
    b.keyed = {{0, release}};
    b.on_air = b.keyed;
    const engine::CallTrace tx[]{key(engine::TraceKey::Control, deadline + 7, deadline + 12)};
    const engine::CallTrace rx[]{key(engine::TraceKey::Control, 0, kEnd)};
    const AuditCall call{{tx}, {rx, kPpm}, rawStream(10), cutoff(deadline + 13)};
    const auto cost = airCost(call, {}, {a, 0}, {b, kDeafAfter});
    conserved(cost, deadline + 13);
    CHECK(samples(cost, AirUse::Turnaround) == deadline - release);
    CHECK(samples(cost, AirUse::Dead) == 7);
    CHECK(samples(cost, AirUse::Control) == release + 5);
    CHECK(samples(cost, AirUse::Close) == 1);
}

ULTRA_TEST(cutoffDistinguishesAnOpenKeyFromHangAndListen) {
    sim::StationAirSpans a;
    sim::StationAirSpans b;
    const AuditCall call{{}, {}, rawStream(10), cutoff(15)};
    const auto quiet = airCost(call, {}, {a, 0}, {b, 0});
    conserved(quiet, 15);
    CHECK(samples(quiet, AirUse::Listen) == 15);
    a.keyed = {{5, 20}};
    a.on_air = {{7, 20}};
    const auto open = airCost(call, {}, {a, 0}, {b, 0});
    conserved(open, 15);
    CHECK(samples(open, AirUse::Open) == 10 && samples(open, AirUse::Useful) == 0);
    const engine::CallTrace tx[]{key(engine::TraceKey::Control, 7, 12)};
    const auto hang = airCost({{tx}, {}, rawStream(10), cutoff(15)}, {}, {a, 0}, {b, 0});
    conserved(hang, 15);
    CHECK(samples(hang, AirUse::Open) == 0);
    CHECK(samples(hang, AirUse::Control) == 5 && samples(hang, AirUse::Keying) == 5);
    b.keyed = {{14, 16}};
    const auto collision = airCost(call, {}, {a, 0}, {b, 0});
    conserved(collision, 15);
    CHECK(collision.check.both_keyed == 14);
    CHECK(samples(collision, AirUse::BothKeyed) == 1 && samples(collision, AirUse::Open) == 9);
}

ULTRA_TEST(lateKeysKeepTheFullViolationEvenWhenAReplyUsedPartOfTheDelay) {
    constexpr auto kStart = wire::kMaxAnswerLateness + 11;
    sim::StationAirSpans a;
    sim::StationAirSpans b;
    a.keyed = {{kStart, kStart + 5}};
    a.on_air = a.keyed;
    b.keyed = {{10, 14}};
    b.on_air = b.keyed;
    engine::CallTrace tx[]{key(engine::TraceKey::Control, kStart, kStart + 5)};
    tx[0].scheduled = 10;
    const engine::CallTrace rx[]{key(engine::TraceKey::Control, 10, 14)};
    const auto cost = airCost({{tx}, {rx}, rawStream(1), cutoff(kStart + 5)}, {}, {a, 0}, {b, 0});
    conserved(cost, kStart + 5);
    CHECK(cost.late == kStart);
    CHECK(samples(cost, AirUse::Late) == kStart - 14);
    CHECK(samples(cost, AirUse::Control) == 9 && samples(cost, AirUse::Listen) == 10);
    const auto cutoff_cost =
        airCost({{tx}, {rx}, rawStream(1), cutoff(kStart)}, {}, {a, 0}, {b, 0});
    conserved(cutoff_cost, kStart);
    CHECK(!cutoff_cost.late && samples(cutoff_cost, AirUse::Late) == 0);
}

// At 17 ms, seconds times the rate rounds just above the boundary. Just past
// sample 23 it rounds back down to the boundary. Neither may move a key.
ULTRA_TEST(theScoredCutoffKeepsExactlyTheEarlierAirSamples) {
    for (const SampleTime end : {23, 816}) {
        sim::StationAirSpans radio;
        radio.keyed = {{end, end + 1}};
        const auto measure = [&](double seconds) {
            return airCost({{}, {}, rawStream(1), seconds}, {}, {radio, 0}, {radio, 0});
        };
        const double at = secondsFromSamples(end);
        for (const double stop : {std::nextafter(at, 0.0), at}) {
            const auto cost = measure(stop);
            conserved(cost, end);
            CHECK(!cost.check.both_keyed);
        }
        const auto after = measure(std::nextafter(at, 1.0));
        conserved(after, end + 1);
        CHECK(after.check.both_keyed == end);
    }
}

ULTRA_TEST(airCostRejectsOverlappingMembersAndImpossibleTimes) {
    const sim::StationAirSpans radio;
    auto invalid = [&](double seconds, const MemberOutcomes& outcomes) {
        try {
            (void)airCost({{}, {}, rawStream(10), seconds}, outcomes, {radio, 0}, {radio, 0});
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    CHECK(invalid(std::numeric_limits<double>::infinity(), {}));
    CHECK(invalid(-1.0, {}));
    MemberOutcomes outcomes;
    outcomes.members.resize(2);
    outcomes.members[0].span = {10, 15};
    outcomes.members[1].span = {14, 20};
    CHECK(invalid(1.0, outcomes));
}

}  // namespace ultra::sweep
