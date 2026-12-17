#include <cstddef>
#include <iterator>
#include <stdexcept>

#include "check.hpp"
#include "transfer_sweep/air_timeline.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::sweep {

namespace {

engine::CallTrace keyAt(SampleTime begin) {
    engine::CallTrace key{};
    key.kind = engine::TraceKind::KeyedSpan;
    key.key = engine::TraceKey::Data;
    key.scheduled = 5;
    key.begin = begin;
    key.at = begin + 1;
    return key;
}

bool invalid(const engine::CallTrace& key) {
    try {
        (void)keyDelay(key);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

}  // namespace

// The first station keys at 2, gets past the relay at 4 and releases at 8.
// The second keys at the same edge. Its reply overlaps the first radio's recovery.
ULTRA_TEST(theAirTimelineFollowsBothRadiosToTheCutoff) {
    sim::AirSpanRecorder first;
    sim::AirSpanRecorder second;
    for (SampleTime at = 0; at < 16; ++at) {
        const bool keyed = 2 <= at && at < 8;
        first.step(at, {keyed, 4 <= at && at < 8, 2 <= at && at < 10}, keyed ? 1.0F : 0.0F);
        second.step(at, {at >= 8, at >= 8, at >= 8}, 0.0F);
    }
    const SampleTime cuts[]{12, 5, 0, 4, 5, 17, -1};
    const auto rows = airTimeline(first.spans(), second.spans(), 13, cuts);
    const SampleTime edges[]{0, 2, 4, 5, 8, 10, 12, 13};
    const auto check = checkTimeline(rows, 13);
    CHECK(!check.broken && !check.both_keyed);
    CHECK(rows.size() + 1 == std::size(edges));
    if (rows.size() + 1 != std::size(edges)) return;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& row = rows[i];
        CHECK(row.span.begin == edges[i] && row.span.end == edges[i + 1]);
        for (SampleTime at = row.span.begin; at < row.span.end; ++at) {
            CHECK(row.sender.gate.keyed == (2 <= at && at < 8));
            CHECK(row.sender.gate.on_air == (4 <= at && at < 8));
            CHECK(row.sender.gate.receiver_deaf == (2 <= at && at < 10));
            CHECK(row.sender.clipped == (2 <= at && at < 4));
            CHECK(row.receiver.gate.keyed == (at >= 8));
            CHECK(row.receiver.gate.on_air == (at >= 8));
            CHECK(row.receiver.gate.receiver_deaf == (at >= 8));
            CHECK(!row.receiver.clipped);
        }
    }
}

ULTRA_TEST(oneSharedKeySampleFailsEvenInSilentHang) {
    sim::StationAirSpans a;
    sim::StationAirSpans b;
    a.keyed = {{0, 4}};
    b.keyed = {{3, 9}};
    const auto rows = airTimeline(a, b, 6, {});
    const auto check = checkTimeline(rows, 6);
    CHECK(check.both_keyed == 3 && !check.broken);
    CHECK(checkTimeline(airTimeline(b, a, 6, {}), 6).both_keyed == 3);
    CHECK(!checkTimeline(airTimeline(a, b, 3, {}), 3).both_keyed);
    CHECK(checkTimeline(airTimeline(a, a, 6, {}), 6).both_keyed == 0);
}

// Moving both ends of the middle row keeps the total length. The gap and
// overlap must still be found, whichever comes first.
ULTRA_TEST(theAuditRejectsAGapAndAnOverlapEvenWhenTheyCancel) {
    const SampleTime cuts[]{4, 8};
    auto rows = airTimeline({}, {}, 12, cuts);
    CHECK(rows.size() == 3);
    if (rows.size() != 3) return;
    CHECK(!checkTimeline(rows, 12).broken);
    rows[1].span = {5, 9};
    CHECK(checkTimeline(rows, 12).broken == 4);
    rows[1].span = {3, 7};
    CHECK(checkTimeline(rows, 12).broken == 3);
    rows[1].span = {4, 8};
    CHECK(checkTimeline(rows, 11).broken == 11);
    CHECK(checkTimeline(rows, 13).broken == 12);
    CHECK(checkTimeline({}, 1).broken == 0);
    CHECK(!checkTimeline({}, 0).broken);
}

ULTRA_TEST(aKeyOneSamplePastTheAnswerEnvelopeFails) {
    const auto on_time = keyAt(5);
    const auto limit = on_time.scheduled + wire::kMaxAnswerLateness;
    CHECK(keyDelay(on_time).samples == 0 && !keyDelay(on_time).past_limit);
    CHECK(!keyDelay(keyAt(limit)).past_limit);
    const auto late = keyDelay(keyAt(limit + 1));
    CHECK(late.past_limit && late.samples == wire::kMaxAnswerLateness + 1);
    auto stopped = on_time;
    stopped.at = stopped.begin;
    CHECK(!keyDelay(stopped).past_limit);
    CHECK(invalid(keyAt(4)));
    stopped.scheduled = engine::kTraceUnsetTime;
    CHECK(invalid(stopped));
}

}  // namespace ultra::sweep
