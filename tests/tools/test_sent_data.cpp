#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKind;

constexpr RungCode kLow{4};
constexpr RungCode kHigh{13};

// One reported frame, at the renderer's actual offsets. Each burst sends the same range.
void send(std::vector<CallTrace>& records, SampleTime start, RungCode rung) {
    const auto data = rx::ofdmDataShape(engine::kDataOfdmGeometry, rung);
    if (!data) throw std::logic_error("test needs an OFDM rung");
    const auto layout = tx::ofdmBurstLayout(data->shape, 1, true);
    CallTrace key{};
    key.kind = TraceKind::KeyedSpan;
    key.key = engine::TraceKey::Data;
    key.begin = start;
    key.scheduled = start;
    key.at = start + static_cast<SampleTime>(layout.total);
    records.push_back(key);
    CallTrace burst{};
    burst.kind = TraceKind::DataKeyDown;
    burst.rung = rung;
    burst.epoch = 0;
    burst.flag = true;
    burst.chirp_at = start + static_cast<SampleTime>(layout.lead);
    burst.at = key.at;
    burst.count = 1;
    records.push_back(burst);
    CallTrace member{};
    member.kind = TraceKind::Member;
    member.at = key.at;
    member.length = 16;
    records.push_back(member);
}

std::size_t payload(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(rung)));
}

Ceilings limits() {
    const auto bounds = ceilings(engine::kDataOfdmGeometry, kLow, 20);
    if (!bounds) throw std::logic_error("test needs valid channel bounds");
    return *bounds;
}

}  // namespace

ULTRA_TEST(theCapacityFollowsEachSentRungAndStopsAtTheLastCompleteFrame) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    send(records, records.back().at, kHigh);
    const auto bytes = payload(kLow) + payload(kHigh);
    AuditCall call{{records}, {}, bytes, 60.0};
    const auto full = sentData(call, true, limits());
    CHECK(full.members.size() == 2 && full.capacity_bytes == bytes);
    CHECK(!full.over_capacity && !full.over_shannon);
    if (full.members.size() != 2) return;
    ++call.file_bytes;
    CHECK(sentData(call, true, limits()).over_capacity);
    CHECK(!sentData(call, false, limits()).over_capacity);
    const auto end = full.members.back().end;
    call.sender.clock_ppm = 50.0;
    call.elapsed_s = airSeconds(end, call.sender.clock_ppm);
    CHECK(sentData(call, true, limits()).capacity_bytes == bytes);
    call.elapsed_s = airSeconds(end - 1, call.sender.clock_ppm);
    CHECK(sentData(call, true, limits()).capacity_bytes == payload(kLow));
    call.elapsed_s = 60.0;
    for (std::size_t i = 3; i < records.size(); ++i)
        records[i].at = end - 1;
    CHECK(sentData(call, true, limits()).capacity_bytes == payload(kLow));
}

ULTRA_TEST(theShannonCheckUsesOriginalElapsedSecondsAndNoPartialDelivery) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    const AuditCall call{{records}, {}, 100, 20.0};
    auto bounds = limits();
    bounds.shannon_bps = 40;
    CHECK(!sentData(call, true, bounds).over_shannon);
    bounds.shannon_bps = std::nextafter(40.0, 0.0);
    CHECK(sentData(call, true, bounds).over_shannon);
    CHECK(!sentData(call, false, bounds).over_shannon);
}

ULTRA_TEST(aDuplicateRequiresTheWholeRangeAcknowledgedBeforeTheKey) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    CallTrace ack{};
    ack.kind = TraceKind::Acknowledged;
    ack.at = records.back().at + 10;
    ack.length = 16;
    records.push_back(ack);
    send(records, ack.at + 1, kLow);
    const AuditCall call{{records}, {}, 100, 60.0};
    const auto repeated = sentData(call, false, limits());
    CHECK(repeated.members.size() == 2);
    if (repeated.members.size() != 2) return;
    CHECK(!repeated.members.front().duplicate && repeated.members.back().duplicate);
    ++records[3].at;
    CHECK(!sentData(call, false, limits()).members.at(1).duplicate);
    --records[3].at;
    --records[3].length;
    CHECK(!sentData(call, false, limits()).members.at(1).duplicate);
}

ULTRA_TEST(checkingAStreamHeaderNeverAddsFileBytes) {
    FileCoverage coverage(12);
    CHECK(coverage.acknowledge(1, link::kFileHeaderBytes).has_value());
    CHECK(coverage.covered() == 1 && !coverage.holds(0, link::kFileHeaderBytes));
    CHECK(coverage.acknowledge(0, 1).has_value());
    CHECK(coverage.covered() == 1 && coverage.holds(0, link::kFileHeaderBytes + 1));
    CHECK(!coverage.holds(0, 0));
    CHECK(!coverage.holds(1, std::numeric_limits<std::size_t>::max()));
}

}  // namespace ultra::sweep
