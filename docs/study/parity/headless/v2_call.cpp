#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

#include "engine/station_core.hpp"
#include "link/queued_content.hpp"
#include "observed_card.hpp"
#include "parity_call.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/scene.hpp"
#include "v2_audit.hpp"
#include "wire/station.hpp"

namespace ultra::parity {

namespace {

engine::StationSettings settingsFor(const Case& scenario, const sim::StationConfig& radio,
                                    std::size_t index) {
    auto s = sweep::stationSettings(sweep::kSceneCallsigns[index], radio,
                                    scenario.seed + index * 0x5EED);
    s.data_rung = scenario.cell.first_rung;
    s.short_attempts = scenario.cell.short_attempts[index];
    s.ofdm_rate = scenario.cell.ofdm_rate;
    s.receiver_commands = scenario.cell.receiver_commands;
    s.trace_capacity = 4096;  // same room as transfer_sweep between 4,800-sample observations
    return s;
}

void collect(engine::StationCore& station, StationAudit& audit, End& end, SampleTime limit) {
    std::array<engine::StationEvent, 16> events{};
    while (const auto count = station.poll(events))
        for (const auto& event : std::span(events).first(count))
            audit.observe(event, end, limit);
    std::array<engine::CallTrace, 64> records{};
    while (const auto count = station.takeTraces(records))
        for (const auto& row : std::span(records).first(count))
            audit.trace(row, limit);
    audit.drained(station.underruns(), station.droppedSamples(), station.traceOverflowed());
}

}  // namespace

Result runV2(const Case& scenario) {
    const auto& cell = scenario.cell;
    const auto configs = sweep::configsOf(cell, 2);
    const auto caller = settingsFor(scenario, configs[0], 0);
    const auto callee = settingsFor(scenario, configs[1], 1);
    const auto policy = checkedPolicy(caller, callee);
    sweep::Station a(caller);
    sweep::Station b(callee);
    ObservedCard first(a, configs[0].card);
    ObservedCard second(b, configs[1].card);
    std::array<sim::CardClient*, 2> clients{&first, &second};
    auto air = sweep::airOf(cell, clients, scenario.seed);
    const auto limit = samplesFromSeconds(cell.timeout_s);
    const link::ItemMetadata meta = scenario.file
                                        ? link::ItemMetadata{link::ContentType::File, "sample.bin"}
                                        : link::ItemMetadata{};
    const auto encoded = link::encodeItem(meta, scenario.payload);
    if (!encoded || !a.core.queueItem(callee.callsign, meta, scenario.payload) ||
        !a.core.call(callee.callsign))
        throw std::runtime_error("v2 queue or dial failed");
    const auto bytes = static_cast<std::uint32_t>(encoded->bytes.size());
    StationAudit left{true, wire::hashCallsign(callee.callsign), bytes};
    StationAudit right{false, wire::hashCallsign(caller.callsign), bytes};
    Result result{};
    do {
        air.run(std::min(kObserve, limit - air.now()));
        collect(a.core, left, result.sender, limit);
        collect(b.core, right, result.receiver, limit);
        if (!result.matches && result.receiver.success >= 0) {
            // Drain even a lookahead receipt, retaining its stamp without credit.
            engine::ReceivedItem item;
            result.matches = b.core.takeItem(item) && right.matches(item, meta, scenario.payload,
                                                                    result.receiver.success, limit);
        }
    } while (!update(result, air.now(), limit));
    engine::ReceivedItem extra;
    if (a.core.takeItem(extra) || b.core.takeItem(extra))
        throw std::runtime_error("unmatched v2 item");
    checkReceipts(left, right, result, limit);
    if (result.verdict.delivered && left.last_end > result.verdict.elapsed)
        throw std::runtime_error("DATA playout past confirmed delivery");
    result.v2 = left.evidence;
    result.v2->policy = policy;
    result.outside_a = first.check(air.spans(0), air.now());
    result.outside_b = second.check(air.spans(1), air.now());
    return result;
}

}  // namespace ultra::parity
