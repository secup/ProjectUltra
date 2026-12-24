#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include "batch_call.hpp"
#include "engine/station_core.hpp"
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
    s.band = scenario.cell.band;
    s.data_rung = scenario.cell.first_rung;
    s.short_attempts = scenario.cell.short_attempts[index];
    s.ofdm_rate = scenario.cell.ofdm_rate;
    s.receiver_commands = scenario.cell.receiver_commands;
    setCosts(s, *scenario.costs);
    s.trace_capacity = 4096;  // same room as transfer_sweep between 4,800-sample observations
    return s;
}

void collect(engine::StationCore& station, StationAudit& audit, End& end, SampleTime limit,
             BatchAudit& batch) {
    using Kind = engine::StationEventKind;
    std::array<engine::StationEvent, 16> events{};
    while (const auto count = station.poll(events)) {
        for (const auto& event : std::span(events).first(count)) {
            if (event.kind != Kind::FileReceived && event.kind != Kind::FileSent) {
                audit.observe(event, end, limit);
                continue;
            }
            batch.observe(event, audit, end, limit);
            if (event.kind == Kind::FileReceived) {
                engine::ReceivedItem item;
                if (!station.takeItem(item)) throw std::runtime_error("missing received content");
                batch.accept(item, audit);
            }
        }
    }
    std::array<engine::CallTrace, 64> records{};
    while (const auto count = station.takeTraces(records))
        for (const auto& row : std::span(records).first(count))
            audit.trace(row, limit);
    audit.drained(station.underruns(), station.droppedSamples(), station.traceOverflowed());
}

}  // namespace

QueueResult runQueue(const Case& scenario, std::span<const BatchItem> items) {
    BatchAudit batch(items);
    const auto& cell = scenario.cell;
    const auto configs = sweep::configsOf(cell, 2);
    const auto caller = settingsFor(scenario, configs[0], 0);
    const auto callee = settingsFor(scenario, configs[1], 1);
    const auto policy = checkedPolicy(caller, callee, cell.band);
    const auto costs = checkedCosts(caller, callee, *scenario.costs);
    sweep::Station a(caller);
    sweep::Station b(callee);
    ObservedCard first(a, configs[0].card);
    ObservedCard second(b, configs[1].card);
    std::array<sim::CardClient*, 2> clients{&first, &second};
    auto air = sweep::airOf(cell, clients, scenario.seed);
    const auto limit = samplesFromSeconds(cell.timeout_s);
    for (const auto& item : items)
        if (!a.core.queueItem(callee.callsign, item.metadata, item.payload))
            throw std::runtime_error("v2 queue failed");
    if (!a.core.call(callee.callsign)) throw std::runtime_error("v2 dial failed");
    const auto bytes = items.back().end;
    StationAudit left{true, wire::hashCallsign(callee.callsign), bytes, cell.band};
    StationAudit right{false, wire::hashCallsign(caller.callsign), bytes, cell.band};
    Result result{};
    do {
        air.run(std::min(kObserve, limit - air.now()));
        collect(a.core, left, result.sender, limit, batch);
        right.burst_seq = left.burst_seq;  // what a Connect after a first burst sends again
        collect(b.core, right, result.receiver, limit, batch);
        result.matches = batch.complete(limit);
    } while (!update(result, air.now(), limit));
    engine::ReceivedItem extra;
    if (a.core.takeItem(extra) || b.core.takeItem(extra))
        throw std::runtime_error("unmatched v2 item");
    batch.check(left, right, result, limit);
    if (result.verdict.delivered && left.last_end > result.verdict.elapsed)
        throw std::runtime_error("DATA playout past confirmed delivery");
    result.v2 = left.evidence;
    result.v2->policy = policy;
    result.v2->costs = costs;
    result.outside_a = first.check(air.spans(0), air.now());
    result.outside_b = second.check(air.spans(1), air.now());
    const auto times = batch.times();
    return {result, {times.begin(), times.end()}};
}

Result runV2(const Case& scenario) {
    const auto items = prepareQueue(scenario, QueueOrder::Single);
    return runQueue(scenario, items).call;
}

}  // namespace ultra::parity
