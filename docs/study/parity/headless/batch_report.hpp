#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string_view>

#include "batch_call.hpp"
#include "case_contract.hpp"
#include "v2_bounds.hpp"

namespace ultra::parity {

struct BatchLabels {
    std::string_view kind;
    std::string_view fading;
};

inline void writeBatch(std::ostream& out, const Case& c, std::span<const BatchItem> items,
                       const QueueResult& result, BatchLabels labels) {
    if (!result.call.v2) throw std::runtime_error("missing mixed-call station record");
    const auto& v2 = *result.call.v2;
    const auto verdict = result.call.verdict;
    if (items.size() != 2 || result.times.size() != items.size() || v2.policy != "provisional" ||
        v2.costs != c.costs->name)
        throw std::runtime_error("incomplete mixed-call evidence");
    boundsOf(c.cell, v2, verdict);
    const auto bursts = std::accumulate(v2.bursts.begin(), v2.bursts.end(), std::uint64_t{0});
    const auto members = std::accumulate(v2.members.begin(), v2.members.end(), std::uint64_t{0});
    out.precision(17);
    out << "seed,band,fading,snr_db,dial_hz,if_filter,costs,limit,setup,fallback,picked_rung,first_"
           "sent_"
           "rung,"
           "bursts,members,elapsed,timeout,delivered,index,kind,bytes,encoded,received,confirmed\n";
    std::uint32_t previous = 0;
    for (std::size_t i = 0; i < items.size(); ++i) {
        const auto& item = items[i];
        const auto& times = result.times[i];
        const bool file = item.metadata.type == link::ContentType::File;
        out << c.seed << ',' << bandName(c.cell.band) << ',' << labels.fading << ','
            << c.cell.paths[0].snr_db << ',' << c.cell.radios.dial_hz << ',' << c.if_filter << ','
            << v2.costs << ',' << timeoutSamples(c.cell.timeout_s) << ',' << v2.setup << ','
            << v2.fallback << ',' << static_cast<unsigned>(v2.picked_rung.value) << ','
            << static_cast<unsigned>(v2.first_sent_rung.value) << ',' << bursts << ',' << members
            << ',' << verdict.elapsed << ',' << verdict.timeout << ',' << verdict.delivered << ','
            << i << ',' << (file ? labels.kind : "status") << ',' << item.payload.size() << ','
            << item.end - previous << ',' << times.received << ',' << times.confirmed << '\n';
        previous = item.end;
    }
}

inline void runBatch(const Case& c, QueueOrder order, std::string_view kind,
                     std::string_view fading) {
    const auto items = prepareQueue(c, order);
    const auto result = runQueue(c, items);
    const auto pending = c.directory / "batch.partial";
    std::ofstream out(pending);
    writeBatch(out, c, items, result, {kind, fading});
    out.close();
    if (!out) throw std::runtime_error("cannot write mixed call");
    std::filesystem::rename(pending, c.directory / "batch.csv");
}

}  // namespace ultra::parity
