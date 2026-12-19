#pragma once

// Prepare the operator's queue before dialling. Offsets are measured before
// the short caller's identification is added, just as in StationCore.
#include <cstdint>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "batch_audit.hpp"
#include "link/queued_content.hpp"
#include "parity_call.hpp"
#include "payload.hpp"
#include "wire/data_frame.hpp"

namespace ultra::parity {

enum class QueueOrder : std::uint8_t { Single, StatusFirst, StatusLast };

inline std::vector<BatchItem> prepareQueue(const Case& scenario, QueueOrder order) {
    // As in the plan reader, admit the same application sizes even when compression
    // would leave room for more. The short caller's ID can force a full Connect.
    if (order != QueueOrder::Single &&
        (!scenario.file ||
         !payloadFits(true, scenario.payload.size() + 20 + link::kFileHeaderBytes)))
        throw std::invalid_argument("file or log must fit with status");
    std::vector<BatchItem> items;
    const auto add = [&](Payload data) {
        const auto meta = data.file ? link::ItemMetadata{link::ContentType::File, "sample.bin"}
                                    : link::ItemMetadata{};
        const auto encoded = link::encodeItem(meta, data.bytes);
        const auto start = items.empty() ? 0U : items.back().end;
        if (!encoded || encoded->bytes.size() > wire::kStreamLimit - start)
            throw std::invalid_argument("queue does not fit one call");
        const auto end = start + static_cast<std::uint32_t>(encoded->bytes.size());
        items.push_back({meta, std::move(data.bytes), end});
    };
    if (order == QueueOrder::StatusFirst) add(payloadFor("status", 20, scenario.seed));
    add({scenario.file, scenario.payload});
    if (order == QueueOrder::StatusLast) add(payloadFor("status", 20, scenario.seed));
    return items;
}

struct QueueResult {
    Result call;
    std::vector<ItemTimes> times;
};

QueueResult runQueue(const Case& scenario, std::span<const BatchItem> items);

}  // namespace ultra::parity
