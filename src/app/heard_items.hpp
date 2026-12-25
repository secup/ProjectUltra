#pragma once

// The messages and files the monitor heard, whole or in part, for a frontend to list
// (docs/design/monitor.md, What a frontend does).

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "app/heard_list.hpp"

namespace ultra::app {

// One item read whole, or what was heard of a turn that is not. It points into the list and lives
// until that changes.
struct HeardItem {
    std::uint64_t id = 0;  // the same at every look, and no other's
    std::chrono::system_clock::time_point at{};
    wire::StationHash from = wire::kNoStation;
    wire::StationHash to = wire::kNoStation;
    const HeardList::Line* line = nullptr;  // the item's; else:
    const monitor::StreamRecord* part = nullptr;
    bool going_on = false;  // the part's call

    const monitor::ItemRead* read() const;
    bool isMessage() const;  // known to be one
};

// All of them, the latest last.
std::vector<HeardItem> heardItems(const HeardList& heard);

// The message, or the file's name, on one line cut after `limit` bytes; "Receiving" and
// "Incomplete" for a part.
std::string itemName(const HeardItem& item, std::size_t limit);
// A part's is what its sender announced or, where that was not heard, what was held of it.
std::string itemSize(const HeardItem& item);
// Whether it can be trusted: "Verified, saved"; "72 % received, unverified".
std::string itemState(const HeardItem& item);

}  // namespace ultra::app
