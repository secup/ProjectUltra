#include "monitor/call_book.hpp"

#include <algorithm>
#include <ranges>

namespace ultra::monitor {

namespace {

bool joins(const CallRecord& call, wire::StationHash a, wire::StationHash b) {
    return (call.caller == a && call.callee == b) || (call.caller == b && call.callee == a);
}

}  // namespace

Call& CallBook::open(const CallRecord& record) {
    if (calls_.size() == kMaxCalls) {
        const auto ended =
            std::ranges::find_if(calls_, [](const Call& c) { return c.record.end.has_value(); });
        calls_.erase(ended != calls_.end() ? ended : calls_.begin());
    }
    calls_.push_back({.record = record});
    calls_.back().record.number = ++last_number_;
    return calls_.back();
}

Call& CallBook::of(const PathKey& key, Band band, SampleTime at) {
    for (Call& call : calls_ | std::views::reverse) {
        const CallRecord& r = call.record;
        if (r.seq == key.call.seq && r.caller == key.call.caller && r.callee == key.call.callee)
            return call;
    }
    Call* unnamed = between(key.call.caller, key.call.callee);
    if (unnamed == nullptr || unnamed->record.seq)
        return open({.number = kNoCall,
                     .band = band,
                     .caller = key.call.caller,
                     .callee = key.call.callee,
                     .seq = key.call.seq,
                     .first = at,
                     .last = at});
    CallRecord& r = unnamed->record;
    r.caller = key.call.caller;
    r.callee = key.call.callee;
    r.seq = key.call.seq;
    return *unnamed;
}

Call* CallBook::between(wire::StationHash a, wire::StationHash b) {
    for (Call& call : calls_ | std::views::reverse)
        if (!call.record.end && joins(call.record, a, b)) return &call;
    return nullptr;
}

Call& CallBook::ofBurst(wire::StationHash from, wire::StationHash to, Band band, SampleTime at) {
    if (Call* known = between(from, to)) return *known;
    return open(
        {.number = kNoCall, .band = band, .caller = from, .callee = to, .first = at, .last = at});
}

Call* CallBook::find(CallNumber number) {
    const auto found =
        std::ranges::find_if(calls_, [number](const Call& c) { return c.record.number == number; });
    return found != calls_.end() ? &*found : nullptr;
}

std::vector<CallNumber> CallBook::silentSince(SampleTime before) const {
    std::vector<CallNumber> silent;
    for (const Call& call : calls_)
        if (!call.record.end && call.record.last < before) silent.push_back(call.record.number);
    return silent;
}

std::vector<link::DeliveredItem> place(Call& call, const std::optional<Opening>& opening,
                                       const wire::DataFrame& frame) {
    if (!call.stream)
        call.stream = opening ? link::FileAssembler(
                                    opening->callsign_item ? call.record.caller : wire::kNoStation,
                                    opening->payload_bytes)
                              : link::FileAssembler::openEnded();
    link::FileAssembler& stream = *call.stream;
    stream.add(frame.header.offset, frame.payload);
    std::vector<link::DeliveredItem> items = stream.finishBurst();
    call.record.bytes_held = stream.heldBytes();
    call.record.bytes_total = stream.streamBytes();
    if (stream.caller()) call.record.caller_sign = stream.caller();
    return items;
}

}  // namespace ultra::monitor
