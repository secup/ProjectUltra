#include "monitor/call_book.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <ranges>
#include <utility>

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
        const auto gone = ended != calls_.end() ? ended : calls_.begin();
        for (const link::ItemSearch& stream : gone->streams)
            held_bytes_ -= stream.heldBytes();
        calls_.erase(gone);
    }
    calls_.push_back({.record = record});
    calls_.back().record.number = ++last_number_;
    return calls_.back();
}

Call& CallBook::of(const PathKey& key, Band band, SampleTime at) {
    const CallId& id = key.call;
    Call* known = ofSeq(id.caller, id.callee, id.seq);
    if (known == nullptr) known = between(id.caller, id.callee);
    if (known == nullptr || (known->record.seq && known->record.seq != id.seq))
        known = &open({.number = kNoCall,
                       .band = band,
                       .caller = id.caller,
                       .callee = id.callee,
                       .first = at,
                       .last = at});
    CallRecord& r = known->record;
    // Who called is known where the callee's key is, or the call's request was read.
    if (!r.seq || key.callee_key || key.opening) {
        if (r.caller != id.caller) std::swap(r.caller_sign, r.callee_sign);
        r.caller = id.caller;
        r.callee = id.callee;
    }
    r.seq = id.seq;
    return *known;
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

Call* CallBook::ofSeq(wire::StationHash a, wire::StationHash b, std::uint16_t seq) {
    for (Call& call : calls_ | std::views::reverse)
        if (call.record.seq == seq && joins(call.record, a, b))
            return call.record.end == CallEnd::Lost ? find(resume(call.record.number)) : &call;
    return nullptr;
}

// Nothing is placed in a call of unknown seq: its bursts and ACKs are all there is to take over.
CallNumber CallBook::resume(CallNumber lost) {
    CallRecord& record = find(lost)->record;
    const Call* const since = between(record.caller, record.callee);
    if (since == nullptr || since->record.seq || since->record.number < lost) return lost;
    const CallNumber was = since->record.number;
    record.last = std::max(record.last, since->record.last);
    record.frames_missed += since->record.frames_missed;
    record.acks += since->record.acks;
    std::erase_if(calls_, [was](const Call& c) { return c.record.number == was; });
    resumed_.push_back({.was = was, .is = lost});
    return lost;
}

Call* CallBook::find(CallNumber number) {
    const auto found =
        std::ranges::find_if(calls_, [number](const Call& c) { return c.record.number == number; });
    return found != calls_.end() ? &*found : nullptr;
}

std::vector<CallNumber> CallBook::silentSince(Band band, SampleTime before) const {
    std::vector<CallNumber> silent;
    for (const Call& call : calls_)
        if (!call.record.end && call.record.band == band && call.record.last < before)
            silent.push_back(call.record.number);
    return silent;
}

namespace {

// The bytes a stream was announced to have, unless its field is at its limit (wire.md, Connect) or
// they are not all this call's.
std::optional<std::size_t> totalOf(const PathKey& key) {
    if (key.turn != 0 || !key.opening || key.opening->continued) return std::nullopt;
    const std::uint16_t announced = key.opening->payload_bytes;
    const bool says = announced != 0 && announced != std::numeric_limits<std::uint16_t>::max();
    return says ? std::optional<std::size_t>(announced) : std::nullopt;
}

}  // namespace

void noteEvidence(CallRecord& record, SampleTime at) {
    record.last = std::max(record.last, at);
    if (record.end == CallEnd::Lost) record.end.reset();
}

Placed CallBook::place(Call& call, const PathKey& key, const wire::DataFrame& frame) {
    CallRecord& record = call.record;
    const auto known = std::ranges::find_if(record.streams, [&](const StreamRecord& s) {
        return s.turn == key.turn && s.from == key.from();
    });
    const auto index = static_cast<std::size_t>(known - record.streams.begin());
    if (known == record.streams.end()) {
        record.streams.push_back({.from = key.from(), .turn = key.turn});
        call.streams.emplace_back(key.from());
    }
    StreamRecord& told = record.streams[index];
    link::ItemSearch& stream = call.streams[index];
    const std::size_t before = stream.heldBytes();
    stream.add(frame.header.offset, frame.payload);
    const std::size_t added = stream.heldBytes() - before;
    Placed placed{.items = stream.take(),
                  .described = stream.takeDescribed(),
                  .again = !frame.payload.empty() && added == 0};
    told.held += added;
    told.holes = stream.holes();
    if (!told.total) told.total = totalOf(key);
    told.items += placed.items.size();
    if (stream.sender())
        (key.from() == record.caller ? record.caller_sign : record.callee_sign) = stream.sender();
    held_bytes_ += added;
    while (held_bytes_ > kMaxHeldBytes && forgetOldest(stream)) {
    }
    return placed;
}

bool CallBook::forgetOldest(const link::ItemSearch& kept) {
    for (Call& call : calls_)
        for (std::size_t i = 0; i < call.streams.size(); ++i) {
            link::ItemSearch& stream = call.streams[i];
            if (&stream == &kept || stream.heldBytes() == 0) continue;
            held_bytes_ -= stream.heldBytes();
            stream = link::ItemSearch(call.record.streams[i].from);
            return true;
        }
    return false;
}

void noteIdent(CallRecord& record, const wire::ControlFrame& frame) {
    const auto* ident = std::get_if<wire::Ident>(&frame.body);
    if (ident == nullptr) return;
    const bool by_caller = record.caller == frame.from;
    (by_caller ? record.caller_sign : record.callee_sign) = ident->station;
    if (ident->peer) (by_caller ? record.callee_sign : record.caller_sign) = ident->peer;
}

void nameCallee(CallRecord& record, const PathKey& key, const Names& names) {
    if (!key.callee_key) return;
    for (const Names::Name& name : names.of(record.callee))
        if (name.key == *key.callee_key) record.callee_sign = name.callsign;
}

}  // namespace ultra::monitor
