#pragma once

// The calls a listener follows: who, how far each stream was read, how each ended.

#include <cstddef>
#include <deque>
#include <span>
#include <vector>

#include "link/item_search.hpp"
#include "monitor/heard.hpp"
#include "monitor/key_ring.hpp"

namespace ultra::monitor {

struct Call {
    CallRecord record;
    std::vector<link::ItemSearch> streams{};  // record.streams' bytes, in the same order
};

class CallBook {
   public:
    // Ended calls stay, with their streams, for a key that comes late; the oldest ended one goes
    // first. A stream holds what was on the air, under 1 kB/s: 32 calls are hours of it.
    static constexpr std::size_t kMaxCalls = 32;

    // The call a key belongs to: known by its seq, else one between the same two stations whose seq
    // was not known, else a new one.
    Call& of(const PathKey& key, Band band, SampleTime at);
    // The latest open call between two stations, either way.
    Call* between(wire::StationHash a, wire::StationHash b);
    // That, or a new one of unknown seq: a descriptor names both ends and no call.
    Call& ofBurst(wire::StationHash from, wire::StationHash to, Band band, SampleTime at);
    // The call of that seq between them, ended or not: an Ident can follow its call's end.
    Call* ofSeq(wire::StationHash a, wire::StationHash b, std::uint16_t seq);
    Call* find(CallNumber number);

    // The open calls on `band` with nothing heard since `before`.
    std::vector<CallNumber> silentSince(Band band, SampleTime before) const;

    const std::deque<Call>& calls() const { return calls_; }

   private:
    Call& open(const CallRecord& record);

    std::deque<Call> calls_;  // in order of number
    CallNumber last_number_ = kNoCall;
};

struct Placed {
    std::vector<link::FoundItem> items;
    std::vector<link::DescribedItem> described;
    bool again;  // every byte of it was held before
};
// Something of the call was heard at `at`. One given up for lost goes on.
void noteEvidence(CallRecord& record, SampleTime at);
// Places a DATA payload, opened under `key`, in its turn's stream; what it completed.
Placed place(Call& call, const PathKey& key, const wire::DataFrame& frame);

// The callsigns an identification among the call's frames gives.
void noteIdent(CallRecord& record, const wire::ControlFrame& frame);

}  // namespace ultra::monitor
