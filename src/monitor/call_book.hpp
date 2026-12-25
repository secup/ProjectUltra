#pragma once

// The calls a listener follows: who, how far each stream was read, how each ended.

#include <cstddef>
#include <deque>
#include <span>
#include <utility>
#include <vector>

#include "link/item_search.hpp"
#include "monitor/heard.hpp"
#include "monitor/key_ring.hpp"
#include "monitor/names.hpp"
#include "wire/data_frame.hpp"

namespace ultra::monitor {

struct Call {
    CallRecord record;
    std::vector<link::ItemSearch> streams{};  // record.streams' bytes, in the same order
};

struct Placed {
    std::vector<link::FoundItem> items;
    std::vector<link::DescribedItem> described;
    bool again;  // every byte of it was held before
};

class CallBook {
   public:
    // Ended calls stay, with their streams, for a key that comes late; the oldest ended one goes
    // first.
    static constexpr std::size_t kMaxCalls = 32;
    // What the streams of all calls hold: two of the longest there are, nine hours of the air at
    // under 1 kB/s. Past it the oldest stream is forgotten, though not what was told of it.
    static constexpr std::size_t kMaxHeldBytes = std::size_t{2} * wire::kStreamLimit;

    // The call a key belongs to: known by its seq, else one between the same two stations whose seq
    // was not known, else a new one.
    Call& of(const PathKey& key, Band band, SampleTime at);
    // The latest open call between two stations, either way.
    Call* between(wire::StationHash a, wire::StationHash b);
    // That, or a new one of unknown seq: a descriptor names both ends and no call. It may be the
    // one given up for lost that goes on, or another: a frame that names its seq tells.
    Call& ofBurst(wire::StationHash from, wire::StationHash to, Band band, SampleTime at);
    // The call of that seq between them, ended or not: an Ident can follow its call's end. To one
    // given up for lost goes what was heard since between the two under no seq, for two stations
    // are in one call at a time.
    Call* ofSeq(wire::StationHash a, wire::StationHash b, std::uint16_t seq);
    Call* find(CallNumber number);
    struct Resumed {
        CallNumber was;
        CallNumber is;
    };
    // The calls taken into another since the last call.
    std::vector<Resumed> takeResumed() { return std::exchange(resumed_, {}); }

    // Places a DATA payload, opened under `key`, in its turn's stream; what it completed.
    Placed place(Call& call, const PathKey& key, const wire::DataFrame& frame);
    std::size_t heldBytes() const { return held_bytes_; }

    // The open calls on `band` with nothing heard since `before`.
    std::vector<CallNumber> silentSince(Band band, SampleTime before) const;

    const std::deque<Call>& calls() const { return calls_; }

   private:
    Call& open(const CallRecord& record);
    CallNumber resume(CallNumber lost);
    // False when there is none but `kept`.
    bool forgetOldest(const link::ItemSearch& kept);

    std::deque<Call> calls_;  // in order of number
    CallNumber last_number_ = kNoCall;
    std::vector<Resumed> resumed_;
    std::size_t held_bytes_ = 0;
};

// Something of the call was heard at `at`. One given up for lost goes on.
void noteEvidence(CallRecord& record, SampleTime at);

// The callsigns an identification among the call's frames gives.
void noteIdent(CallRecord& record, const wire::ControlFrame& frame);
// The callee's key is its callsign's: proven by a checksum, it proves the remembered callsign.
void nameCallee(CallRecord& record, const PathKey& key, const Names& names);

}  // namespace ultra::monitor
