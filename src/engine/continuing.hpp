#pragma once

// Interrupted streams that a later call goes on with (docs/design/link.md, Resume): what this
// station sent and had acknowledged of its own, and what it holds of its callers'. Memory only: a
// station switched off forgets both, and the next call starts the content anew.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "session/call_types.hpp"
#include "wire/continued_stream.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

class Continuing {
   public:
    // Interrupted streams kept each way, the latest first to stay.
    static constexpr std::size_t kMostKept = 8;

    // The caller's side. What a call to `to` says of the content queued for it: the interrupted
    // stream it goes on with, if its content starts as that one's first unreceipted item does.
    std::optional<wire::ContinuedStream> offer(const wire::Callsign& to,
                                               const link::ContentQueue& queue) const;
    // The call is up: the stream its sender sends, `batch` in its place in the stream it goes on
    // with. Remembered until its outcome.
    link::PreparedBatch started(const session::DataSetup& setup, const wire::Callsign& peer,
                                link::PreparedBatch batch,
                                const std::vector<std::uint8_t>& callsign_item);
    // That sender failed with the stream's first `acknowledged` bytes confirmed, or delivered all.
    void interrupted(std::uint32_t acknowledged);
    void delivered() { sending_.reset(); }

    // The answerer's side. Where the stream `connect` goes on with does, its first byte missing
    // here; 0 if none.
    std::uint32_t heldFor(wire::StationHash caller, const wire::Connect& connect) const;
    // The kept stream the call's goes on with, ready for the rest of it.
    std::optional<link::FileAssembler> assemblerFor(const session::DataSetup& setup) const;
    // What a call's receiver leaves.
    void keep(wire::StationHash caller, std::optional<link::KeptStream> stream);
    void forget(wire::StationHash caller);  // one of its streams proved corrupt

   private:
    struct Sent {
        wire::Callsign peer;
        std::vector<std::uint8_t> bytes;
        std::vector<std::uint32_t> ends;  // its items'
        std::uint32_t first_item;         // where the first begins
        std::uint32_t acknowledged = 0;
        std::uint32_t unreceipted() const;  // where the first item without a receipt begins
    };
    struct Held {
        wire::StationHash caller;
        link::KeptStream stream;
    };
    const Held* find(wire::StationHash caller, const wire::ContinuedStream& stream) const;

    std::deque<Sent> sent_;  // the latest first
    std::optional<Sent> sending_;
    std::deque<Held> held_;  // the latest first
};

}  // namespace ultra::engine
