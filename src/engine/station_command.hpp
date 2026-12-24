#pragma once

// What the frontend gives control: the operator's commands, and the content they queue.

#include <cstdint>

#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// An operator command, carried out in the order given.
struct Command {
    enum class Kind : std::uint8_t {
        Call,
        HangUp,
        TakeCalls,
        RefuseCalls,
        SendFile,
        QueueItem,
        DropItems,
    };
    Kind kind = Kind::HangUp;
    wire::Callsign to{};    // Call, QueueItem or DropItems
    link::FileStream file;  // prepared content
};

struct PeerQueue {
    wire::Callsign peer;
    link::ContentQueue items;
};

}  // namespace ultra::engine
