#pragma once

#include <cstdint>
#include <span>

#include "rx/acceptance.hpp"
#include "wire/station.hpp"

namespace ultra::session {

enum class Acceptance : std::uint8_t { None, FirstContact, FromPeer };

// A call's control check, including while it carries DATA. Its code must match the kind
// before a successful decode can close the receiver's search for a longer frame.
class ControlCheck {
   public:
    ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer);
    bool operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;

   private:
    Acceptance kind_;
    wire::StationHash me_;
    std::uint32_t key_;
};

}  // namespace ultra::session
