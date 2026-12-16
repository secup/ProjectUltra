#pragma once

#include <cstdint>
#include <optional>
#include <span>

#include "rx/acceptance.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::session {

enum class Acceptance : std::uint8_t { None, FirstContact, FromPeer };

// A call's control check, including while it carries DATA. Its code must match the kind
// before a successful decode can close the receiver's search for a longer frame. `short_code`
// admits the short call's frame of the exchange at that code (session.md, A short call): with
// FirstContact the caller's ShortConnect to this station, from any sender; with FromPeer the
// peer's ShortConnectAck. Without it, neither short kind passes.
class ControlCheck {
   public:
    ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer,
                 std::optional<wire::ControlCode> short_code);
    bool operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;

   private:
    bool shortFirstContact(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;

    Acceptance kind_;
    wire::StationHash me_;
    std::uint32_t key_;
    std::optional<wire::ControlCode> short_code_;
};

// The short call's signatures this station awaits (session.md, A short call): a call to it while
// it takes signature calls, the answer of `answer_from` while its answer window is open. rx
// pins the awaited station's hash; this check refuses any other parse.
class SignatureCheck {
   public:
    SignatureCheck(wire::StationHash me, bool calls, wire::StationHash answer_from);
    bool operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;
    bool awaitsAny() const { return calls_ || answer_from_ != wire::kNoStation; }

   private:
    wire::StationHash me_;
    bool calls_;
    wire::StationHash answer_from_;
};

}  // namespace ultra::session
