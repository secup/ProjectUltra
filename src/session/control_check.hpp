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
//
// A call request (Connect, ShortConnect) uses this station's own callsign key, even for a
// crossed or renewed call. Other private controls use the callee's key. An Ident uses
// wire::publicKey() so a monitor can read the sender's name and the peer's when known.
// ControlCheck requires both addresses to match. CallControl checks the live sequence and
// any known callsigns before identifying the peer.
struct CallKeys {
    std::uint32_t own;
    std::uint32_t callee;
    friend bool operator==(const CallKeys&, const CallKeys&) = default;
};

class ControlCheck {
   public:
    ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer,
                 std::optional<wire::ControlCode> short_code, CallKeys keys);
    // Beside whatever else passes, the closing Ident of `peer`, whose call has ended.
    void awaitIdent(wire::StationHash peer) { ident_from_ = peer; }
    bool operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;

   private:
    bool awaitedIdent(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;
    bool shortFirstContact(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const;

    Acceptance kind_;
    wire::StationHash me_;
    wire::StationHash peer_;
    std::uint32_t own_key_;
    std::uint32_t key_;          // the call's frames from the peer
    std::uint32_t request_key_;  // a call request from the peer, sealed to this station
    std::optional<wire::ControlCode> short_code_;
    wire::StationHash ident_from_ = wire::kNoStation;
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
