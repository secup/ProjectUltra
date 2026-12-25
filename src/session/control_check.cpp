#include "session/control_check.hpp"

#include <array>
#include <optional>
#include <variant>

#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::session {

namespace {

// The code a frame of this kind is sent at: a short-call kind only at the exchange's selection.
std::optional<fec::CodeSpec> expectedCode(const wire::FrameBody& body,
                                          std::optional<wire::ControlCode> short_code) {
    return tx::controlCode(tx::kControlModulation, body,
                           wire::isShortCall(body) ? short_code : std::nullopt);
}

}  // namespace

ControlCheck::ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer,
                           std::optional<wire::ControlCode> short_code, CallKeys keys)
    : kind_(kind),
      me_(me),
      peer_(peer),
      own_key_(keys.own),
      key_(wire::callPairKey(peer, me, keys.callee)),
      request_key_(wire::callPairKey(peer, me, keys.own)),
      short_code_(short_code) {}

bool ControlCheck::operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const {
    if (awaitedIdent(info, code)) return true;
    if (kind_ == Acceptance::None) return false;
    if (kind_ == Acceptance::FirstContact) {
        // A callee waiting for frame 3 takes the full Connect too: the caller's fallback.
        if (short_code_ && shortFirstContact(info, code)) return true;
        const wire::CalledStation station{me_, own_key_};
        return wire::firstContactAccepts(info, &station) &&
               code == tx::controlCode(tx::kControlModulation, wire::kLongContentBytes);
    }
    if (info.size() <= wire::kCrcBytes) return false;
    const std::uint32_t key = wire::keyOfBlock(info);
    if (key != key_ && key != request_key_ && key != wire::publicKey()) return false;
    const std::optional<wire::ControlFrame> frame = wire::openControl(info);
    if (!frame) return false;
    // A call request passes only sealed to this station, an Ident only under the public key and
    // from the peer to this station (its key binds neither), every other frame under the call's.
    const bool request = std::holds_alternative<wire::Connect>(frame->body);
    const bool ident = std::holds_alternative<wire::Ident>(frame->body);
    if (ident && (frame->from != peer_ || frame->to != me_)) return false;
    if (key != (request ? request_key_ : ident ? wire::publicKey() : key_)) return false;
    const auto expected = expectedCode(frame->body, short_code_);
    return expected && code == *expected;
}

bool ControlCheck::awaitedIdent(std::span<const std::uint8_t> info,
                                const fec::CodeSpec& code) const {
    if (ident_from_ == wire::kNoStation || info.size() <= wire::kCrcBytes ||
        wire::keyOfBlock(info) != wire::publicKey())
        return false;
    const std::optional<wire::ControlFrame> frame = wire::openControl(info);
    return frame && std::holds_alternative<wire::Ident>(frame->body) &&
           frame->from == ident_from_ && frame->to == me_ &&
           code == expectedCode(frame->body, std::nullopt);
}

// The caller is unknown until frame 3: the block names its sender, and its CRC must pass under
// that sender's pair key with this station bound to this station's callsign, as a long first
// contact's does: a twin of this station's hash fails it.
bool ControlCheck::shortFirstContact(std::span<const std::uint8_t> info,
                                     const fec::CodeSpec& code) const {
    if (info.size() != wire::kShortBlockBytes) return false;
    const std::optional<wire::ControlFrame> frame = wire::openControl(info);
    if (!frame || frame->to != me_ || !std::holds_alternative<wire::ShortConnect>(frame->body))
        return false;
    const std::uint32_t key = wire::callPairKey(frame->from, me_, own_key_);
    if (!wire::infoBlockAccepts(info, &key)) return false;
    const auto expected = expectedCode(frame->body, short_code_);
    return expected && code == *expected;
}

SignatureCheck::SignatureCheck(wire::StationHash me, bool calls, wire::StationHash answer_from)
    : me_(me), calls_(calls), answer_from_(answer_from) {}

bool SignatureCheck::operator()(std::span<const std::uint8_t> info,
                                const fec::CodeSpec& code) const {
    for (const wire::SignatureKind kind :
         {wire::SignatureKind::Call, wire::SignatureKind::Answer}) {
        if (code != tx::signatureCode(kind)) continue;
        const wire::StationHash awaited =
            kind == wire::SignatureKind::Call ? (calls_ ? me_ : wire::kNoStation) : answer_from_;
        if (awaited == wire::kNoStation) return false;
        const auto signature = wire::openSignature(info, kind);
        return signature && signature->station == awaited;
    }
    return false;
}

}  // namespace ultra::session
