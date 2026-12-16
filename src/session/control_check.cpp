#include "session/control_check.hpp"

#include <array>
#include <optional>

#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::session {

ControlCheck::ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer)
    : kind_(kind), me_(me), key_(wire::pairKey(peer, me)) {}

bool ControlCheck::operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const {
    if (kind_ == Acceptance::None) return false;
    if (kind_ == Acceptance::FirstContact)
        return wire::firstContactAccepts(info, &me_) &&
               code == tx::controlCode(tx::kControlModulation, wire::kLongContentBytes);

    if (info.size() != wire::kShortContentBytes + wire::kCrcBytes &&
        info.size() != wire::kLongContentBytes + wire::kCrcBytes)
        return false;
    if (!wire::infoBlockAccepts(info, &key_)) return false;
    std::array<std::uint8_t, wire::kLongContentBytes> buffer{};
    const auto content = std::span(buffer).first(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    const auto frame = wire::parseControl(content);
    if (!frame) return false;
    const auto expected = tx::controlCode(tx::kControlModulation, frame->body, std::nullopt);
    return expected && code == *expected;
}

}  // namespace ultra::session
