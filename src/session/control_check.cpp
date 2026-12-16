#include "session/control_check.hpp"

#include <array>

#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::session {

ControlCheck::ControlCheck(Acceptance kind, wire::StationHash me, wire::StationHash peer)
    : kind_(kind), me_(me), key_(wire::pairKey(peer, me)) {}

bool ControlCheck::operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const {
    // The two call waveforms carry the same code at each length.
    constexpr Modulation kControl = Modulation::Fsk16;
    if (kind_ == Acceptance::None) return false;
    if (kind_ == Acceptance::FirstContact)
        return wire::firstContactAccepts(info, &me_) &&
               rx::sameCode(code, tx::controlCode(kControl, wire::kLongContentBytes));

    if (info.size() != wire::kShortContentBytes + wire::kCrcBytes &&
        info.size() != wire::kLongContentBytes + wire::kCrcBytes)
        return false;
    if (!wire::infoBlockAccepts(info, &key_)) return false;
    std::array<std::uint8_t, wire::kLongContentBytes> buffer{};
    const auto content = std::span(buffer).first(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    const auto frame = wire::parseControl(content);
    return frame &&
           rx::sameCode(code, tx::controlCode(kControl, wire::controlContentBytes(frame->body)));
}

}  // namespace ultra::session
