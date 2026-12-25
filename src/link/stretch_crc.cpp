#include "link/stretch_crc.hpp"

#include "wire/info_block.hpp"

namespace ultra::link {

std::uint32_t StretchCrc::of(std::span<const std::uint8_t> bytes, std::size_t from, std::size_t to,
                             std::uint64_t& read) {
    while (kept_.size() * kSpacing <= to) {
        const std::size_t next = (kept_.size() - 1) * kSpacing;
        kept_.push_back(wire::crc32cAfter(kept_.back(), bytes.subspan(next, kSpacing)));
        read += kSpacing;
    }
    return wire::crc32cOfLast(upTo(bytes, to, read), upTo(bytes, from, read),
                              static_cast<std::uint32_t>(to - from));
}

std::uint32_t StretchCrc::upTo(std::span<const std::uint8_t> bytes, std::size_t end,
                               std::uint64_t& read) const {
    const std::size_t rest = end % kSpacing;
    read += rest;
    return wire::crc32cAfter(kept_[end / kSpacing], bytes.subspan(end - rest, rest));
}

}  // namespace ultra::link
