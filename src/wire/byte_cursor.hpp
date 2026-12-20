#pragma once

// The control frame's byte cursors: big-endian fields written into, and read from, a frame's
// content in order (wire.md, Layouts). Internal to control_frame.cpp.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/station.hpp"

namespace ultra::wire::detail {

class Writer {
   public:
    explicit Writer(std::span<std::uint8_t> out) : out_(out) {}
    void byte(std::uint8_t value) { out_[at_++] = value; }
    void u16(std::uint16_t value) {
        byte(static_cast<std::uint8_t>(value >> 8));
        byte(static_cast<std::uint8_t>(value));
    }
    void station(StationHash hash) {
        byte(static_cast<std::uint8_t>(hash.value >> 16));
        u16(static_cast<std::uint16_t>(hash.value));
    }
    void callsign(const Callsign& callsign) {
        packCallsign(callsign, out_.subspan(at_).first<kCallsignBytes>());
        at_ += kCallsignBytes;
    }

   private:
    std::span<std::uint8_t> out_;
    std::size_t at_ = 0;
};

class Reader {
   public:
    explicit Reader(std::span<const std::uint8_t> in) : in_(in) {}
    std::uint8_t byte() { return in_[at_++]; }
    std::uint16_t u16() {
        const auto high = static_cast<std::uint16_t>(byte() << 8);
        return static_cast<std::uint16_t>(high | byte());
    }
    StationHash station() {
        const std::uint32_t high = std::uint32_t{byte()} << 16;
        return {high | u16()};
    }
    std::optional<Callsign> callsign() {
        const auto field = in_.subspan(at_).first<kCallsignBytes>();
        at_ += kCallsignBytes;
        return unpackCallsign(field);
    }
    // Whether every byte after the fields read is zero.
    bool restIsZero() const {
        return std::all_of(in_.begin() + static_cast<std::ptrdiff_t>(at_), in_.end(),
                           [](std::uint8_t b) { return b == 0; });
    }

   private:
    std::span<const std::uint8_t> in_;
    std::size_t at_ = 0;
};

}  // namespace ultra::wire::detail
