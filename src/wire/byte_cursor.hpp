#pragma once

// The control frame's byte cursors: big-endian fields written into, and read from, a frame's
// content in order (wire.md, Layouts). Internal to control_frame.cpp.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/continued_stream.hpp"
#include "wire/station.hpp"

namespace ultra::wire::detail {

// What a Connect's stream begins with (its byte 25): 0, an item of its own.
inline constexpr std::uint8_t kCallsignItem = 1;
inline constexpr std::uint8_t kContinued = 2;

class Writer {
   public:
    explicit Writer(std::span<std::uint8_t> out) : out_(out) {}
    void byte(std::uint8_t value) { out_[at_++] = value; }
    void u16(std::uint16_t value) {
        byte(static_cast<std::uint8_t>(value >> 8));
        byte(static_cast<std::uint8_t>(value));
    }
    void u24(std::uint32_t value) {
        byte(static_cast<std::uint8_t>(value >> 16));
        u16(static_cast<std::uint16_t>(value));
    }
    void station(StationHash hash) { u24(hash.value); }
    // A Connect's word on how its stream begins; what it does not say stays zero.
    void streamStart(bool callsign_item, const std::optional<ContinuedStream>& stream) {
        assert(!callsign_item || !stream);
        if (callsign_item) byte(kCallsignItem);
        if (!stream) return;
        byte(kContinued);
        u24(stream->start);
        u24(stream->held);
        u16(static_cast<std::uint16_t>(stream->crc >> 16));
        u16(static_cast<std::uint16_t>(stream->crc));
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
    std::uint32_t u24() {
        const std::uint32_t high = std::uint32_t{byte()} << 16;
        return high | u16();
    }
    StationHash station() { return {u24()}; }
    // False on a word that is none, or one that goes on with nothing acknowledged.
    bool streamStart(bool& callsign_item, std::optional<ContinuedStream>& stream) {
        const std::uint8_t begins = byte();
        callsign_item = begins == kCallsignItem;
        if (begins != kContinued) return begins < kContinued;
        const std::uint32_t start = u24();
        const std::uint32_t held = u24();
        const std::uint32_t high = u16();
        stream = ContinuedStream{.start = start, .held = held, .crc = high << 16 | u16()};
        return start < held;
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
