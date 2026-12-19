#pragma once

// The tone ACK's tests: an ACK sent into the window a station expects its peer's answer in, heard
// over the simulated air, and the window's events from rx::AckReceiver.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/bits.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"
#include "wire/ack_word.hpp"

namespace ultra::rx::test {

inline constexpr fec::CodeSpec kAckCode{.info_bits = 56, .air_bits = phy::kAckAirBits};
inline constexpr std::size_t kAckLead = 48'000;    // silence before the window opens
inline constexpr std::size_t kAckWindow = 72'000;  // 1.5 s: link's bound on when an ACK starts

// An ACK `offset` samples into a window that opens after kAckLead of silence.
struct SentAck {
    std::vector<float> audio;
    std::vector<std::vector<std::uint8_t>> infos;
    std::size_t start;  // the ACK's first sample
};

// The ACK of the information block `info`, in `code`'s length, the audio running `span` past the
// window's opening plus an ACK and kAckLead.
inline SentAck ackOf(std::vector<std::uint8_t> info, std::size_t offset,
                     fec::CodeSpec code = kAckCode, std::size_t span = kAckWindow) {
    SentAck sent{.audio = std::vector<float>(kAckLead + offset, 0.0F),
                 .infos = {std::move(info)},
                 .start = kAckLead + offset};
    const fec::Codec codec(code);
    std::vector<std::uint8_t> air(code.air_bits / 8);
    codec.encode(sent.infos[0], air);
    std::vector<std::uint8_t> bits;
    bits.reserve(code.air_bits);
    for (std::size_t i = 0; i < code.air_bits; ++i)
        bits.push_back(static_cast<std::uint8_t>(bitOf(air, i)));
    phy::ackModulate(bits, kPeak, sent.audio);
    sent.audio.resize(kAckLead + span + phy::ackSamples(code.air_bits) + kAckLead, 0.0F);
    return sent;
}

inline SentAck ackAt(std::size_t offset, std::uint64_t seed) {
    return ackOf(randomInfo(kAckCode.info_bits / 8, seed), offset);
}

// wire's check under `key`, the key held by value (the acceptance outlives the caller's frame).
inline Acceptance ackUnder(std::uint32_t key) {
    return [key](std::span<const std::uint8_t> block, const fec::CodeSpec&) {
        return wire::ackAccepts(block, &key);
    };
}

// The window's events under `accepts`, the audio pushed `chunk` samples at a time (0: at once),
// the window `width` samples from its first start to its last.
inline std::vector<AckEvent> receiveAck(const Heard& heard, Acceptance accepts,
                                        std::size_t chunk = 0, double cfo_hz = Air{}.dial_offset_hz,
                                        std::size_t width = kAckWindow) {
    AckReceiver receiver;
    const SampleTime open =
        static_cast<SampleTime>(kAckLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = open,
                     .to = open + static_cast<SampleTime>(width),
                     .cfo_hz = cfo_hz,
                     .accepts = std::move(accepts),
                     .code = kAckCode});
    std::vector<AckEvent> events;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size();) {
        const std::size_t take = chunk == 0 ? audio.size() : std::min(chunk, audio.size() - at);
        receiver.push(audio.subspan(at, take), events);
        at += take;
    }
    return events;
}

// The same, accepting the blocks sent.
inline std::vector<AckEvent> receive(const SentAck& sent, const Heard& heard, std::size_t chunk = 0,
                                     double cfo_hz = Air{}.dial_offset_hz) {
    return receiveAck(heard, sentBlocks(sent.infos), chunk, cfo_hz);
}

}  // namespace ultra::rx::test
