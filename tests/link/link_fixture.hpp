#pragma once

// The link tests' shared air: two stations on one clock, three robust rungs with distinct burst
// lengths and windows, so a wrong rung shows in every end and every window.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "link/turns.hpp"

namespace link_fixture {

using ultra::RungCode;
using ultra::SampleTime;

// Both stations on one clock (the air's), deaf-afters announced: A sends, B acknowledges.
inline constexpr ultra::link::PeerTiming kA{.my_deaf_after = 4800, .peer_deaf_after = 9600};
inline constexpr ultra::link::PeerTiming kB{.my_deaf_after = 9600, .peer_deaf_after = 4800};
inline constexpr SampleTime kSlot = 245760;       // one member (a 5.12 s frame)
inline constexpr SampleTime kChirp = 57600;       // the burst's chirp
inline constexpr SampleTime kAckSamples = 99840;  // a fixture: the rendered ACK's length is tx's

inline constexpr RungCode kRung1{1};
inline constexpr RungCode kRung2{2};
inline constexpr RungCode kRung3{3};

inline constexpr std::optional<RungCode> kNothing = std::nullopt;  // no DATA member decoded

// Frame n's piece: two bytes at stream offset 2n (ARQ carries it whole, whatever it holds).
inline ultra::link::StreamPiece payloadOf(int n) {
    return {.offset = static_cast<std::uint32_t>(2 * n),
            .bytes = {static_cast<std::uint8_t>(n), 0xA5}};
}

inline ultra::link::WindowRule fixedWindow(std::size_t w) {
    return [w](RungCode) { return w; };
}

// Rung 1's bursts hold one slot, rung 2's three (the 19 s rule on the 16-FSK shapes), rung 3's
// six (DQPSK's shorter members).
inline std::size_t windowOf(RungCode rung) {
    if (rung == kRung1) return 1;
    return rung == kRung2 ? 3 : 6;
}

// A burst's air length: its chirp, its slots (one 10.24 s rung 1 slot, three 5.12 s rung 2
// slots, six shorter rung 3 ones) and peak control's tail.
inline SampleTime lengthOf(RungCode rung) {
    if (rung == kRung1) return kChirp + 2 * kSlot + 1024;
    if (rung == kRung2) return kChirp + 3 * kSlot + 1024;
    return kChirp + 6 * (kSlot / 2) + 7168;  // a length of its own, so a wrong rung shows
}

// One burst of `turns`, sent at its plan and missed: no usable word in its window.
inline std::optional<ultra::link::BurstPlan> unheardTurn(ultra::link::SenderTurns& turns) {
    std::optional<ultra::link::BurstPlan> plan = turns.next(0);
    if (!plan) return plan;
    turns.sent(plan->not_before + lengthOf(plan->rung));
    turns.missed(kAckSamples);
    return plan;
}

// Crossing fixtures: the robust rungs share one block of 1 byte, OFDM rung r's frames carry
// 2(r - 3) bytes (SenderRungs' capacity).
inline std::size_t capacityOf(RungCode rung) {
    return rung.value <= 3 ? 1U : 2U * static_cast<std::size_t>(rung.value - 3);
}

// Queues a 400-byte file cut at `first`'s capacity.
inline void queueFile(ultra::link::ArqSender& arq, RungCode first) {
    std::vector<std::uint8_t> file(400);
    for (std::size_t i = 0; i < file.size(); ++i)
        file[i] = static_cast<std::uint8_t>(i);
    for (ultra::link::StreamPiece& piece : ultra::link::cutFile(file, capacityOf(first)))
        arq.push(std::move(piece));
}

}  // namespace link_fixture
