#pragma once

// What a listener takes for a block, with whatever keys it has (docs/design/monitor.md, How a call
// opens). rx asks it on every decoding iteration.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "fec/codec.hpp"
#include "monitor/key_ring.hpp"
#include "rx/ofdm_burst_reader.hpp"

namespace ultra::monitor {

// DATA blocks the decoder settled on that no key held opens yet, wrong ones among them: the key an
// Ident or a retry shows later picks out the right ones by their CRC.
class UnopenedBlocks {
   public:
    // Each station of a call identifies itself at least every ten minutes (session.md), and the
    // fastest rung delivers under 1 kB/s with its turns: 600 kB, and as much again for blocks the
    // decoder settled on wrongly.
    static constexpr std::size_t kMaxBytes = 1'200'000;

    struct Block {
        std::vector<std::uint8_t> info;
        std::uint32_t key;  // the one it was sealed with, if it is right
        SampleTime at;      // the stream when it was read
    };

    // False for one held already.
    bool hold(std::span<const std::uint8_t> info, SampleTime at);
    // Takes out, in order, every block whose key `opens`.
    std::vector<Block> open(const std::function<bool(std::uint32_t)>& opens);
    bool empty() const { return blocks_.empty(); }
    std::size_t bytes() const { return bytes_; }

   private:
    std::deque<Block> blocks_;  // the oldest first
    std::size_t bytes_ = 0;
};

class BlockJudge {
   public:
    BlockJudge(Band band, const KeyRing& keys) : band_(band), keys_(keys) {}

    // Accepts a block a key held opens, a control frame that proves itself, and a call request the
    // decoder gave twice running: it shows a candidate, no proof. A DATA block it gave twice
    // running that no key opens is set aside, never accepted, so the decoder goes on.
    bool accepts(std::span<const std::uint8_t> info, const fec::CodeSpec& code);
    // A burst's head: its descriptor, which proves itself, or a CallBurst given twice running,
    // whose members open under the key it shows or any held.
    std::optional<rx::FirstBurst> openHead(std::span<const std::uint8_t> info);

    // The DATA blocks set aside since the last call.
    std::vector<std::vector<std::uint8_t>> takeSettled();

   private:
    bool acceptsData(std::span<const std::uint8_t> info, std::optional<std::uint32_t> shown);
    bool acceptsControl(std::span<const std::uint8_t> info);
    // Whether `info` is the block of the iteration before, which it replaces.
    static bool again(std::vector<std::uint8_t>& last, std::span<const std::uint8_t> info);

    Band band_;
    const KeyRing& keys_;
    std::vector<std::uint8_t> last_request_;
    std::vector<std::uint8_t> last_head_;
    std::vector<std::uint8_t> last_data_;
    std::vector<std::vector<std::uint8_t>> settled_;
};

}  // namespace ultra::monitor
