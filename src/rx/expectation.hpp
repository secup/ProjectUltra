#pragma once

// What a station tells the robust receiver to expect (docs/design/rx.md): the frame shapes a chirp
// may carry, the bursts it may head, the bits already known and the acceptance that judges them.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "rx/acceptance.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::rx {

// Bits a station knows of an expected frame before decoding it, for one code: the block as
// fec decodes it (whitened content, then the CRC), MSB-first; a mask bit of 1 marks a known bit.
// A caller awaiting its ConnectAck knows 248 of its 320 bits. Pinned bits are certain, so the
// acceptance tests only the free ones: its check (wire's CRC) must lie among them. A block known
// in full leaves it nothing to refuse, and would pass any frame of its size, of either modulation
// or a stale one: the receiver drops it, and decodes such a frame free.
struct KnownBlock {
    // Hypothesis allows another frame of this code. Required means every acceptable frame
    // of this single-pass turbo control code shares the pins. Each reading, including a
    // join, then has one constrained decode. Signatures and DATA always keep both paths.
    enum class Scope : std::uint8_t { Hypothesis, Required };

    fec::CodeSpec code{};
    std::vector<std::uint8_t> values;  // fec::infoBytes(code) bytes
    std::vector<std::uint8_t> mask;    // fec::infoBytes(code) bytes
    Scope scope = Scope::Hypothesis;
};

// A frame the receiver may meet after a chirp: its modulation and code.
struct RobustShape {
    Modulation modulation;
    fec::CodeSpec code;
};

// A burst: one chirp, then up to `members` frames of one shape back to back, each with its own
// DPSK reference (tx's burst job). Member k starts k member lengths after the chirp's end, on the
// sender's clock.
struct BurstExpectation {
    RobustShape member;       // one of the receiver's shapes
    std::size_t members = 0;  // the most the sender may send: link's window
};

// What a station expects from a frame: the acceptance it must pass, what it knows of it (at most
// one KnownBlock per code), and whether a chirp may head a burst.
struct Expectation {
    Acceptance accepts;
    std::vector<KnownBlock> known;
    std::optional<BurstExpectation> burst{};  // headed by an UpDown chirp
    // Headed by a DownUp chirp (link's mark: the sender's rung epoch); a DownUp chirp without one
    // is a lone frame.
    std::optional<BurstExpectation> down_up_burst{};
    // Bursts a chirp of either order may head although its mark names another: the sender steps
    // down on its own after unheard turns (docs/design/link.md). Each robust data shape the call
    // may send, with the sender's window at that rung. A first frame decoded as one's shape opens
    // that burst; one nothing decodes stays the named burst's.
    std::vector<BurstExpectation> other_bursts{};
    // A matching chirp may head a control frame or an OFDM burst.
    // An accepted control frame cancels the provisional descriptor and all members.
    std::optional<OfdmBurstExpectation> ofdm_burst{};
    // The station's time to read (rx.md, Read budget), robust frames and OFDM members alike;
    // none: every read runs.
    std::optional<ReadBudget> read_budget{};
    // The station named a short chirp for the frame (docs/design/sync.md, Short chirps): one that
    // starts under this expectation heads a frame too, read at this CFO prior and its bound unless
    // its own are tighter. Full chirps are read always. Only on a receiver built with a short one.
    std::optional<sync::CfoPrior> short_chirp{};
    std::optional<std::vector<fec::CodeSpec>> controls{};  // all `accepts` can take; none: any
};

}  // namespace ultra::rx
