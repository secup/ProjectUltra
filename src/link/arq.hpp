#pragma once

// Selective-repeat ARQ's two ends, on sequence numbers and the tone ACK's word alone: no audio, no
// clock. The receiver's ACK is cumulative (docs/design/link.md): `group` holds the low 6 bits of
// the next seq it expects, and mask bit i says it holds seq next + i, so each ACK is its whole
// state and a lost one costs nothing the next does not carry. The sender keeps every frame until an
// ACK retires it. Every burst has exactly `window` slots: the unretired frames among the window's
// oldest, holes first, then repeats of them from the oldest, so a burst ends at the same place on
// both ends and every copy of a seq is the same frame.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <span>
#include <vector>

#include "base/arq_limits.hpp"
#include "base/rung.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

// The ACK's mask names 16 seqs from the receiver's next, so no window is wider.
inline constexpr std::size_t kMaxWindow = 16;
// Sends of one frame before the transfer fails: base's, which rx bounds its held copies by.
using ultra::kMaxSends;
// The robust waveform's data rungs (the catalog's 16-FSK and DPSK entries).
inline constexpr int kRobustDataRungs = static_cast<int>(std::count_if(
    kRungs.begin(), kRungs.end(), [](const Rung& r) { return r.waveform != Waveform::Ofdm; }));
// Bursts in a row, across rung changes, with no frame newly acknowledged before the transfer fails
// (Codex on #141): each rung change restarts the frames' sends, so a loss pattern that keeps
// changing rungs (the chirp lost at one rung, the members at the other) could otherwise run with
// nothing delivered while both ends still hear each other. A policy bound, not a channel result
// (Codex on #142): a frame's sends at every robust rung once, which no rung change forces to be
// visited - a cycle between two upper rungs can spend it without trying rung 1, giving up on a
// channel that would clear on the next turn. Independent protection beside the link-lost timer,
// which in a timed call usually ends a stalled transfer first (30 turns of rung 1 alone last
// over 390 s).
inline constexpr int kMaxBurstsWithoutProgress = kMaxSends * kRobustDataRungs;

class ArqSender {
   public:
    // `window`: 1..kMaxWindow, a burst's slots and its reach from the oldest unretired frame.
    explicit ArqSender(std::size_t window);

    // A new window applies from the next burst (a rung change). Frames already sent keep their
    // seqs.
    void setWindow(std::size_t window);
    // Every unacknowledged frame starts a new kMaxSends budget: the receiver moved the call to
    // another rung, so the sends at the old one do not count against the new.
    void freshSends();

    // Queues a frame's payload; returns its seq (from 0, mod 2^16).
    std::uint16_t push(std::vector<std::uint8_t> payload);

    // The next burst's `window` slots: every unretired frame within `window` of the oldest,
    // oldest first, then repeats of them in the same order; a frame counts one send per burst.
    // Empty while the last burst awaits its answer (nothing is charged), when nothing waits, or
    // when one of them has had kMaxSends sends (then failed()).
    std::vector<std::uint16_t> nextBurst();

    // Each burst is answered once: by the ACK its window decoded (onAck) or by its absence
    // (onNoAck). The 6-bit group alone cannot tell a current word from one 64 seqs old, so a word
    // counts only as the answer to the burst in flight; the engine gives each burst's ACK window
    // to this sender once (docs/design/link.md).
    //
    // Applies the burst's ACK; false (and nothing changes) for one that cannot answer it: no
    // burst awaiting an answer, a Close, another epoch, a group outside the sent span, a mask
    // claiming an unsent or the expected seq. Every seq below the receiver's next, and every
    // masked one, is retired.
    bool onAck(const wire::AckWord& word);
    // The burst's ACK did not come: counted, so two in a row can drop a rung.
    void onNoAck();
    // Bursts answered in a row (onAck or onNoAck) with no frame newly acknowledged; the transfer
    // fails at kMaxBurstsWithoutProgress, whatever the rung changes in between.
    int burstsWithoutProgress() const { return without_progress_; }
    bool awaitingAck() const { return awaiting_; }

    const std::vector<std::uint8_t>& payload(std::uint16_t seq) const;
    std::uint16_t base() const { return base_; }
    std::uint8_t epoch() const { return epoch_; }
    int missedAcks() const { return missed_acks_; }
    bool failed() const { return failed_; }
    bool done() const { return frames_.empty(); }

   private:
    struct Frame {
        std::vector<std::uint8_t> payload;
        int sends = 0;
        bool acked = false;
    };
    const Frame& frame(std::uint16_t seq) const;
    void retireFront();
    // A burst answered: progress (a frame newly acknowledged) restarts the count.
    void answered(bool progress);

    std::size_t window_;
    std::deque<Frame> frames_;  // seq base_ + i at i, unretired, sent or not
    std::uint16_t base_ = 0;
    std::uint8_t epoch_ = 0;
    std::size_t sent_ =
        0;  // the sent span: base_ .. base_ + sent_ have each gone out at least once
    bool awaiting_ = false;  // a burst went out and has had no answer yet
    int missed_acks_ = 0;
    int without_progress_ = 0;
    bool failed_ = false;
};

class ArqReceiver {
   public:
    // A decoded frame; false for a duplicate or a seq outside the window (it is not stored).
    bool receive(std::uint16_t seq, std::span<const std::uint8_t> payload);

    // The ACK of everything received so far, with rate's command and drive verdict.
    wire::AckWord ack(RungCode rung, wire::DriveAdvice drive) const;

    // The payloads delivered in order since the last call.
    std::vector<std::vector<std::uint8_t>> takeDelivered();

    std::uint16_t next() const { return next_; }
    // The sequence window's epoch: a data frame of another is not this window's.
    std::uint8_t epoch() const { return epoch_; }

   private:
    std::uint16_t next_ = 0;
    std::uint8_t epoch_ = 0;
    std::vector<std::vector<std::uint8_t>> held_ =
        std::vector<std::vector<std::uint8_t>>(kMaxWindow);
    std::vector<bool> present_ = std::vector<bool>(kMaxWindow, false);  // held_[seq % kMaxWindow]
    std::vector<std::vector<std::uint8_t>> delivered_;
};

}  // namespace ultra::link
