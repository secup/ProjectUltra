#pragma once

// Selective-repeat ARQ's two ends, on sequence numbers and the tone ACK's word alone: no audio, no
// clock. The receiver's ACK is cumulative (docs/design/link.md): `group` holds the low 6 bits of
// the next seq it expects, and mask bit i says it holds seq next + i, so each ACK is its whole
// state and a lost one costs nothing the next does not carry. The sender keeps every frame until an
// ACK retires it. Every burst has exactly `window` slots, so it ends at the same place on both
// ends: the frames known missing, oldest first, then new ones up to `reach` from the oldest owed,
// then those sent past what the last ACK's mask could report, then repeats from the first. Every
// copy of a seq is the same frame.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "base/arq_limits.hpp"
#include "base/rung.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"
#include "wire/field_widths.hpp"

namespace ultra::link {

// The ACK's mask names its seqs from the receiver's next, so no burst is wider.
inline constexpr std::size_t kMaxWindow = wire::kAckMaskBits;
// How far the sender runs past its oldest owed frame, in bursts: one hole must not leave the next
// burst without new frames. A frame past the mask waits unreported until the receiver's next moves
// up. Two is where the gain ends (link.md, The reach).
inline constexpr std::size_t kReachBursts = 2;
// The seqs a receiver holds from its next: the reach of the widest window.
inline constexpr std::size_t kMaxReach = kReachBursts * kMaxWindow;
// The sender's span (its newest seq sent, minus its base, plus one) stays under 64, so the ACK's
// 6-bit group names the receiver's next uniquely in it (docs/design/link.md, Abandoned seqs).
inline constexpr std::size_t kMaxSpan = 63;
// Epochs open at once: the receiver's adopted one and the re-cuts it has not confirmed, as many as
// the move epoch names.
inline constexpr std::size_t kMaxOpenEpochs = wire::kEpochs;
// Sends of one frame before the transfer fails: base's, which rx bounds its held copies by.
using ultra::kMaxSends;
// The robust waveform's data rungs (the catalog's spread and DQPSK entries).
inline constexpr int kRobustDataRungs = static_cast<int>(kRobustRungCodes.size());
// Bursts in a row, across rung changes, with no frame newly acknowledged before the transfer fails:
// each rung change restarts the frames' sends, so a loss pattern that keeps changing rungs (the
// chirp lost at one rung, the members at the other) could otherwise run with nothing delivered
// while both ends still hear each other. A policy bound, not a channel result: a frame's sends at
// every robust rung once, which no rung change forces to be visited - a cycle between two upper
// rungs can spend it without trying rung 1, giving up on a channel that would clear on the next
// turn. Independent protection beside the link-lost timer, which in a timed call usually ends a
// stalled transfer first (30 turns of rung 1 alone last over 390 s).
inline constexpr int kMaxBurstsWithoutProgress = kMaxSends * kRobustDataRungs;

class ArqSender {
   public:
    // `window`: 1..kMaxWindow, a burst's slots.
    explicit ArqSender(std::size_t window);

    // A new window applies from the next burst (a rung change). Frames already sent keep their
    // seqs.
    void setWindow(std::size_t window);
    // Every unacknowledged frame starts a new kMaxSends budget: the receiver moved the call to
    // another rung, so the sends at the old one do not count against the new.
    void freshSends();

    // Queues a frame's stream piece; returns its seq (from 0, mod 2^16).
    std::uint16_t push(StreamPiece piece);

    // A rung change (docs/design/link.md, Rung changes and crossings): the unacknowledged bytes
    // are cut again into pieces of `capacity` bytes, one contiguous interval each, under new seqs
    // after the newest sent, in a new epoch whose first seq is origin(); the old seqs are
    // abandoned (never sent again) and stay in the span until an ACK passes them; acknowledged
    // frames are never resent; `window` applies from the next burst. Refused (false, nothing
    // changes) between a burst and its answer, when it would open a fifth epoch, or when the span
    // has no seq left (kMaxSpan): the sender keeps its rung until an ACK confirms. Where fewer than
    // `window` are left, the next burst fills its slots with repeats.
    // With nothing unacknowledged only the window changes.
    bool recut(std::size_t capacity, std::size_t window);

    // The next burst's `window` slots (this file's head: missing, new, unreported, repeats); a
    // frame counts one send per burst.
    // Empty while the last burst awaits its answer (nothing is charged), when nothing waits, or
    // when one of them has had kMaxSends sends (then failed()).
    std::vector<std::uint16_t> nextBurst() { return nextBurst(window_); }
    // The same in `slots`, 1..window: filled up to it (link::tailSlots), or the first of the frames
    // due where it holds fewer (link::kOpeningSlots).
    std::vector<std::uint16_t> nextBurst(std::size_t slots);
    // Whether one of the frames the next burst carries has had its kMaxSends sends: nextBurst()
    // would fail the transfer.
    bool sendsSpent() const;
    // The tail (docs/design/link.md, The tail): how many frames the next burst carries when it
    // carries every frame the transfer still owes; nullopt while some must wait, or when nothing
    // is owed.
    std::optional<std::size_t> tailDue() const;
    // Whether the transfer still owes seq `seq`: sent and neither acknowledged nor abandoned.
    bool owes(std::uint16_t seq) const;
    // Whether the last ACK's mask ended before `seq`, sent and still owed: it may have arrived.
    bool unreported(std::uint16_t seq) const;
    // Up to `count` frames never sent, oldest first: the new frames a later burst may carry
    // (rendered ahead, engine.md Turn timing). Charges nothing.
    std::vector<std::uint16_t> unsent(std::size_t count) const;

    // Each burst is answered once: by the ACK its window decoded (onAck) or by its absence
    // (onNoAck). The 6-bit group alone cannot tell a current word from one 64 seqs old, so a word
    // counts only as the answer to the burst in flight; the engine gives each burst's ACK window
    // to this sender once (docs/design/link.md).
    //
    // Applies the burst's ACK; false (and nothing changes) for one that cannot answer it: no
    // burst awaiting an answer, a Close, an epoch not open, a group that is no legal next in its
    // epoch (from the epoch's first seq, or the base, up to one past its last sent), a mask
    // claiming the expected seq or one its epoch never sent. Every seq below the receiver's next,
    // and every masked one, is retired. An ACK naming a later epoch confirms it and closes the
    // earlier ones; a group alone never does.
    bool onAck(const wire::AckWord& word);
    // The burst's ACK did not come: counted, so two in a row can drop a rung.
    void onNoAck();
    // Bursts answered in a row (onAck or onNoAck) with no frame newly acknowledged; the transfer
    // fails at kMaxBurstsWithoutProgress, whatever the rung changes in between.
    int burstsWithoutProgress() const { return without_progress_; }
    bool awaitingAck() const { return awaiting_; }
    std::size_t window() const { return window_; }

    const StreamPiece& piece(std::uint16_t seq) const;
    // Seq `seq` of the window counted from the transfer's first frame, through every wrap of the
    // 16-bit seq (an observer's key: the call trace).
    std::uint32_t unwrapped(std::uint16_t seq) const;
    // Stream intervals newly acknowledged in the word's epoch, in seq order. Adoption retires
    // earlier epochs without claiming their missing bytes. Empty after any other answer.
    using Interval = StreamInterval;
    const std::vector<Interval>& newlyAcked() const { return newly_acked_; }
    // Acknowledged pieces known to have reached the assembler, in seq order. A
    // masked piece waits until the cumulative point passes it or its epoch closes.
    const std::vector<Interval>& newlyReleased() const { return newly_released_; }
    std::uint16_t base() const { return base_; }
    // The newest epoch, and its first seq (the descriptor's window base).
    std::uint8_t epoch() const { return open_.back().id; }
    std::uint16_t origin() const { return open_.back().first; }
    std::size_t openEpochs() const { return open_.size(); }
    int missedAcks() const { return missed_acks_; }
    bool failed() const { return failed_; }
    bool done() const { return frames_.empty(); }

   private:
    struct Frame {
        StreamPiece piece;
        int sends = 0;
        bool acked = false;
        bool abandoned = false;   // re-cut: its bytes went out again under a newer seq
        bool unreported = false;  // sent, past the last ACK's mask
        bool owed() const { return !acked && !abandoned; }
        Interval interval() const {
            return {.offset = piece.offset,
                    .length = static_cast<std::uint32_t>(piece.bytes.size())};
        }
    };
    struct Epoch {
        std::uint8_t id;
        std::uint16_t first;  // its first seq; the next epoch's first is one past its last sent
    };
    const Frame& frame(std::uint16_t seq) const;
    // The next burst's frames, each once, at most `window`.
    std::vector<std::uint16_t> due() const;
    // The oldest owed frame's index, frames_.size() with none.
    std::size_t firstOwed() const;
    void retireFront(std::size_t superseded);
    // A burst answered: progress (a frame newly acknowledged) restarts the count.
    void answered(bool progress);

    std::size_t window_;
    std::deque<Frame> frames_;  // seq base_ + i at i, unretired, sent or not
    std::uint16_t base_ = 0;
    std::uint32_t retired_ = 0;  // frames retired: base_'s unwrapped value
    std::vector<Interval> newly_acked_;
    std::vector<Interval> newly_released_;
    std::vector<Epoch> open_ = {Epoch{.id = 0, .first = 0}};  // oldest (the receiver's) first
    std::size_t sent_ =
        0;  // the sent span: base_ .. base_ + sent_ have each gone out at least once
    bool awaiting_ = false;  // a burst went out and has had no answer yet
    int missed_acks_ = 0;
    int without_progress_ = 0;
    bool failed_ = false;
};

class ArqReceiver {
   public:
    // A decoded frame of the adopted epoch and its stream piece; false for a duplicate or a seq
    // outside the window (it is not stored).
    bool receive(std::uint16_t seq, const StreamPiece& piece);
    // A decoded frame whose header names `epoch`: received if that is the adopted epoch, else
    // staged (docs/design/link.md, a member of an epoch not yet adopted): kept apart, it moves
    // nothing and delivers nothing until its epoch is adopted. One unadopted epoch is staged at a
    // time, at most kMaxReach frames; a frame of another replaces them. False if not kept.
    bool receiveIn(std::uint8_t epoch, std::uint16_t seq, const StreamPiece& piece);

    // A new epoch from its first seq: `base_field` is that seq's low `bits` bits (the descriptor's
    // 13, a member's whole 16), expanded to the seq nearest next in
    // next .. next + kMaxSpan. Only an epoch other than the adopted one is adopted (a repeat is
    // idempotent, its base only compared: atOrigin); false if not adopted. On adoption the seqs
    // below the base are abandoned: frames held among them give their bytes up (placed by offset),
    // next moves to the base, and the staged frames of this epoch are received.
    bool adopt(std::uint8_t epoch, std::uint16_t base_field, unsigned bits);

    // The ACK of everything received so far, with rate's command and drive verdict.
    wire::AckWord ack(RungCode rung, wire::DriveAdvice drive) const;

    // The pieces delivered in seq order since the last call (FileAssembler places them by offset).
    std::vector<StreamPiece> takeDelivered();

    // A frame newly held since the last call, in order or ahead of a gap (a staged frame once its
    // epoch is adopted): ack() claims it once the cumulative point or the mask reaches it. An
    // observer's (the call trace's); nothing in the link reads it.
    struct Accepted {
        std::uint8_t epoch;
        std::uint16_t seq;  // as on the wire
        std::uint32_t offset;
        std::uint32_t length;
    };
    std::vector<Accepted> takeAccepted();

    std::uint16_t next() const { return next_; }
    // The pieces held ahead of next that ack()'s mask claims, in seq order.
    std::vector<StreamInterval> claimed() const;
    // The bytes held past the mask, which the sender sends again after a re-cut.
    std::size_t unreportedBytes() const;
    // Every piece held ahead of next, past the mask too.
    std::vector<StreamInterval> heldAhead() const;
    // Nothing of the adopted epoch arrived in order: ack() claims none of its bytes up to the
    // first hole, and the sender's oldest due piece is the epoch's first. False once a repeat of
    // the epoch named another base: one of the two is not this sender's.
    bool atOrigin() const { return next_ == origin_ && !origin_disputed_; }
    // Whether frame `seq` of `epoch` belongs to the stream held, by its header's distance from its
    // epoch's first seq. A near frame names that first seq as a descriptor does, adopted here. Of
    // the adopted epoch, the distance must be the one its origin gives; of a later one, too far
    // from its start to name it, the seq must lie where such an epoch can have sent one.
    bool belongs(std::uint8_t epoch, std::uint16_t seq, std::uint8_t from_origin);
    // The sequence window's epoch: a data frame of another is not this window's.
    std::uint8_t epoch() const { return epoch_; }

   private:
    // The pieces held ahead of next, fewer than `reach` places on.
    std::vector<StreamInterval> heldWithin(std::size_t reach) const;

    struct Staged {
        std::uint16_t seq;
        StreamPiece piece;
    };
    std::uint16_t next_ = 0;
    std::uint16_t origin_ = 0;  // the adopted epoch's first seq
    bool origin_disputed_ = false;
    std::uint8_t epoch_ = 0;
    std::uint8_t staged_epoch_ = 0;
    std::vector<Staged> staged_;  // frames of staged_epoch_, never the adopted epoch's
    std::vector<StreamPiece> held_ = std::vector<StreamPiece>(kMaxReach);
    std::vector<bool> present_ = std::vector<bool>(kMaxReach, false);  // held_[seq % kMaxReach]
    std::vector<StreamPiece> delivered_;
    std::vector<Accepted> accepted_;
};

}  // namespace ultra::link
