#pragma once

// The receiver's side of a rung change (docs/design/link.md, Rung changes): at most one command
// outstanding, repeated in every ACK until a DATA member of this call decodes at the commanded
// rung. A decoded member's shape is the sender's rung, beyond doubt; a burst's chirp mark (the
// parity of the sender's rung changes) only names its likely rung, for the ACK's timing, and moves
// the commander only on a step nothing decoded at. Each mark keeps a rung; what two marks cannot
// tell apart (rungs 1 and 3, two changes apart) the sender's own step-down after two unheard
// windows ends (SenderTurns).

#include <functional>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "base/sample_time.hpp"

namespace ultra::link {

// A burst's air length at a rung, from its chirp's start to the end of its audio (tx's length
// function for the rung's shape and W, peak control's tail included), in the counting
// station's samples: the sender's own, the receiver's through its clock ratio (rx's heard()).
using BurstLength = std::function<SampleTime(RungCode)>;

class RungCommander {
   public:
    // A call starts at `first` with mark 0, nothing on the other mark.
    RungCommander(RungCode first, BurstLength length)
        : current_(first), length_(std::move(length)) {}

    // rate's choice for the next burst. Taken only when no command is outstanding, the current
    // rung is not provisional, and it differs from the current rung; otherwise ignored (rate asks
    // again after the next burst).
    void want(RungCode rung);

    // A found burst: its chirp's start and mark, and `decoded_at`: the rung at whose shape a DATA
    // member of this call (sealed with its data key) decoded, if any. A control frame under the
    // chirp is not one: it proves nothing about the rung. Returns the end its ACK keys from
    // (link::replyNotBefore): that of the rung the evidence or the mark names, or nullopt for a
    // flipped mark that names nothing.
    // - A decoded member is the sender's rung, whatever the mark said: the commander follows it
    //   (DATA-proven), settling a command it carries, and re-synchronising after misreads.
    // - Without one the mark names the rung (0 reversals in 3,905 found chirps, link.md), and moves
    //   the commander only on a step nothing decoded at: an up step is commanded back,
    //   a command that a member decoded there later withdraws; a down step
    //   is adopted provisionally (a fade deeper than rate's one step otherwise repeated a dead
    //   rung), confirmed by the next burst at its mark (mark-confirmed, never DATA-proven), healed
    //   by a flip back.
    // - The rung last left is what the other mark names while no command is outstanding: a flipped
    //   mark then adopts it provisionally, as a down step is, so a sender misreads left behind is
    //   answered at its end and rate's next wish is about its real rung.
    // - The decoded rung's parity is the observed mark's: a misread there can leave the commander
    //   naming the wrong end, which the sender ends by stepping down (SenderTurns); a predicted
    //   parity would instead lock in an inversion.
    std::optional<SampleTime> burst(SampleTime chirp_start, bool mark,
                                    std::optional<RungCode> decoded_at);

    // Between OFDM rungs the mark stays, so nothing tells a missed command from one still on its
    // way: each decoded descriptor settles its burst, and the command it did not carry is retired.
    // rate commands again only on that burst's own evidence, so every climb on the air has its own
    // eligible burst behind it (link.md, One command outstanding). On a robust rung only a
    // crossing up that did not happen retires one (the engine's ControllerSide): rate's wait
    // before the next try is the back-off.
    void retire() { outstanding_.reset(); }

    // The ACK's rung word: the outstanding command, or kNoRung. Never the rung the commander holds
    // as the sender's: a sender hearing its own rung commanded knows the two ends disagree.
    RungCode ackRung() const { return outstanding_.value_or(kNoRung); }
    RungCode current() const { return current_; }
    bool mark() const { return mark_; }
    // Whether the current rung was adopted on one mark (a down step nothing carried, or the rung
    // left), its confirmation still to come.
    bool provisional() const { return provisional_; }
    // The rung a burst with `mark` is expected at: the current one, or on the other mark the
    // command or the rung last left (rx's expectation per mark comes from it).
    std::optional<RungCode> rungFor(bool mark) const;
    // The highest rung either mark names (kNoRung: none). A sender climbs only on a command and
    // every change of its own goes down, so without proof it is on this rung or any below it,
    // under either mark: two unheard changes restore a mark (link.md, The reply must fit).
    RungCode highestNamed() const;

   private:
    // A DATA member of this call decoded at `rung` with `mark`: the sender is there.
    void follow(bool mark, RungCode rung);
    // A flipped mark taken on its word: `rung` current, provisionally; `restore` the command a
    // flip back puts out again.
    void adoptOnMark(bool mark, RungCode rung, std::optional<RungCode> restore);
    void flipBack(bool mark);

    RungCode current_;
    bool mark_ = false;
    bool provisional_ = false;
    std::optional<RungCode> restore_;  // the command a provisional step's flip back restores
    std::optional<RungCode> outstanding_;
    // The rung of an up step whose first burst brought nothing: commanded back from, until a member
    // decodes there.
    std::optional<RungCode> silent_;
    std::optional<RungCode> other_;  // the rung last left: the other mark's, with no command
    BurstLength length_;
};

}  // namespace ultra::link
