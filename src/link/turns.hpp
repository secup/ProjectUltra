#pragma once

// The burst exchange's turns (docs/design/link.md), on either waveform: the sender plans each
// burst and reads its one answer, the receiver plans each ACK. Times are air times on the acting
// station's clock; a burst's end and an ACK's length come from the engine (tx's length function
// for the current shape), so nothing here knows a chirp, a descriptor or a frame's symbols.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/arq.hpp"
#include "link/tail.hpp"
#include "link/turn_timing.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

struct BurstPlan {
    std::vector<std::uint16_t> seqs;  // the burst's slots, in order (ArqSender::nextBurst)
    SampleTime not_before;
    RungCode rung;
    bool mark;  // the chirp's mark: the parity of the sender's rung changes (link.md, Rung changes)
    // The answer to the burst before this one was applied and said the receiver can find this one
    // without its anchor (wire::AckWord::anchor_optional; link.md, The anchor). False on a call's
    // first burst, after a missed or unusable answer (a resend included), and after one commanding
    // the sender's own rung. The engine adds the floor (kChirplessFloorDb) and the deadline before
    // it drops the anchor.
    bool anchor_optional = false;
    // The latest start of this burst's frames on the air the receiver still searches for it without
    // its anchor (with anchor_optional): the reply's not_before from that ACK's end as read here,
    // plus the answer envelope. The receiver's window from its own end adds both guards and the
    // round trip; here the ACK is heard a path's delay late and read within one guard, so a start
    // by this deadline lies in it on any path within kMaxPropagation.
    SampleTime anchor_deadline = 0;
    // The receiver named this burst's anchor Short (wire::AckWord::next_short; a call's first
    // burst: its setup's name, nameFirstChirp): set only by the answer to the burst before this
    // one, applied. A missed, unusable or own-rung answer leaves it clear, so every retry and RTO
    // resend goes Full (session.md, the one rule). A request: the engine keys Short only on a
    // band with a short chirp.
    bool short_chirp = false;
};

// The lowest operating SNR (a rung's 10 % FER point on its carrier SNR curve, dB) at which a burst
// may go without its anchor (link.md, The anchor). A station cannot tell a fading channel from a
// flat one, so the floor is the worst channel class's: a rung passes only once every fading cell
// of its acquisition study passes. None has yet, so no burst goes without its anchor.
inline constexpr double kChirplessFloorDb = std::numeric_limits<double>::infinity();

// A rung's window W, from its burst's length (the engine's, from tx's length function).
using WindowRule = std::function<std::size_t(RungCode)>;

struct PeerTiming {
    SampleTime my_deaf_after;    // what this station announced
    SampleTime peer_deaf_after;  // what the peer announced
};

// Windows in a row with no usable answer before a sender steps down on its own (v1's two missed
// ACKs). One lost ACK is ARQ's to absorb; a second means the loop between the stations is broken at
// this rung (a receiver that misnames the rung never reaches the sender).
inline constexpr int kUnheardTurnsToStepDown = 2;

// A rung's frame capacity: the stream bytes one of its DATA frames carries (the engine's, from
// the rung's block).
using CapacityRule = std::function<std::size_t(RungCode)>;

// What the tail rule weighs (link::tailSlots), the engine's per rung: a burst's air at n slots,
// its ACK's, and the fewest slots a tail of so many frames may carry behind a Short chirp or a
// Full one (W where a burst never shortens). Unset, every burst fills its W slots.
struct TailCosts {
    std::function<SampleTime(RungCode, std::size_t)> burst{};
    std::function<SampleTime(RungCode)> ack{};
    std::function<std::size_t(RungCode, std::size_t, bool short_chirp)> floor{};
};

// The slots of an OFDM burst before the peer's first usable word, when more is owed than one burst
// carries (link.md, The opening). The first rung is chosen on the call's few readings and with
// margin; the answer to these frames names the rung the rest goes at.
inline constexpr std::size_t kOpeningSlots = 2;

// A call's data rungs as the sender may run them: `first`, its first burst's. A call has no type:
// any rung its band carries may be commanded, and unheard turns step down to the slowest rung,
// crossing from the lowest OFDM rung to the band's fastest robust one on the way. `capacity`, if
// set, re-cuts the unacknowledged bytes at a change between rungs of different capacities
// (ArqSender::recut); unset, every rung carries the same frames.
struct SenderRungs {
    RungCode first;
    CapacityRule capacity{};
    TailCosts tail{};
    std::size_t opening = kMaxWindow;  // kOpeningSlots on the air; as it is, no opening is short
    Band band = Band::Wide;            // the call's: the rungs a step down goes through
};

// The receiver's estimate at one rung (link.md, The first rung). A full turn runs from one
// burst's start to the next. The request's chirp gives the loss probability of one DATA frame.
struct DeliveryInputs {
    SampleTime full_turn;
    double member_loss;
};

struct DeliveryCost {
    std::size_t rounds;      // bursts before resends
    std::size_t last_slots;  // the caller's tail choice at its fresh loss prior
    double samples;          // expected time through the final burst, including priced resends
};

// Price a known nonempty stream at rungs.first, its last burst behind a Full chirp: the rung is
// chosen before the chirp is named, and every retry goes Full. Supply the sender's capacity and
// tail costs, its window (1..kMaxWindow) and its timing, with the caller as sender.
DeliveryCost deliveryCost(std::size_t stream_bytes, const SenderRungs& rungs, std::size_t window,
                          PeerTiming timing, DeliveryInputs inputs);

// What one acked word did to the sender (an observer's record: the call trace).
enum class AckFate : std::uint8_t {
    Applied,   // a usable word: its mask counted, and its command obeyed or none asked
    OwnRung,   // a usable word commanding the sender's own rung: its mask counted, as unheard
    Unusable,  // a word ArqSender refused (another epoch's group, a mask past the sent span)
    NoWindow,  // a word with no window open: a duplicate or another window's
};

// Why a sender tried a rung change.
enum class MoveCause : std::uint8_t {
    Command,     // the word's command, obeyed
    Unheard,     // its own: unheard turns
    SendsSpent,  // its own: a frame had kMaxSends sends at the rung, heard or not
};

// A rung change the sender tried. Refused (accepted false) when the re-cut it needs is (the epoch
// cap): nothing then changed.
struct RungMove {
    MoveCause cause;
    RungCode requested;
    bool accepted;
    RungCode rung;       // the rung after it
    std::uint8_t epoch;  // the move epoch after it
};

// Whether a move from `from` to `to` crosses up: from a robust rung to an OFDM rung.
bool crossesUp(RungCode from, RungCode to);

class SenderTurns {
   public:
    // A call's first burst goes at `first` with mark 0, no earlier than `peer_free_at`: when the
    // peer hears again after its last frame (session's CallControl::peerFreeAt, its ConnectAck's
    // end plus its announced deaf-after and the guard).
    SenderTurns(ArqSender& arq, PeerTiming timing, SenderRungs rungs, WindowRule window_for,
                SampleTime peer_free_at);

    // The next burst to key, or nullopt while one awaits its answer, when nothing waits, or once
    // the transfer failed. It keys at `now`, or once the peer hears again if that is later.
    // `alone_short`: whether one member could go behind the Short chirp the plan may name; if not,
    // the tail keeps the Full chirp's floor.
    std::optional<BurstPlan> next(SampleTime now, bool alone_short = true);
    // The call's setup named the first burst's anchor Short (session's DataSetup::first_chirp).
    void nameFirstChirp(bool short_chirp) { short_chirp_ = short_chirp; }
    // The last burst got a usable answer.
    bool answeredLast() const { return unheard_ == 0 && !stepped_unheard_; }
    // The next burst does not follow the last answer in its reply window (an Ident goes first):
    // what that answer named of its acquisition has expired, and it goes behind the Full chirp.
    void paused() { anchor_optional_ = short_chirp_ = false; }
    // When the next burst may key, if one is due (none awaits its answer, frames wait, the
    // transfer has not failed): what next() would plan, without charging a send.
    std::optional<SampleTime> readyAt() const;
    // When the peer hears again after its last answer (or the call's ConnectAck), done or not.
    SampleTime peerFreeAt() const { return free_at_; }
    // The same, with a burst's answer still possible: its latest end (the window's latest start
    // plus `ack_samples`) plus the peer's deaf-after and the guard. For a teardown that cannot wait
    // for the window.
    SampleTime peerFreeBound(SampleTime ack_samples) const;
    // A burst planned (next) whose end is not yet known (sent): no bound on its answer exists yet.
    bool awaitingEnd() const { return arq_.awaitingAck() && !window_; }
    const PeerTiming& timing() const { return timing_; }
    // The rung and chirp mark the next burst goes at, and the frames it may carry new, unless an
    // answer moves them first: what the sender renders ahead.
    RungCode rung() const { return rung_; }
    bool mark() const { return mark_; }
    std::vector<std::uint16_t> ahead() const { return arq_.unsent(window_for_(rung_)); }

    // The burst's air ended at `end`: its chirp's start plus tx's length for its shape and slots,
    // peak control's tail included, the same end the receiver keys from (RungCommander's
    // BurstLength). Returns where its ACK may start (rx's AckWindow for this burst). A tail burst
    // shorter than W also passes `w_end`, where W slots would have ended: a receiver that lost its
    // descriptor answers from there (link.md, The tail), so the burst's answer may also start in
    // lateWindow(), and a miss is charged only past that window's latest.
    ReplyWindow sent(SampleTime end, std::optional<SampleTime> w_end = std::nullopt);
    const std::optional<ReplyWindow>& lateWindow() const { return late_; }
    // The burst's air was cut short (its report not whole): which members reached the air is
    // unknown, so its answer measures no member loss.
    void partlyAired() { in_flight_whole_ = false; }
    // The member loss measured at the current rung (the tail rule's p).
    const MemberLoss& memberLoss() const { return loss_; }

    // The burst's one answer, which closes its window either way. `acked`: the window's decoded
    // word, whose air ended at `ack_end`; a word that cannot answer the burst (ArqSender::onAck
    // refuses it: an impossible group, another epoch) counts as a miss, its sender free past its
    // end, and its command is not obeyed. An applied word's command that differs from the rung
    // moves the next burst to it, re-cuts if its capacity differs, flips the mark (not between OFDM
    // rungs: their descriptor names the rung) and resizes the window; a re-cut refused (the span or
    // epoch bound) keeps the rung. Two windows in a row with no usable word, or with one commanding
    // the sender's own rung (the receiver never saw its last flip), step the sender down one rung
    // on its own, to the slowest rung at the lowest (kUnheardTurnsToStepDown): only a fault no
    // command can reach. Two more at an OFDM rung step it to rung 3, and so do the first two when
    // the epoch bound allows one change only. An up-crossing is on probation (link.md, The
    // crossing): until a usable word answers a burst at the new waveform, two windows with none
    // step the sender back to the rung it left. A frame's sends spent at the rung, whatever the
    // answers, step it down too, and fail the transfer only at the slowest. `missed`: none decoded
    // (`ack_samples`: an ACK's length, which one sent at the window's latest start would have).
    // `acked` returns whether the word answered the burst (ArqSender took it): the only ACK that
    // shows the peer is in this call and heard it (the link-lost timer's evidence).
    bool acked(const wire::AckWord& word, SampleTime ack_end);
    void missed(SampleTime ack_samples);
    // The last acked word's fate (a missed window has no word: its verdict is the caller's), and
    // the rung move the last window tried last (a refused command's gives way to the step down that
    // spent sends then try); taking it clears it.
    AckFate lastFate() const { return fate_; }
    std::optional<RungMove> takeMove() { return std::exchange(move_, std::nullopt); }

   private:
    // False (nothing changes) if the re-cut it needs is refused.
    bool changeRung(RungCode rung, MoveCause cause);
    void unheard();
    void stepDownUnheard();
    // One rung down on the sender's own; at the slowest, nothing.
    void stepDown(MoveCause cause);
    // The next burst's slots: W, or the tail's (tailSlots).
    std::size_t slotsOfNext(bool short_chirp) const;
    // The answered burst's members whose air outcome `word` settles, and of them those the
    // transfer still owes (link.md, The tail: the loss counts).
    void countLoss(const wire::AckWord& word);
    // The burst's sends unsettled: no usable answer in its epoch.
    void unsettle();
    // The latest window the burst's answer may start in: the late one a tail burst has, else
    // `window` (the burst's own).
    ReplyWindow latestOf(const ReplyWindow& window) const { return late_ ? *late_ : window; }

    ArqSender& arq_;
    PeerTiming timing_;
    Band band_;
    RungCode rung_;
    // The robust rung an up-crossing left, while no usable word has answered at the new waveform.
    bool answered_ = false;  // a word was applied: the opening is over (kOpeningSlots)
    std::optional<RungCode> probation_;
    CapacityRule capacity_;
    TailCosts tail_;
    MemberLoss loss_;
    std::vector<std::uint16_t> in_flight_;  // the burst awaiting its answer's slots
    std::uint8_t in_flight_epoch_ = 0;      // the epoch its frames went in
    bool in_flight_whole_ = true;           // its air reported whole
    // Seqs with a send no usable answer settled: a later answer cannot tell which send it heard.
    std::vector<std::uint16_t> unsettled_;
    bool mark_ = false;
    int unheard_ = 0;                 // windows in a row with no usable answer
    bool stepped_unheard_ = false;    // a step down on those, no usable answer since
    bool anchor_optional_ = false;    // the last window's applied answer said so
    SampleTime anchor_deadline_ = 0;  // BurstPlan::anchor_deadline of the next burst
    bool short_chirp_ = false;        // BurstPlan::short_chirp of the next burst
    WindowRule window_for_;
    std::size_t opening_;                // SenderRungs::opening
    std::optional<ReplyWindow> window_;  // the burst on the air's, once its end is known
    std::optional<ReplyWindow> late_;    // and from its W end, a tail burst shorter than W
    AckFate fate_ = AckFate::NoWindow;
    std::optional<RungMove> move_;
    SampleTime free_at_ = 0;  // when the peer hears again
};

struct AckPlan {
    wire::AckWord word;
    SampleTime not_before;
};

// The receiver's ACK for a burst whose reference end is `burst_end` (RungCommander::burst: its
// chirp's start plus its full air length, the end the sender's window opens from), with rate's
// command and drive verdict.
AckPlan planAck(const ArqReceiver& arq, SampleTime burst_end, const PeerTiming& timing,
                RungCode rung, wire::DriveAdvice drive);

}  // namespace ultra::link
