#pragma once

// The burst exchange's turns (docs/design/link.md), on either waveform: the sender plans each
// burst and reads its one answer, the receiver plans each ACK. Times are air times on the acting
// station's clock; a burst's end and an ACK's length come from the engine (tx's length function
// for the current shape), so nothing here knows a chirp, a descriptor or a frame's symbols.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/arq.hpp"
#include "link/rung_command.hpp"
#include "link/turn_timing.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

struct BurstPlan {
    std::vector<std::uint16_t> seqs;  // the burst's slots, in order (ArqSender::nextBurst)
    SampleTime not_before;
    RungCode rung;
    bool mark;  // the chirp's mark: the parity of the sender's rung changes (link.md, Rung changes)
};

// A rung's window W, from its burst's length (the engine's, from tx's length function).
using WindowRule = std::function<std::size_t(RungCode)>;

// Per rung: its window, and its burst's air length in this station's samples.
struct RungShapes {
    WindowRule window;
    BurstLength length;
};

struct PeerTiming {
    SampleTime my_deaf_after;    // what this station announced
    SampleTime peer_deaf_after;  // what the peer announced
};

class SenderTurns {
   public:
    // A call's first burst goes at `first` with mark 0, no earlier than `peer_free_at`: when the
    // peer hears again after its last frame (session's CallControl::peerFreeAt, its ConnectAck's
    // end plus its announced deaf-after and the guard).
    SenderTurns(ArqSender& arq, PeerTiming timing, RungCode first, RungShapes shapes,
                SampleTime peer_free_at);

    // The next burst to key, or nullopt while one awaits its answer, when nothing waits, or once
    // the transfer failed. It keys at `now`, or once the peer hears again if that is later.
    std::optional<BurstPlan> next(SampleTime now);

    // The burst's air ended at `end`: its chirp's start plus tx's length for its shape and W, peak
    // control's tail included, the same end the receiver keys from (RungCommander's BurstLength).
    // Returns where its ACK may start (rx's AckWindow for this burst). While a switch is
    // unconfirmed the window also reaches the previous rung's end: a receiver that has not yet
    // decoded a member at the new rung answers a down step from the old, later end.
    ReplyWindow sent(SampleTime end);

    // The burst's one answer, which closes its window either way. `acked`: the window's decoded
    // word, whose air ended at `ack_end`; a word that cannot answer the burst (ArqSender::onAck
    // refuses it: an impossible group, another epoch) counts as a miss, its sender free past its
    // end, and its command is not obeyed. An applied word's command that differs from the rung
    // moves the next burst to it, flips the mark and resizes the window. The sender never changes
    // rung on its own. `missed`: none decoded (`ack_samples`: an ACK's length, which one sent at
    // the window's latest start would have).
    void acked(const wire::AckWord& word, SampleTime ack_end);
    void missed(SampleTime ack_samples);

   private:
    ArqSender& arq_;
    PeerTiming timing_;
    RungCode rung_;
    bool mark_ = false;
    RungShapes shapes_;
    std::optional<RungCode> unconfirmed_from_;  // the rung before an unconfirmed switch
    std::optional<ReplyWindow> window_;         // the burst on the air's, once its end is known
    SampleTime free_at_ = 0;                    // when the peer hears again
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
