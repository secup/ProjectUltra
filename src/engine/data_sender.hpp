#pragma once

// The caller's side of a transfer (docs/design/engine.md, The sender's turn): link's SenderTurns
// over an ArqSender, the file cut once, each burst packed, sealed under the call's data key and
// coded at its rung's shape, and each ACK window and outcome converted between rx's stream and
// the air. No audio and no threads: the engine's control step drives it.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/burst_pump.hpp"
#include "engine/call_trace.hpp"
#include "fec/codec.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/receipts.hpp"
#include "link/turns.hpp"
#include "phy/ofdm.hpp"
#include "rx/ack_receiver.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// The ACK word an ACK window decoded: wire opens the block; none when it decoded nothing or wire
// refuses it.
std::optional<wire::AckWord> ackWordOf(const rx::AckEvent& event);

class DataSender {
   public:
    // `setup`: the caller's DataSetup; `me`: this station. The file goes in one transfer.
    // `chirpless_floor_db`: StationSettings::chirpless_floor_db. A short call carrying
    // content supplies its callsign item as `prefix` once, on this first cut. What the peer
    // holds of a continued stream (setup.continued.at) is acknowledged, and never sent.
    DataSender(const session::DataSetup& setup, wire::StationHash me, const link::FileStream& file,
               double chirpless_floor_db = link::kChirplessFloorDb,
               std::span<const std::uint8_t> prefix = {});
    // SenderTurns holds a reference to arq_: a moved sender would plan against the source's queue.
    // Built in place.
    DataSender(const DataSender&) = delete;
    DataSender& operator=(const DataSender&) = delete;
    DataSender(DataSender&&) = delete;
    DataSender& operator=(DataSender&&) = delete;
    ~DataSender() = default;

    // Once before the first job, supply the prepared stream's exclusive item ends in
    // increasing order, without the callsign item. The sender owns a copy in air offsets.
    void trackItems(std::span<const std::uint32_t> unprefixed_ends);
    // Ends newly covered by the last answer, including the callsign prefix in each offset.
    // No entry for the callsign itself. A new burst or another answer clears the result; before
    // the first, those the peer held as the call began.
    std::span<const std::uint32_t> newlyReceived() const { return newly_received_; }

    // The next burst's job, keyed no earlier than `now` nor before the peer hears again; nullopt
    // while the last burst awaits its answer, or when nothing waits. A plan charges its frames'
    // sends, so the engine asks only when it will submit the job.
    // `lateness`: the most this station's frames can reach the air after `now` (a streamed burst's
    // start is capped at its decision's render allowance); a burst that could start past the
    // receiver's search keeps its anchor.
    // `room`: what the station's render may take; an OFDM burst named Short that could not start
    // within it goes Full (rendersInTime), which the receiver always searches. None: no limit.
    std::optional<tx::TxJob> nextJob(SampleTime now, SampleTime lateness = 0,
                                     const std::optional<RenderRoom>& room = std::nullopt);
    // What the next burst would carry new if its answer keeps the rung and the epoch, rendered
    // ahead while this one is on the air (engine.md, Turn timing): its rung, chirp order,
    // descriptor and the frames never sent. Only an OFDM burst's, and only while one awaits its
    // answer.
    struct Ahead {
        RungCode rung;
        sync::ChirpOrder order;
        std::vector<std::uint8_t> descriptor_air;
        std::vector<tx::TxFrame> frames;
    };
    // Encode at most the members that fit the remaining render budget.
    std::optional<Ahead> ahead(std::size_t limit = link::kMaxWindow) const;
    // When the next burst may key, if one is due; asking charges nothing.
    std::optional<SampleTime> readyAt() const {
        if (done()) return std::nullopt;
        return turns_->readyAt();
    }
    void paused() { turns_->paused(); }
    bool answeredLast() const { return turns_->answeredLast(); }
    RungCode rung() const { return turns_->rung(); }  // the next burst's
    SampleTime peerFreeAt() const { return turns_->peerFreeAt(); }
    // When the peer surely hears again, an answer still on its way included.
    SampleTime peerFreeBound() const;
    bool awaitingEnd() const { return turns_->awaitingEnd(); }
    const link::PeerTiming& timing() const { return turns_->timing(); }

    // The burst's key-down report (its frames' end on the air): the window rx's AckReceiver
    // searches, in stream positions (`input_latency` later than the air), with the peer's CFO
    // and the call's ACK key. rx times the ACK's sync, which follows peak control's lead-in.
    rx::AckWindow sent(SampleTime frame_end, SampleTime input_latency, double cfo_hz);
    // The same turn's second window, behind the control frame that asked for its ACK again.
    rx::AckWindow asked(SampleTime frame_end, SampleTime input_latency, double cfo_hz);
    // The burst's report was not whole (a member missing, or its air cut short): its answer
    // measures no member loss (link::SenderTurns::partlyAired). Before sent.
    void partlyAired() { turns_->partlyAired(); }
    // How much later than its own end the last burst's answer may key: a tail burst shorter than
    // W with a descriptor is answered from where W would have ended by a receiver that lost the
    // descriptor (link.md, The tail); zero for any other burst and for a call's first burst
    // (a peer that lost that header has no call to answer in). Its window (sent) and a held
    // teardown's Disconnect (the station's) both reach that far.
    SampleTime lateBy() const;

    // Whether the window's word is the receiver's Close (it passed the call's ACK-key CRC, as rx
    // decodes only under that key): the receiver ended the call (docs/design/link.md, Close).
    static bool closedBy(const rx::AckEvent& event);

    // The window's outcome. Returns whether an ACK answered the burst: only that is the peer's
    // evidence for the link-lost timer. A word wire refuses, or one commanding a rung outside the
    // call's robust set, is a miss.
    bool answered(const rx::AckEvent& event, SampleTime input_latency);

    // For the call trace (an observer): the last burst planned, as it went on the air, and what
    // the last answered() did.
    struct SentSlot {
        std::uint32_t seq;  // unwrapped (ArqSender::unwrapped)
        std::uint32_t offset;
        std::uint32_t length;
        bool repeat;  // a padding repeat of an earlier slot
    };
    struct SentBurst {
        std::uint16_t call_seq = 0;
        RungCode rung = kNoRung;
        std::uint8_t epoch = 0;
        bool descriptor = false;
        TraceAnchor anchor = TraceAnchor::None;
        // Its chirp's length as rendered (tx::TxJob::chirp): an anchor's, kept; a robust head's.
        sync::ChirpLength chirp = sync::ChirpLength::Full;
        SampleTime chirp_lead = 0;  // the key-down's frames' first sample to its first frame
        std::vector<SentSlot> slots;
        bool opens_call = false;  // a first burst, its head a CallBurst
    };
    const SentBurst& lastBurst() const { return last_burst_; }
    Band band() const { return band_; }  // the call's
    // The ACK the latest burst gets: the shape its rung's (tx::ackShapeFor), the full one before
    // any burst.
    const tx::AckShape& ackShape() const { return tx::ackShapeFor(band_, last_burst_.rung); }
    TraceDisposition lastDisposition() const { return disposition_; }
    const std::vector<link::ArqSender::Interval>& newlyAcked() const { return arq_.newlyAcked(); }
    std::optional<link::RungMove> takeMove() { return turns_->takeMove(); }

    // A late ACK can finish the entire stream while re-cut copies are still queued.
    // Count the actual encoded bytes, including the caller, even past the setup cap.
    bool done() const { return receipts_ ? receipts_->prefix() == stream_bytes_ : arq_.done(); }
    // Bytes of the stream acknowledged without a gap from its start, and all of them.
    std::uint32_t acknowledged() const { return receipts_ ? receipts_->prefix() : 0; }
    std::uint32_t streamBytes() const { return static_cast<std::uint32_t>(stream_bytes_); }
    bool failed() const { return !done() && arq_.failed(); }
    // Failed on no progress (rather than a frame's sends spent): ArqSender fails on it the moment
    // the count reaches its bound, and on spent sends only at a later plan.
    bool withoutProgress() const {
        return failed() && arq_.burstsWithoutProgress() >= link::kMaxBurstsWithoutProgress;
    }
    std::uint16_t base() const { return arq_.base(); }

   private:
    void noteBurst(const link::BurstPlan& plan, const std::optional<phy::OfdmShape>& shape,
                   TraceAnchor anchor, sync::ChirpLength chirp);
    bool aloneShort(const Rung& rung, const std::optional<phy::OfdmShape>& shape,
                    const std::optional<RenderRoom>& room) const;
    sync::ChirpLength chirpOf(const link::BurstPlan& plan,
                              const std::optional<phy::OfdmShape>& shape,
                              const std::optional<RenderRoom>& room) const;
    TraceAnchor anchorOf(const link::BurstPlan& plan, SampleTime latest_start) const;
    std::vector<std::uint8_t> headAir(RungCode rung, std::size_t slots, const fec::CodeSpec& code,
                                      bool anchored) const;
    tx::TxFrame frameOf(std::uint16_t seq, const Rung& rung, const fec::Codec& codec) const;
    wire::ControlFrame descriptorOf(RungCode rung, std::size_t slots, const fec::CodeSpec& code,
                                    bool anchored) const;

    link::ArqSender arq_;
    std::unique_ptr<link::SenderTurns> turns_;  // holds arq_
    std::uint32_t prefix_bytes_;
    std::uint32_t held_;
    std::size_t stream_bytes_;
    std::optional<link::ReceiptTracker> receipts_;
    std::span<const std::uint32_t> newly_received_;  // borrows the tracker's stable list
    std::uint32_t data_key_;
    std::uint32_t ack_key_;
    wire::StationHash me_;
    wire::StationHash peer_;
    Band band_;                    // the call's (session::DataSetup::band)
    std::uint16_t payload_bytes_;  // the call's announced stream (streamWindow)
    double chirpless_floor_db_;
    rx::AckWindow ackWindow(const link::ReplyWindow& early, SampleTime input_latency,
                            double cfo_hz) const;

    // Until a burst is answered, where the first opens the call (DataSetup::by_burst): its head
    // but for the members and the rung, at the call's seq.
    std::optional<wire::ControlFrame> opening_;
    std::uint32_t callee_key_;
    SentBurst last_burst_;
    TraceDisposition disposition_ = TraceDisposition::None;
};

}  // namespace ultra::engine
