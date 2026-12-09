#pragma once

#include "frame_v2.hpp"
#include "selective_repeat_arq_policy.hpp"
#include <algorithm>
#include <functional>
#include <optional>
#include <string>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace ultra {
namespace protocol {

// ARQ configuration
struct ARQConfig {
    uint32_t ack_timeout_ms = 8000;     // Time to wait for ACK (8s for faster retries on fading)
    int max_retries = 10;               // Max retransmission attempts (more retries for fading)

    // Selective Repeat specific
    size_t window_size = 4;             // TX window size (SR only)
    uint32_t sack_delay_ms = 2000;      // Delay before sending SACK (wait for burst to complete)
    // ACK batch size: send SACK after this many in-order data frames received.
    // 0 = "track window_size". Must be <= window_size
    // when nonzero; setWindowSize() clamps it down on shrink.
    uint32_t ack_batch_size = 0;
};

// ARQ statistics
struct ARQStats {
    int frames_sent = 0;
    int frames_received = 0;
    int acks_sent = 0;
    int acks_received = 0;
    int retransmissions = 0;
    int retransmissions_timeout = 0;
    int retransmissions_fast_hole = 0;
    int retransmissions_hole_probe = 0;
    int retransmissions_nack = 0;
    int timeouts = 0;
    int failed = 0;                     // Exceeded max retries
    int out_of_order = 0;               // Out-of-order frames (SR)
    int sacks_sent = 0;                 // Selective ACKs sent (SR)
    int sacks_received = 0;             // Sender-valid ACK/SACKs received, incl. valid duplicates (SR)
    int hole_events = 0;                // ACK hole indications observed
    int stale_acks_ignored = 0;         // ACK rejected as too old
    int future_acks_ignored = 0;        // ACK rejected as implausibly ahead
    int fabricated_acks_dropped = 0;    // ack referenced a seq NEVER SENT — corrupt/aliased/foreign, dropped
    int duplicate_acks_ignored = 0;     // ACK suppressed by dedup window
    // SACK trigger-reason counters (instrumentation, exclusive bumps —
    // each SACK send increments exactly one of these so the four sum equals
    // sacks_sent). Used to identify the dominant trigger before tuning.
    int sack_trigger_threshold = 0;     // frames_since_ack reached batch limit
    int sack_trigger_out_of_order = 0;  // hole detected (immediate, safety valve)
    int sack_trigger_timer = 0;         // sack_delay_ms timer flushed pending
    int sack_trigger_out_of_window = 0; // DATA arrived outside RX window
    int stale_epoch_acks_ignored = 0;   // ACK ignored: move-epoch != current TX epoch
                                        // (BUG-ARQ-SEQ-COLLISION)
    int descriptor_anchor_adoptions = 0;  // RX anchored to the peer's era/base from a burst
                                          // descriptor (INV-DESC-WINDOW-001)
    int descriptor_anchor_rejected = 0;   // descriptor anchor outside the peer's possible span
};

/**
 * Selective Repeat ARQ Controller
 *
 * Sliding window ARQ for higher throughput on HF:
 * - Maintains window of N frames in flight simultaneously
 * - Retransmits only failed frames (not entire window)
 * - Uses SACK (Selective ACK) with bitmap for efficiency
 * - Reorders out-of-order frames at receiver
 *
 * Compared to Stop-and-Wait:
 * - 2-4x higher throughput for typical HF RTT
 * - More complex state management
 * - Requires more memory (TX/RX buffers)
 *
 * Window size should be chosen based on:
 * - Round-trip time (RTT = propagation + processing)
 * - Frame duration
 * - Target throughput
 */
class SelectiveRepeatARQ {
public:
    struct DeferredTimeoutCommitResult {
        std::vector<Bytes> frames;
        bool terminal_failure = false;
    };

    explicit SelectiveRepeatARQ(const ARQConfig& config = ARQConfig{});

    // Callback types - frames are v2 serialized bytes
    using TransmitCallback = std::function<void(const Bytes&)>;
    using DataReceivedCallback = std::function<void(const Bytes& data)>;
    using SendCompleteCallback = std::function<void(bool success)>;

    void setCallsigns(const std::string& local, const std::string& remote);

    bool sendDataWithFlags(const Bytes& data, uint8_t flags);
    bool sendDataWithTypeAndFlags(const Bytes& data, v2::FrameType frame_type, uint8_t flags);
    bool sendFixedDataWithFlags(const Bytes& data, uint8_t flags);
    bool sendFixedDataWithTypeAndFlags(const Bytes& data, v2::FrameType frame_type, uint8_t flags);

    bool isReadyToSend() const;
    size_t getAvailableSlots() const;
    size_t getTxInFlightBytes() const;
    // True when tick(elapsed_ms) will retransmit at least one frame on TIMEOUT (same conditions as
    // tick: an active unacked slot whose timer expires, not suspended). Lets
    // the caller change the PHY profile BEFORE the resend is rendered (MC-DPSK timeout fallback).
    bool timeoutRetransmitDue(uint32_t elapsed_ms) const;
    // Highest retransmit count among active un-acked TX slots (0 if nothing in flight). The
    // rate controller polls this to detect a frame STUCK at a too-aggressive rate (the fade
    // troughs keep killing it) so it can escape-drop to a more robust rung before max_retries.
    int maxInFlightRetryCount() const;
    // The most ACK rounds any in-flight frame has been missing from (heard_miss_count).
    int maxInFlightHeardMissCount() const;

    bool lastRxHadMoreData() const { return last_rx_more_data_; }
    uint8_t lastRxFlags() const { return last_rx_flags_; }
    v2::FrameType lastRxFrameType() const { return last_rx_frame_type_; }
    // True only inside the data callback of a below-window FILE salvage (salvageBelowWindowFileFrame):
    // that frame is not in the in-order delivery, so it never opens or switches a file receive
    // (INV-FILE-START-ORDER-001).
    bool lastRxWasBelowWindowSalvage() const { return rx_below_window_salvage_; }

    // §RETX-PACING (docs/RETX_PACING_DESIGN_2026_07_03.md §1.1): forward progress of the
    // most recent FRESH ack processed by handleAckFrame = (frames retired by the cumulative
    // base advance) + (newly-set SACK bits). −1 = no fresh ack since the last
    // consumeAckProgress() — stale/future/DUPLICATE acks (the existing ack-signature dedup)
    // return early and never touch this, so re-heard SACK copies cannot fabricate a phantom
    // zero-progress round. This ARQ-window state is the identity-agnostic ground truth for
    // round accounting (never FileTransfer chunk counters — BUG-FILE-ACK-IDENTITY).
    int lastAckProgressFrames() const { return last_ack_progress_frames_; }
    // Round consumption: the Connection reads the outcome exactly once per round boundary,
    // then re-arms the "no ack this round" sentinel.
    void consumeAckProgress() { last_ack_progress_frames_ = -1; }

    // §RETX-PACING §1.3 trigger #2: push every pending (active, un-acked) TX slot's
    // retransmit timer out by `ms`, so the per-slot RTO cannot blind-fire around a
    // trough-pacing hold armed at a round boundary (one hold state must gate BOTH the
    // turn refill and the slot RTO, or the RTO leaks around the hold). Deliberately NOT
    // a global freeze: acked/inactive slots, ACK-repeat jobs, SACK timers, hole-probe
    // state and the receiver role are untouched.
    void deferPendingRetransmits(uint32_t ms);

    void onFrameReceived(const Bytes& frame_data);

    void tick(uint32_t elapsed_ms);

    void setTransmitCallback(TransmitCallback cb);
    void setDataReceivedCallback(DataReceivedCallback cb);
    void setSendCompleteCallback(SendCompleteCallback cb);

    using TransmitBatchCallback = std::function<void(const std::vector<Bytes>&)>;
    void setTransmitBatchCallback(TransmitBatchCallback cb);

    // Connection's collapse escape needs to inspect a timeout round after tick() has
    // unwound but before any old-geometry DATA reaches the physical transmitter.  This
    // opt-in changes only timeout batches: tick publishes exact serialized identities as
    // intents, and the owner must either commit or cancel them synchronously after tick.
    // Without it, the callback is egress.
    void setDeferredTimeoutCommitEnabled(bool enabled) {
        deferred_timeout_commit_enabled_ = enabled;
    }
    DeferredTimeoutCommitResult commitDeferredTimeoutRetransmits(
        const std::vector<Bytes>& intents);
    size_t cancelDeferredTimeoutRetransmits(const std::vector<Bytes>& intents,
                                            bool suspend_until_mode_resolution);
    size_t resumeDeferredTimeoutRetransmits(uint32_t timeout_ms = 1);

    // TRANSPORT MERGE: tone-burst ACK on the interactive path. When this callback is
    // installed (and the transport is ready), sendSack() emits the ack as a fast
    // tone-burst — base_seq + the (low 6 bits of the) RX bitmap — via the callback
    // instead of a SACK control frame; otherwise the SACK-frame path is used.
    // has_final mirrors the FINAL flag the SACK would have carried. move_epoch is the
    // receiver's adopted 2-bit move-epoch to echo in the tone-burst payload bits 40-41.
    using ToneBurstSackCallback =
        std::function<void(uint16_t base_seq, uint32_t bitmap, bool has_final,
                           uint8_t move_epoch)>;
    void setEmitToneBurstSackCallback(ToneBurstSackCallback cb) {
        on_emit_tone_burst_sack_ = std::move(cb);
    }
    // A callback can be wired before the host has installed a physical tone
    // transmitter.  Keep the control-frame plane alive until that transport is
    // genuinely ready; otherwise a tail gap can suppress its only usable feedback.
    void setToneBurstSackTransportReady(bool ready) {
        tone_burst_sack_transport_ready_ = ready;
    }
    // Sender side: consume an incoming tone-burst ACK. Reconstructs the full 16-bit
    // ack base from the 6-bit group_seq (nearest to tx_base-1) and drives the standard
    // ack path (handleAckFrame), so selective-repeat behaves identically to a SACK.
    // move_epoch is the payload's epoch echo (bits 40-41).
    // Returns false only when the payload is outside the sent-window/epoch support and
    // therefore must not drive Connection-level rate, ALC, or refill side effects. A valid
    // same-epoch duplicate returns true: it may be a fresh physical keepalive after a lost
    // repair ACK even though it contributes no new ARQ progress.
    bool onToneBurstAck(uint8_t group_seq6, uint32_t bitmap, uint8_t move_epoch);

    // Side-effect-free counterpart used by the PHY monitor before it commits a
    // CRC-valid timing candidate. Checks sequence/epoch support and rejects bitmap
    // claims for frames this sender has not emitted. The stateful onToneBurstAck()
    // repeats the same gates as defense in depth.
    bool isToneBurstAckPlausible(uint8_t group_seq6, uint32_t bitmap,
                                 uint8_t move_epoch) const;

    // Receiver side, BURST-AWARE ACK (transport merge): the unified path delivers a
    // whole decoded burst (group) at once. The receiver knows the group boundary, so
    // instead of the per-frame coalescing heuristic (which can't see "the group ended"
    // and stalls a sub-window burst), bracket the group's frames with these:
    //   beginGroupReceive() — suppress the per-frame ack decision while feeding frames;
    //   endGroupReceiveAndAck() — emit EXACTLY ONE tone-burst ack (cumulative base +
    //     hole bitmap) for the whole burst. Always emits, even for an all-duplicate
    //     group, so a sender retransmit can never get stuck waiting for an ack.
    void beginGroupReceive() { group_ack_deferred_ = true; }
    void endGroupReceiveAndAck();

    // STOP-AND-WAIT burst sender: resend the in-flight UNACKED frames (the holes the
    // receiver is missing) on demand, in seq order from the window base, up to
    // max_frames. The caller invokes this with burst buffering open so the holes land in
    // the SAME group as the new frames that fill the rest of the budget ([holes]+[new]),
    // keeping the pipe full instead of sending a lonely 1-frame resend. Returns how many
    // were actually resent (a frame that hits max_retries is dropped, not counted).
    size_t retransmitInFlightUnacked(size_t max_frames);

    // Frames received OUT OF ORDER and buffered in the RX window past the current base
    // (a hole below them blocks in-order delivery). The unified path delivers in order,
    // so these aren't visible to file_transfer_ yet; surface the count so the GUI's
    // "received" progress advances on ANY frame, not just contiguous ones.
    size_t bufferedRxFrameCount() const;

    ARQStats getStats() const { return stats_; }
    void resetStats() { stats_ = ARQStats{}; }

    void reset();
    // Drop all pending TX slots and advance to a fresh sequence boundary. A terminal
    // frame failure has already removed the failed slot before Connection can unwind,
    // so callers handling that event must force the move-epoch bump even when no other
    // live slot remains; otherwise the peer can stay pinned behind the abandoned seq.
    void abortPendingTx(bool force_move_epoch_bump = false);
    // A transfer ends inside the connection (a file cancel): the window restarts at seq 0 like
    // reset(), but the move epoch is the connection's - never reset inside it
    // (BUG-TONEACK-EPOCH-UNPROTECTED). Re-used seqs (this era sent any) start a new TX era, so a
    // late ACK of the cancelled transfer cannot retire the next one's seq; the RX era stays the
    // peer's (its own re-numbered frames carry its new era).
    void resetForNewTransfer();

    // Set the code rate for DATA frame total_cw calculation
    void setCodeRate(CodeRate rate);
    CodeRate getCodeRate() const { return code_rate_; }

    // DESC-SWITCH telemetry (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §5.1):
    // read-only view of the TX move-epoch for the sender's commit log. A CLEAN-boundary
    // commit never bumps it (an empty window has nothing to abort — see setCodeRate's
    // bump condition).
    uint8_t txMoveEpoch() const { return tx_epoch_; }
    // WAITING-REBASE voice (BUG-UNANCHORED-SILENCE-ESCAPE, design §5.3): receiver
    // side — true while the unanchored interregnum holds (epoch adopted, era base
    // not yet seen, total ack silence). Connection reads it per burst-group event
    // to emit the rung_cmd=3 "waiting-rebase" tone signal.
    bool rxWaitingRebase() const { return rx_epoch_wait_rebase_; }
    // The peer's burst descriptor named its window anchor (INV-DESC-WINDOW-001,
    // protocol/descriptor_window_anchor.hpp): its move epoch and its tx base mod 8192. Adopts
    // the era and anchors rx_base at that base unless this end is already anchored in that
    // era. A descriptor reaches us before any of its group's frames, so a group whose every
    // frame fails still draws an ACK in the sender's era, and a lost era-head frame does not
    // leave us unanchored. Returns true when adopted.
    bool adoptPeerWindowAnchor(uint8_t epoch, uint16_t base_low);
    // WAITING-REBASE voice, sender side: the peer told us it is unanchored — the
    // era-base frame (head-of-burst, the most fade-exposed acquisition slot) keeps
    // dying. Force the BASE slot's retransmit timer due so the existing resend
    // machinery re-sends it promptly — typically as a STANDALONE single-frame
    // burst with its own preamble (a different acquisition shape than the
    // head-of-burst slot that kept failing). All standard pacing/dedup applies.
    void expireBaseSlotTimerForRebase();

    // Set the fixed-OFDM DATA geometry (codewords per frame). Changing it aborts
    // pending TX so one ARQ window can never mix serialized geometries.
    void setFixedFrameCodewords(int cw_count);
    int getFixedFrameCodewords() const { return fixed_frame_codewords_; }

    // Set window size (1 = stop-and-wait behavior for MC-DPSK)
    void setWindowSize(size_t size) {
        size = selective_repeat_arq_policy::clampWindowSize(size, MAX_WINDOW);
        config_.window_size = size;
        // Clamp ack_batch_size if it would exceed the new window — protects
        // against setter ordering where Connection::enterConnected() shrinks
        // the window after a wider batch was previously configured.
        config_.ack_batch_size = selective_repeat_arq_policy::clampAckBatchSize(
            config_.ack_batch_size, config_.window_size, MAX_WINDOW);
    }
    size_t getWindowSize() const { return config_.window_size; }
    // Frames this end puts in flight at most (0 = the window). Transmit side only: the receive
    // window stays the window, because the peer's burst length is the peer's choice and this end
    // acknowledges at the burst's marked last frame whatever its length (PHYSICAL_BURST_END).
    void setTxInFlightCap(size_t cap) { tx_in_flight_cap_ = cap; }
    size_t getTxInFlightCap() const { return tx_in_flight_cap_; }
    // Advances whenever in-flight frames are abandoned (a rate or frame-geometry change, an
    // explicit abort). A caller that keeps a ledger of what those frames carried - the file
    // layer - rewinds it exactly when this moves, never on a prediction of it.
    uint32_t txAbortGeneration() const { return tx_abort_generation_; }
    uint16_t getRxBaseSeq() const { return rx_base_seq_; }

    uint16_t getTxBaseSeq() const { return tx_base_seq_; }
    uint16_t getTxNextSeq() const { return tx_next_seq_; }
    // True when the receiver has acknowledged `seq`: retired below the base, or SACKed in the
    // window. A seq at or beyond the next one assigned was never sent: false.
    bool txSeqAcknowledged(uint16_t seq) const;
    // Seqs sent and not yet cumulatively acknowledged (tx_next - tx_base).
    size_t txOutstanding() const {
        return static_cast<size_t>(static_cast<uint16_t>((tx_next_seq_ - tx_base_seq_) & 0xFFFF));
    }
    // ACK batch size: send SACK after this many in-order data frames received.
    // 0 (default) means "track window_size". Nonzero values must be
    // <= window_size; otherwise ALPHA can
    // saturate the window before BRAVO ACKs and stall on the sack_delay
    // fallback timer.
    void setAckBatchSize(uint32_t n) {
        config_.ack_batch_size = selective_repeat_arq_policy::clampAckBatchSize(
            n, config_.window_size, MAX_WINDOW);
    }
    uint32_t getAckBatchSize() const { return config_.ack_batch_size; }

    // Set ACK timeout (adaptive based on waveform frame duration)
    // In-flight-aware timeout table. Index = frames outstanding, 1..kMaxWindow; entry [window]
    // must equal the scalar. Supplied by the Connection from the same policy function, so the
    // ARQ holds no timing knowledge; (nullptr, 0) clears it and the scalar applies again.
    void setAckTimeoutTable(const uint32_t* table, size_t count) {
        ack_timeout_table_n_ = std::min(count, sizeof(ack_timeout_table_) / sizeof(uint32_t));
        for (size_t i = 0; i < ack_timeout_table_n_; ++i) ack_timeout_table_[i] = table[i];
    }

    // A CHANGED timeout means a new timing regime (waveform crossing, MC-DPSK rung, OFDM rate):
    // the RTT estimator's samples describe the old one, so it restarts (RFC 6298: a new path
    // starts from the initial RTO). A surviving estimator stays pinned by the default floor to
    // the configured value it was sampled under: after an OFDM -> MC-DPSK crossing the sender
    // would keep OFDM's 15.6 s instead of MC-DPSK's 24-45 s, resend every burst just before its
    // ACK arrives (Karn then discards every sample, so it never corrects) and key over the ACKs
    // (BUG-ARQ-RTO-SURVIVES-WAVEFORM-CROSSING). The same value again keeps the estimator.
    void setAckTimeout(uint32_t timeout_ms) {
        if (timeout_ms != config_.ack_timeout_ms) {
            have_rtt_estimator_ = false;
            srtt_ms_ = 0.0f;
            rttvar_ms_ = 0.0f;
        }
        config_.ack_timeout_ms = timeout_ms;
        if (!have_rtt_estimator_) {
            adaptive_ack_timeout_ms_ = timeout_ms;
        }
    }
    uint32_t getAckTimeout() const { return config_.ack_timeout_ms; }
    // The retransmission timeout for a burst of `frames` in flight (the INFLIGHT-RTO table): both
    // ends build it for the rung, so a receiver can predict when the sender resends a group.
    uint32_t ackTimeoutForFrameCount(size_t frames) const { return ackTimeoutForFrames(frames); }
    // True when the timeout depends on the outstanding-frame count (a table is installed, MC-DPSK).
    // Without one, every count gets the full-window scalar.
    bool hasPerFrameCountTimeouts() const { return ack_timeout_table_n_ > 0; }
    // Forget a pending (delayed) SACK without sending it: an ACK that could not reach the sender
    // before its resend is not keyed at all. What it would have reported rides the next ACK, which
    // is cumulative (base + hole bitmap).
    void dropPendingSack() {
        sack_pending_ = false;
        sack_timer_ms_ = 0;
        frames_since_ack_ = 0;
        group_ack_deferred_ = false;
    }

    // Commit an explicit deadline to the exact DATA frame identities that physically
    // went on air in one half-duplex round. Padding contributes to the Connection's
    // timeout calculation but never matches a TX slot. Other live holes are suspended
    // until a later physical round actually emits them, preventing a near-expiry timer
    // from launching a second half-duplex burst under the current one. This bypasses
    // (without mutating) the mode-wide/adaptive estimator and can move a transmitted
    // slot's timer both up and down.
    size_t rearmTransmittedDataFrames(const std::vector<Bytes>& frames,
                                      uint32_t timeout_ms);
    // Lengthen the running timeout of exactly these transmitted frames by extra_ms (an IDENT keyed
    // ahead of them, INV-STATION-ID-001); no other slot changes. Returns the frames matched.
    size_t extendTransmittedDataFrames(const std::vector<Bytes>& frames, uint32_t extra_ms);

    // Set delayed SACK coalescing timer
    void setSackDelay(uint32_t ms) { config_.sack_delay_ms = std::max(1u, ms); }
    uint32_t getSackDelay() const { return config_.sack_delay_ms; }

    // Stream-aware tail-of-burst override: when set to nonzero, frames
    // explicitly marked FINAL arm the SACK timer at this shorter delay instead
    // of sack_delay_ms. Ordinary MORE_FRAG=0 message boundaries are not enough:
    // a multi-message physical burst can contain several such frames.
    // Sentinel 0 (default): every frame uses sack_delay_ms.
    void setSackDelayShort(uint32_t ms) { sack_delay_short_ms_ = ms; }
    uint32_t getSackDelayShort() const { return sack_delay_short_ms_; }

    // OFDM burst streams need a quiet-interval SACK timer: each decoded DATA
    // frame proves the physical burst is still arriving, so the delayed SACK
    // timer should slide forward until an airtime-derived burst-tail interval
    // has passed.
    // Disabled by default: the earliest timer wins.
    void setSackDelaySlidesOnData(bool enabled) { sack_delay_slides_on_data_ = enabled; }
    bool getSackDelaySlidesOnData() const { return sack_delay_slides_on_data_; }

    // MC-DPSK continuous bursts decode several DATA frames from one physical
    // waveform. Once the ACK batch threshold is reached, transmitting a SACK
    // no longer risks colliding with a per-frame preamble still in flight.
    // Leave disabled for OFDM streams, where MORE_FRAG is still the guard.
    void setAckBatchThroughMoreFrag(bool enabled) { ack_batch_through_more_frag_ = enabled; }

    // Immediate out-of-order SACKs are the default recovery safety valve. OFDM
    // physical-hold profiles can defer in-burst hole reports until the sender's
    // burst airtime has cleared, avoiding a control turn inside DATA.
    void setImmediateOutOfOrderSackEnabled(bool enabled) {
        immediate_out_of_order_sack_enabled_ = enabled;
    }

    // Set max retries before giving up on a frame
    void setMaxRetries(int retries) { config_.max_retries = std::max(1, retries); }
    int getMaxRetries() const { return config_.max_retries; }

    // Sender: an ACK carrying the same cumulative base and bitmap as the last accepted one is
    // ignored for arq_policy::ackDedupWindowMs(basis) after it (the same SACK heard twice).
    void setAckDedupBasisMs(uint32_t ms) { ack_dedup_basis_ms_ = std::max(1u, ms); }
    uint32_t getAckDedupBasisMs() const { return ack_dedup_basis_ms_; }

    // Tone-burst partial (hole-bearing) SACK sliding delay: fires this long after the
    // LAST out-of-order frame decoded in a burst, coalescing the burst's holes into one
    // SACK that the sender hears in the inter-burst gap. MUST be >= one sender frame
    // airtime, else on a long-frame waveform (MC-DPSK, ~3691 ms/frame) the SACK fires
    // while the sender is still transmitting a trailing (failed) frame -> half-duplex
    // collision -> the sender never hears the NACK -> RTO whole-window resend ->
    // phase-locked livelock (BUG-MCDPSK-ACK-COLLISION). Default 1500 ms is correct for
    // OFDM (short frames); the Connection scales it to the frame airtime for MC-DPSK.
    void setToneBurstPartialSackDelayMs(uint32_t ms) {
        tone_burst_partial_sack_delay_ms_ = std::max(1u, ms);
    }

    using ReceiveWindowAdvancedCallback = std::function<void(uint16_t base_seq, size_t window_size)>;
    void setReceiveWindowAdvancedCallback(ReceiveWindowAdvancedCallback cb) {
        on_rx_window_advanced_ = std::move(cb);
    }
    using TxFrameSubmittedCallback = std::function<void(uint16_t seq)>;
    void setTxFrameSubmittedCallback(TxFrameSubmittedCallback cb) {
        on_tx_frame_submitted_ = std::move(cb);
    }
    using TxBaseAdvancedCallback = std::function<void(uint16_t base_seq)>;
    void setTxBaseAdvancedCallback(TxBaseAdvancedCallback cb) {
        on_tx_base_advanced_ = std::move(cb);
    }
    using TxFrameFailedCallback = std::function<void(uint16_t seq)>;

    void setTxFrameFailedCallback(TxFrameFailedCallback cb) {
        on_tx_frame_failed_ = std::move(cb);
    }
    using TurnRequestCallback = std::function<bool()>;
    void setTurnRequestCallback(TurnRequestCallback cb) {
        should_request_turn_ = std::move(cb);
    }

private:
    friend struct SelectiveRepeatARQTestAccess;

    enum class RetransmitCause : uint8_t {
        TIMEOUT,
        FAST_HOLE,
        HOLE_PROBE,
        NACK
    };

    // TX state per frame in window
    struct TXSlot {
        bool active = false;        // Slot in use
        Bytes frame_data;           // Serialized v2 frame to send/resend
        uint16_t seq = 0;           // Sequence number
        int fixed_frame_codewords = v2::kDefaultFixedFrameCodewords;
        uint32_t timeout_ms = 0;    // Time until retransmit
        // Unified stop-and-wait may have more live holes than fit in the current
        // physical group. Only identities in the group on air may run an RTO; later
        // holes stay suspended until a subsequent group actually transmits them.
        bool timeout_suspended = false;
        // A deferred timeout intent was canceled because a synchronized MODE_CHANGE now
        // owns egress. Kept separate from ordinary physical-round suspension so mode
        // resolution resumes only the slots it froze, never unrelated later holes.
        bool timeout_transition_suspended = false;
        uint64_t first_tx_ms = 0;   // ARQ monotonic clock when first sent
        bool rtt_sample_eligible = false; // Karn-safe RTT sampling guard
        int retry_count = 0;        // Number of retransmits
        // ACK rounds that came back without this frame. A retransmission timeout is not one: a
        // round that drew nothing says nothing about the frame (INV-RATE-EVIDENCE-001).
        int heard_miss_count = 0;
        bool acked = false;         // ACK received (waiting for earlier frames)
        int hole_ack_count = 0;     // Consecutive ACKs showing this frame as gap
        int fast_retx_count = 0;    // Number of fast retransmits for current hole context
        uint32_t fast_retx_cooldown_ms = 0; // Prevent ACK-repeat storms from immediate re-retransmit
        bool hole_probe_armed = false;      // Timer armed for progress-based probe retx
        uint32_t hole_probe_timer_ms = 0;   // Countdown to hole probe retx
        int hole_probe_count = 0;           // Number of hole-probe retransmits in current epoch
    };

    // RX state per frame in receive window
    struct RXSlot {
        bool received = false;      // Frame received
        uint16_t seq = 0;           // Sequence number
        Bytes payload;              // Received payload
        uint8_t flags = 0;          // Frame flags
        v2::FrameType type = v2::FrameType::DATA;
    };

    // Maximum window size. Control frames already carry a 32-bit SACK bitmap;
    // keep the production cap at 16 for bounded memory/latency while allowing
    // clean OFDM audio chains to cover real soundcard buffering.
    static constexpr size_t MAX_WINDOW = 16;

    ARQConfig config_;
    CodeRate code_rate_ = CodeRate::R1_4;  // Default R1/4, updated when connected
    int fixed_frame_codewords_ = v2::kDefaultFixedFrameCodewords;

    // Callsigns
    std::string local_call_;
    std::string remote_call_;

    // TX state
    std::array<TXSlot, MAX_WINDOW> tx_window_;
    uint16_t tx_base_seq_ = 0;      // First unACKed sequence number
    uint16_t tx_next_seq_ = 0;      // Next sequence to assign
    size_t tx_in_flight_ = 0;       // Number of frames in flight
    size_t tx_in_flight_cap_ = 0;   // setTxInFlightCap (0 = the window)
    uint32_t tx_abort_generation_ = 0;  // txAbortGeneration

    // RX state
    std::array<RXSlot, MAX_WINDOW> rx_window_;
    uint16_t rx_base_seq_ = 0;      // Next expected sequence
    bool last_rx_more_data_ = false;
    uint8_t last_rx_flags_ = 0;
    v2::FrameType last_rx_frame_type_ = v2::FrameType::DATA;
    bool rx_below_window_salvage_ = false;
    bool rx_final_delivered_since_sack_ = false;
    // Burst-aware ack (transport merge): while true, handleDataFrame suppresses the
    // per-frame ack decision; endGroupReceiveAndAck() emits one ack for the group.
    bool group_ack_deferred_ = false;

    // Delayed SACK for half-duplex (wait for burst to complete)
    bool sack_pending_ = false;     // SACK waiting to be sent
    uint32_t sack_timer_ms_ = 0;    // Time until SACK is sent
    // Stream-aware tail override (0 = "use sack_delay_ms for both legs").
    uint32_t sack_delay_short_ms_ = 0;
    bool sack_delay_slides_on_data_ = false;
    bool ack_batch_through_more_frag_ = false;
    bool immediate_out_of_order_sack_enabled_ = true;

    // ==================== MOVE-EPOCH (BUG-ARQ-SEQ-COLLISION) ====================
    // The seq collision it prevents:
    // a rate-change TX abort rewinds tx_next_seq_ to the sender's (possibly STALE,
    // under one-way ACK loss) tx_base_seq_ and re-chunks DIFFERENT file bytes under
    // seqs the receiver already retired. Two independent per-direction 2-bit (mod-4)
    // counters:
    //
    //   tx_epoch_ — MY data direction. BUMP: (a) in setCodeRate(), when the TX-abort
    //     branch fires (rewinds tx_next_seq_ — the seq-REUSE collision arm); (b) in
    //     abortPendingTx() when it drops live unacked payload: forward abandonment
    //     (tx_base -> tx_next) never re-uses a seq, but
    //     a mid-window regrid through the CW-change abort alone (same-rate mod change,
    //     e.g. QAM16 R3/4 -> QPSK R3/4, where setCodeRate early-returns) leaves the
    //     receiver's in-order rx_base below the abandoned seqs with no rebase-anchor —
    //     an unfillable hole, the SAME bug by the other door. Any abort dropping live
    //     payload is a seq<->payload remap = new era. The two bumps are mutually
    //     exclusive per move (whichever abort runs first empties the window, so the
    //     other's condition sees nothing live). STAMP: every DATA-frame send path ORs
    //     epochToFlags(tx_epoch_)
    //     into flags; additionally EPOCH_REBASE is stamped iff the frame is created
    //     while seq == tx_base_seq_ ("nothing un-retired below me in this era" — an
    //     invariant that stays true for the frame's whole life, since only a
    //     setCodeRate rewind could put an older seq back on air and that clears the
    //     slot + bumps the epoch). Retransmits re-send the serialized bytes, so both
    //     stamps ride along. GATE: handleAckFrame extracts the ACK's epoch echo
    //     (SACK bitmap bits 16-17, or the tone-burst payload epoch folded in by
    //     onToneBurstAck) and IGNORES any ACK whose epoch != tx_epoch_ (stale era —
    //     formed against a pre-abort grid; retiring anything on it is the
    //     phantom-retire). Ignoring an ACK is always protocol-safe (= ACK lost).
    //     It also keeps a late stale ACK from advancing tx_base past the rewound
    //     tx_next (below-base zombie transmissions).
    //
    //   rx_epoch_ — the PEER's data direction, adopted from the wire. On a DATA frame
    //     whose epoch != rx_epoch_ (serial half-duplex channel => any change is a
    //     NEWER era; old-era frames cannot arrive after new-era ones): adopt the
    //     epoch, discard ALL buffered rx slots + pending SACK/ack-repeat state
    //     (old-era numbering is unusable; the sender's requeue re-covers those bytes
    //     on the new grid), then anchor:
    //       * frame has EPOCH_REBASE  -> rx_base_seq_ = frame.seq (exact era base —
    //         cumulative claims below it only name seqs the sender already retired,
    //         so no fabrication is possible);
    //       * frame lacks EPOCH_REBASE (era head was lost) -> enter the UNANCHORED
    //         interregnum (rx_epoch_wait_rebase_): window bookkeeping suspended, ALL
    //         acks suppressed (any cumulative ack built from the old rx_base would
    //         fabricate delivery of new-era seqs = the disease), FILE payloads are
    //         salvage-delivered (offset-idempotent), everything else dropped. The
    //         sender hears silence -> RTO -> resends its window base-first; the
    //         EPOCH_REBASE frame re-arrives and anchors us. A rebase frame that
    //         fails max_retries kills the transfer exactly as an undecodable frame
    //         does (no NEW failure mode).
    //     NOT re-anchor-to-any-incoming-seq (the naive rule): if the first new-era
    //     frame heard is NOT the sender's base (head loss), anchoring to it makes the
    //     next cumulative ACK claim the lost head frames -> sender retires them ->
    //     their bytes become permanently unresendable — the very hole the epoch
    //     prevents. ECHO: sendSack stamps rx_epoch_ into SACK bitmap bits 16-17 (window
    //     <= 16 occupies bits 0-15; bits 24-31 must stay 0 for the decodeSackBitmap
    //     legacy-8-bit shim) / the tone-burst callback epoch argument.
    //
    // Residual (documented, accepted): mod-4 wrap — 4 TX aborts with ZERO frames
    // decoded in between return to the same epoch value (below-window frames then
    // fall back to the below-window salvage path). NACK-type frames carry no epoch: they trigger retransmits,
    // never retirement (a stale NACK causes at worst a duplicate resend).
    uint8_t tx_epoch_ = 0;             // stamps outgoing DATA; gates incoming ACKs
    uint8_t rx_epoch_ = 0;             // adopted from incoming DATA; echoed in ACKs
    bool rx_epoch_wait_rebase_ = false; // unanchored interregnum (see block comment)
    uint32_t frames_since_ack_ = 0; // Frames received since last ACK sent

    // Sizes the duplicate-ACK suppression window (setAckDedupBasisMs).
    uint32_t ack_dedup_basis_ms_ = 80;
    // Tone-burst partial-SACK sliding delay (>= one sender frame airtime). Default
    // 1500 ms (OFDM-correct); the Connection scales it up for MC-DPSK.
    uint32_t tone_burst_partial_sack_delay_ms_ = 1500;

    bool last_ack_signature_valid_ = false;
    uint16_t last_ack_seq_ = 0;
    uint32_t last_ack_bitmap_ = 0;
    uint32_t ack_dedup_timer_ms_ = 0;
    // §RETX-PACING §1.1 round-progress accessor state (see lastAckProgressFrames()).
    int last_ack_progress_frames_ = -1;

    // Monotonic ARQ time and adaptive RTO estimator (Karn-safe)
    uint64_t arq_time_ms_ = 0;
    bool have_rtt_estimator_ = false;
    float srtt_ms_ = 0.0f;
    float rttvar_ms_ = 0.0f;
    uint32_t adaptive_ack_timeout_ms_ = 0;
    uint32_t ack_timeout_table_[selective_repeat_arq_policy::kMaxWindow + 1] = {};
    size_t ack_timeout_table_n_ = 0;

    // Statistics
    ARQStats stats_;

    // Callbacks
    TransmitCallback on_transmit_;
    TransmitBatchCallback on_transmit_batch_;
    bool deferred_timeout_commit_enabled_ = false;
    ToneBurstSackCallback on_emit_tone_burst_sack_;
    bool tone_burst_sack_transport_ready_ = true;
    DataReceivedCallback on_data_received_;
    SendCompleteCallback on_send_complete_;
    ReceiveWindowAdvancedCallback on_rx_window_advanced_;
    TxFrameSubmittedCallback on_tx_frame_submitted_;
    TxBaseAdvancedCallback on_tx_base_advanced_;
    TxFrameFailedCallback on_tx_frame_failed_;
    TurnRequestCallback should_request_turn_;

    // Internal helpers
    bool toneBurstSackTransportReady() const {
        return static_cast<bool>(on_emit_tone_burst_sack_) &&
               tone_burst_sack_transport_ready_;
    }
    size_t seqToSlot(uint16_t seq) const;
    // TX-side span to walk/accept: the frames actually outstanding, at least the window.
    // A rate step down shrinks the timing-derived window with frames still in flight
    // (MC-DPSK DBPSK -> 16-FSK: 3 -> 1); those frames stay ACK-able and SACK-able
    // (BUG-ARQ-WINDOW-SHRINK-ACK-DROP). Timeout resends stay inside the window (the burst
    // length the receiver expects). Bounded by MAX_WINDOW slots.
    size_t txSpan() const;
    bool isInTXWindow(uint16_t seq) const;
    bool isInRXWindow(uint16_t seq) const;

    // MOVE-EPOCH helpers.
    // Stamp epoch bits (+ EPOCH_REBASE when seq == tx_base_seq_) into DATA flags.
    uint8_t stampMoveEpochFlags(uint8_t flags, uint16_t seq) const;
    // Discard all rx-window slots + pending SACK/ack-repeat state on era adoption
    // (mirrors setCodeRate's receiver-side discard).
    void discardRxStateForEpochAdoption(const char* reason);
    // Hand a buffered FILE slot to the delivery callback under ITS OWN flags (MORE_FRAG / FINAL, as
    // advanceRXWindow does), then restore the frame being handled: a salvaged FINAL chunk went up
    // marked MORE_FRAG and a compressed file never finalized (audit 2026-12-08).
    void deliverSalvagedSlot(const RXSlot& slot);
    // Returns true when the frame was fully consumed by the move-epoch layer
    // (unanchored interregnum: salvage/drop + ack silence).
    bool handleMoveEpochOnData(const v2::DataFrame& frame);

    void transmitData(const Bytes& data);
    void transmitDataBatch(const std::vector<Bytes>& frames);
    void handleDataFrame(const v2::DataFrame& frame);
    // handleDataFrame's steps. An in-window frame is stored (storeInWindowDataFrame), traced,
    // then ACKed: the tail-gap NACK, the plan (planInWindowAck), and the immediate SACK or the
    // delayed SACK timer. An out-of-window frame is salvaged when it is a below-window FILE
    // frame, then reported and SACKed.
    struct InWindowDataRx {
        uint16_t expected_seq = 0;  // the receive base before this frame
        size_t slot = 0;
        bool new_frame = false;     // false: a duplicate
        bool out_of_order = false;
        int rx_base_advance = 0;    // how far the receive window moved on this frame
    };
    struct InWindowAckPlan {
        bool out_of_order_sack_allowed = false;
        bool immediate_ack = false;
        bool arm_delayed_timer = false;
    };
    void handleInWindowDataFrame(const v2::DataFrame& frame, uint16_t seq,
                                 bool frame_more_frag, bool frame_final);
    InWindowDataRx storeInWindowDataFrame(const v2::DataFrame& frame, uint16_t seq);
    void traceInWindowDataRx(const v2::DataFrame& frame, uint16_t seq, const InWindowDataRx& rx,
                             bool frame_more_frag, bool frame_final) const;
    void maybeSendTailGapNack(uint16_t expected_seq, bool out_of_order, bool frame_more_frag,
                              bool frame_final);
    InWindowAckPlan planInWindowAck(const InWindowDataRx& rx, bool frame_more_frag,
                                    bool frame_final, bool batch_threshold_reached,
                                    bool batch_ack_allowed) const;
    void sendOrArmInWindowSack(const InWindowAckPlan& plan, bool frame_final);
    void handleOutOfWindowDataFrame(const v2::DataFrame& frame, uint16_t seq);
    void salvageBelowWindowFileFrame(const v2::DataFrame& frame, uint16_t seq);
    bool handleAckFrame(const v2::ControlFrame& frame);
    // handleAckFrame's steps. ackAdmissible: false (reason counted) for an ACK from another era,
    // stale, implausibly far ahead, or acking a seq never sent. The two retire steps add the
    // frames they confirm to ack_progress_frames.
    bool ackAdmissible(uint16_t seq, uint32_t bitmap, uint8_t ack_epoch);
    void retireCumulativelyAckedFrames(uint16_t seq, int& ack_progress_frames);
    void markSackedFrames(uint32_t bitmap, int& ack_progress_frames);
    void maybeFastRetransmitBaseHole(uint16_t seq, uint32_t bitmap);
    void handleNackFrame(const v2::ControlFrame& frame);

    void retransmitFrame(size_t slot,
                         RetransmitCause cause,
                         std::vector<Bytes>* deferred_timeout_batch = nullptr);
    void performRetransmitFrame(size_t slot,
                                RetransmitCause cause,
                                std::vector<Bytes>* deferred_timeout_batch = nullptr);
    std::optional<size_t> matchingLiveTXSlot(const Bytes& frame_data) const;
    void advanceTXWindow();
    void notifyTXBaseAdvanced(uint16_t base_before);
    void advanceRXWindow();
    void sendSack();
    void sendFrameNack(uint16_t seq);
    void maybeSampleRTT(TXSlot& slot);
    uint32_t currentAckTimeoutMs() const;
    uint32_t ackTimeoutForFrames(size_t frames) const;
    void rearmOutstandingTimeouts();

    uint32_t buildRXBitmap() const;
};

} // namespace protocol
} // namespace ultra
