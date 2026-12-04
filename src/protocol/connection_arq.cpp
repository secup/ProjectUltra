// Connection - ARQ wiring: burst-group RX, frame dispatching, ARQ configuration,
// burst windows, burst flush and timeout batches
// Split from connection.cpp (code move only).

#include <chrono>
#include <atomic>
#include "connection.hpp"
#include <map>
#include "link_control_plan.hpp"
#include "mcdpsk_frame.hpp"
#include "connection_policy.hpp"
#include "descriptor_window_anchor.hpp"
#include "sync/acquisition_mode.hpp"
#include "waveform_selection.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <bit>
#include <cctype>
#include <limits>
#include <filesystem>
#include "connection_internal.hpp"

namespace ultra {
namespace protocol {

bool Connection::rateSwitchCarriesAnchor(uint8_t target_rung) const {
    if (!sync::structureAcquisitionEnabled()) return true;
    if (negotiated_mode_ != WaveformMode::OFDM_NARROW) return false;
    // The 500 Hz light group start was lost cold at AWGN 0 dB and acquired at 3 dB (GUI, 500 Hz IF
    // filter): the floor of cold acquisition on the 2048/21 grid, on the same in-band scale as the
    // narrowband latent table.
    constexpr float kNarrowColdAcquisitionFloorDb = 3.0f;
    return target_rung != kRungIdxNone && latentNarrowThetaForRung(target_rung) < kNarrowColdAcquisitionFloorDb;
}

namespace {
// Floor for the tone-burst ACK listen window the sender arms after a DATA round.
constexpr uint32_t kInteractiveToneAckWindowMs = 8000;  // floor: monitor arm window for the ack

uint32_t ackRepeatDelayForControlAirtimeMs(uint32_t control_airtime_ms) {
    return control_airtime_ms +
           selective_repeat_arq_policy::kAckRepeatMaxJitterMs +
           connection_policy::kCarrierSenseSackCoalesceMs;
}

Bytes makeOFDMBurstPadPayload(CodeRate rate, int cw_count, size_t pad_index,
                              int lifting_z = 27) {
    // A pad frame keeps the v2 layout (the compact encoder sends only frames addressed to the
    // peer), so it is sized by the v2 capacity.
    const size_t capacity = (lifting_z == 81)
        ? v2::getFixedFramePayloadCapacityZ(rate, cw_count, 81)
        : v2::getFixedFramePayloadCapacity(rate, cw_count);
    Bytes payload(capacity);
    if (payload.empty()) {
        return payload;
    }

    // Fill the dummy frame instead of sending an empty DATA payload. Empty pad
    // frames leave most fixed-frame info bits as all-zero LDPC codewords, which
    // are prone to ugly "4/4 CWs OK but frame invalid" tail artifacts in fading.
    uint32_t x = 0xA5C35A7Du ^
                 (static_cast<uint32_t>(rate) << 24) ^
                 static_cast<uint32_t>(pad_index * 0x9E3779B1u);
    for (size_t i = 0; i < payload.size(); ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        payload[i] = static_cast<uint8_t>(x & 0xFF);
    }
    payload[0] = 0x7F;  // reserved dummy discriminator if a hash collision ever delivers it
    return payload;
}

bool shouldPadPartialOFDMBurst(WaveformMode mode,
                               Modulation modulation,
                               CodeRate rate,
                               float fading_index,
                               float snr_db,
                               FileTransferState file_state,
                               size_t burst_frames) {
    if (!isOFDMMode(mode)) {
        return false;
    }
    if (file_state != FileTransferState::SENDING) {
        return connection_policy::isHighThroughputOFDMMode(modulation, rate) &&
               connection_policy::shouldPadBurstGroup(burst_frames);
    }

    return connection_policy::shouldPadHighRateFadingBurst(
        modulation,
        rate,
        connection_policy::isNearAwgnOFDM(fading_index, snr_db),
        burst_frames);
}

bool isFinalDataFrame(const Bytes& frame_data) {
    auto hdr = v2::parseHeader(frame_data);
    return hdr.valid &&
           hdr.type == v2::FrameType::DATA &&
           frame_data.size() > 3 &&
           ((frame_data[3] & v2::Flags::FINAL) != 0);
}

}

void Connection::onBurstGroupReceived(uint16_t group_seq, const std::vector<Bytes>& frames,
                                      bool all_ok, float quality, uint16_t frame_mask,
                                      uint8_t group_size,
                                      bool geometry_proven) {
    notePeerHeard();
    if (disconnect_teardown_active_) {
        return;
    }
    // One seq space end to end: the sender formed these frames through arq_, so each
    // decoded frame goes back through the ARQ window (processArqFrame). arq_
    // dedups/reorders by the frames' own seqs, delivers in order, and emits the
    // tone-burst ack itself, which the sender's arq_ consumes (seqs match).
    (void)all_ok; (void)frame_mask; (void)group_seq;
    // §14.43 closed-loop rate feedback + RECEIVER GUI "Adapt:" bar. THIS callback is where the
    // graded per-group decode headroom [0,1] is MEASURED (streaming_burst_interleave:
    // 1 - worst_CW_LDPC_iters/80). Record it so (a) BRAVO's Adapt bar shows it — the sender's
    // bar is fed via applyAdaptiveRateFeedback(), which the RECEIVER never runs — and (b) the
    // next tone-burst ack carries it back to ALPHA in rate_hint (the loop the unification cut).
    if (quality >= 0.0f) {
        last_group_quality_ = quality;
    }
    // The size of the group this end last framed: the backstop's estimate of a group whose
    // descriptor is lost (noteAnchoredBurstNoGroup).
    if (geometry_proven && group_size > 0) {
        last_rx_group_frames_ = group_size;
    }
    // The burst this group's tone ACK answers, proven or not: the sender sized its resend
    // deadline from the frames it put on the air, so the ACK-length cap must too. A one-frame
    // resend whose geometry was unproven would keep the cap at the previous 8-frame burst and a
    // long final ACK would run past the sender's one-frame resend.
    if (group_size > 0) {
        tone_ack_burst_frames_ = group_size;
        tone_ack_group_sized_ = true;
    }
    // Waveform follow: the first OFDM group after an up-crossing settles it, before this
    // group's ACK is stamped (a group that delivered nothing calls the crossing off in it).
    noteRxOfdmBurstAfterCrossing(all_ok || frame_mask != 0);
    noteFollowOfdmDelivery(all_ok ? static_cast<int>(group_size)
                                  : std::popcount(static_cast<uint32_t>(frame_mask)));
    noteRxOfdmGroupForFollow(all_ok || frame_mask != 0);
    // RX-RATE-CMD Phase 2 (ULTRA_RX_RATE_CMD): refresh the receiver's standing rung
    // command BEFORE the ARQ emits this group's tone-burst ACK (endGroupReceiveAndAck
    // below) so the verdict rides THIS ACK — the crater is visible to the sender one
    // whole escape-detection cycle (~2×RTO) earlier than its own zero-progress
    // evidence. Hard no-op while the knob is OFF.
    // RX-AUTHORITY: compute the receiver's ABSOLUTE rung verdict for this group BEFORE
    // its ACK emits — the command rides THIS ACK.
    // Delivered fraction for the goodput-graded crater predicate: frame_mask
    // bits are the DELIVERED frames of this group (the full-crater arm below
    // reads mask==0 as zero delivered), so popcount/group_size is the measured
    // per-group delivery. Only meaningful with a known group size — pass -1
    // otherwise so the predicate keeps its legacy binary form.
    const uint8_t delivered_frames = static_cast<uint8_t>(
        std::min<unsigned>(std::popcount(frame_mask), group_size));
    const float delivered_fraction =
        (group_size > 0)
            ? static_cast<float>(delivered_frames) / static_cast<float>(group_size)
            : -1.0f;
    updateRxAuthorityCommand(all_ok, quality, /*full_crater=*/!all_ok && frame_mask == 0,
                             delivered_fraction, delivered_frames, group_size,
                             geometry_proven);
    // ALC RUNAWAY GUARD: a fully-failed group invalidates any
    // accumulated LOW-level streak — those readings were fade-trough artifacts,
    // not drive-starvation evidence (see the SACK-emit advisory gate).
    if (!all_ok && frame_mask == 0) {
        rx_level_low_streak_ = 0;
    }
    // BURST-AWARE ACK: this callback IS the group boundary the operator pointed to —
    // "whatever ALPHA sends as a burst, BRAVO must ack, it knows the group ended."
    // Bracket the group's frames so arq_ suppresses its per-frame ack heuristic
    // (which can't ack a sub-window burst) and emits EXACTLY ONE tone-burst ack for
    // the whole burst at the end — cumulative base + hole bitmap, every burst.
    // Live "incoming burst" status for the GUI — the flashing partial-group
    // indicator (group #, X decoded / Y group size from frame_mask). Set this BEFORE
    // processing the frames: if this group completes the file, the file-received
    // callback (setFileReceivedCallback -> burst_activity_ = {}) fires DURING
    // processArqFrame and must WIN. Previously this block ran after the loop and
    // re-activated the indicator post-completion, so it kept flashing "received
    // group X/Y" after the "File Received" toast (looked like an extra/late group).
    {
        unsigned decoded = 0;
        for (uint16_t m = frame_mask; m; m &= (m - 1)) ++decoded;      // popcount = X
        // Y = the REAL group size from the descriptor (modem passes burst_group_size).
        // The old bit-length-of-frame_mask trick UNDERCOUNTS when the group's TRAILING
        // frame(s) fail (a failed frame is a 0 bit, so it's invisible to bit-length) —
        // e.g. a 3-frame group with seq 2 faded showed "2/2" instead of "2/3". Fall
        // back to that heuristic only if group_size wasn't supplied (group_size==0).
        unsigned group_bits = 0;
        for (uint16_t m = frame_mask; m; m >>= 1) ++group_bits;        // bit-length
        unsigned Y = group_size > 0
                         ? group_size
                         : (group_bits > decoded ? group_bits : decoded);
        if (Y < decoded) Y = decoded;
        burst_activity_.active = true;
        burst_activity_.group_seq = group_seq;
        burst_activity_.frames_decoded = static_cast<uint8_t>(decoded);
        burst_activity_.frames_in_group = static_cast<uint8_t>(Y);
        ++burst_activity_.groups_seen;
    }
    // Keep physical-egress provenance true for the *whole* logical processing
    // transaction, not just endGroupReceiveAndAck(): a FINAL DATA frame may
    // synchronously emit its completion SACK from inside processArqFrame().
    // However, a configured/stale fallback N is accounting only.  It does not
    // prove that the peer's physical turn ended, and must not bypass the
    // frontend's recent-RX/CCA gates.  This is defense-in-depth behind the
    // decoder's unproven-marker suppression: if another untrusted outcome ever
    // reaches here, its ACK remains asynchronous and cannot key mid-burst.
    tone_ack_group_complete_context_ = geometry_proven;
    // Software-ALC needs a different, narrower provenance contract than the
    // cumulative SACK: did THIS decoder callback contain any CRC-valid DATA for
    // us? Compute it before processArqFrame(), which can synchronously emit the
    // FINAL ACK. Addressed-away ULPAD frames do not qualify.
    tone_ack_alc_group_context_ = rx_level_verdict_pending_for_group_;
    rx_level_verdict_pending_for_group_ = false;
    tone_ack_group_has_decoded_data_context_ = std::any_of(
        frames.begin(), frames.end(), [this](const Bytes& frame) {
            const auto hdr = v2::parseHeader(frame);
            return hdr.valid && !hdr.is_control &&
                   v2::isAddressedToCallsign(hdr, local_call_);
        });
    arq_.beginGroupReceive();
    for (const auto& frame : frames) {
        auto hdr = v2::parseHeader(frame);
        // Name each frame on its way into the ARQ window so a frame lost between
        // here and the window leaves evidence (bounded: <= group_size lines per group).
        LOG_MODEM(INFO, "Connection: burst->arq %s seq=%u hdr_valid=%d len=%zu",
                  hdr.valid ? v2::frameTypeToString(hdr.type) : "?", hdr.valid ? hdr.seq : 0,
                  hdr.valid ? 1 : 0, frame.size());
        if (hdr.valid && !v2::isAddressedToCallsign(hdr, local_call_)) {
            LOG_MODEM(WARN, "Connection: burst frame seq=%u SKIPPED by pad/callsign filter (dst_hash=%06X)",
                      hdr.seq, hdr.dst_hash);
            continue;  // burst pad — addressed to the pad callsign
        }
        if (isAuthoritativeResponderHandshakeFrame(hdr)) {
            maybeConfirmResponderHandshake(
                "first CRC-valid burst frame from established initiator");
        }
        processArqFrame(frame);  // a file-completing frame clears burst_activity_ (wins)
    }
    // The ARQ emit callback is synchronous.  The provenance bracket began
    // before frame processing so both FINAL-immediate and boundary SACKs are
    // identified as causally safe.
    arq_.endGroupReceiveAndAck();
    tone_ack_group_complete_context_ = false;
    tone_ack_alc_group_context_ = false;
    tone_ack_group_has_decoded_data_context_ = false;
    // WAITING-REBASE voice (BUG-UNANCHORED-SILENCE-ESCAPE, design §5.3, gated on
    // ULTRA_RX_RATE_CMD): checked AFTER the frames processed — if THIS group carried
    // the era base, the interregnum just ended and no voice is needed. While it
    // holds, the ARQ suppressed the group ack above (total ack silence by design),
    // so this is the receiver's ONLY utterance: a tone burst with rung_cmd=3 whose
    // mask/type the sender never parses as an ack (consumed whole in
    // onToneBurstAck). It tells the sender "alive + forward link works + resend
    // the era base" — the anti-manufactured-collapse signal, on the 4-FSK plane
    // that out-survives every OFDM waveform in the trough.
    if (arq_.rxWaitingRebase() &&
        on_transmit_tone_burst_ack_) {
        ultra::waveform::tone_burst_ack::ToneBurstAckPayload voice;
        // This is an event identity, not the descriptor's transport group_seq.
        // Unified BURST_HEADER currently carries group_seq=0 for every physical
        // group, which made the sender dedup every voice after the first one.
        // Allocate once at the distinct group-outcome boundary; the front end's
        // cached RF repeat reuses this already-stamped payload unchanged.
        voice.group_seq = rebase_voice_event_seq_;
        rebase_voice_event_seq_ = static_cast<uint8_t>(
            (rebase_voice_event_seq_ + 1u) & 0x3Fu);
        voice.frame_mask = 0;  // meaningless — consumed whole, never as a SACK
        voice.type = ultra::waveform::tone_burst_ack::AckType::Nack;
        voice.rung_cmd = ultra::waveform::tone_burst_ack::kRungCmdReserved;  // 3
        LOG_MODEM(WARN,
                  "Connection: WAITING-REBASE — voicing unanchored state to the "
                  "sender (event_seq=%u, descriptor_group_seq=%u)",
                  static_cast<unsigned>(voice.group_seq),
                  static_cast<unsigned>(group_seq));
        publishToneAckAirtimeCap();
        on_transmit_tone_burst_ack_(voice, /*inbound_group_complete=*/true);
    }
    return;
}

size_t Connection::sendNextFragment() {
    MessageTxStatusDeferralGuard status_guard(*this);
    if (disconnect_teardown_active_) {
        burst_mode_active_ = false;
        burst_tx_buffer_.clear();
        return 0;
    }
    // A host transport is allowed to loop an ACK back synchronously from the
    // transmit callback. Defer that ACK's refill until this submission loop has
    // advanced its own indices; otherwise the nested refill can clear/reuse the
    // fragment vectors under the outer frame's references.
    const bool owns_refill_defer = !arq_callback_defer_refill_;
    if (owns_refill_defer) {
        arq_callback_defer_refill_ = true;
    }
    size_t new_fragments_submitted = 0;
    auto finish = [this, owns_refill_defer, &new_fragments_submitted]() {
        if (owns_refill_defer) {
            arq_callback_defer_refill_ = false;
            runDeferredArqRefill();
        }
        return new_fragments_submitted;
    };
    bool is_ofdm = isOFDMMode(negotiated_mode_);
    // MC-DPSK fragments burst like MC-DPSK file chunks (sendNextFileChunk): the same ARQ, frames
    // (compact DATA), tone ACK and timing-derived window (1-5). Stop-and-wait sent a multi-frame
    // message one fragment per turn: a 400-byte TNC block took ~16 s a fragment on a 16-FSK-F
    // session where the file path bursts the same bytes (BUG-MCDPSK-MESSAGE-STOP-AND-WAIT).
    const bool is_mc_dpsk = negotiated_mode_ == WaveformMode::MC_DPSK;
    const bool burst_fragments = (is_ofdm || is_mc_dpsk) && static_cast<bool>(on_transmit_burst_);
    const bool pipeline_fragments = is_ofdm || burst_fragments;

    // Enable burst buffering (OFDM and MC-DPSK, as the file path)
    if (burst_fragments) {
        burst_mode_active_ = true;
        burst_tx_buffer_.clear();
    }

    // UNIFIED PATH: bound a message burst to the SAME airtime budget as a file burst
    // (one budget-sized group per key-down, ack timeout sized to it) — so a large
    // message and a file transfer key down identically. SIZE_MAX (no cap) off wideband
    // OFDM, where a message fills the whole window.
    const bool repair_turn =
        is_ofdm && burst_mode_active_ &&
        arq_.getTxInFlightBytes() > 0;
    const size_t burst_frame_cap = prepareUnifiedBurstWindow(repair_turn);
    size_t submitted_this_call = 0;
    size_t retransmitted_frames = 0;

    // STOP-AND-WAIT parity with the file path: a tone SACK ends the previous physical
    // turn and identifies any holes. Put those repairs at the front of this turn, then
    // use the remaining airtime budget for new fragments. This also handles the tail
    // case where next_fragment_idx_ already reached the end and only one hole remains.
    if (is_ofdm && burst_mode_active_) {
        retransmitted_frames =
            arq_.retransmitInFlightUnacked(burst_frame_cap);
        submitted_this_call = retransmitted_frames;
        if (deferred_arq_failure_abort_) {
            burst_mode_active_ = false;
            burst_tx_buffer_.clear();
            return finish();
        }
    }
    while (arq_.isReadyToSend() && next_fragment_idx_ < pending_tx_fragments_.size()) {
        if (submitted_this_call >= burst_frame_cap) {
            break;  // one budget-sized group per burst (unified path)
        }
        const size_t fragment_index = next_fragment_idx_;
        const Bytes& chunk = pending_tx_fragments_[fragment_index];
        const size_t chunk_size = chunk.size();

        // Use pre-computed flags if available (from sendMessages batch),
        // otherwise derive from position (single-message fragmentation)
        uint8_t flags;
        if (fragment_index < pending_tx_fragment_flags_.size()) {
            flags = pending_tx_fragment_flags_[fragment_index];
        } else {
            bool is_last = (fragment_index + 1 == pending_tx_fragments_.size());
            flags = is_last ? v2::Flags::NONE : v2::Flags::MORE_FRAG;
        }
        // Text and binary objects alike ride plain DATA frames (their prefix tells them apart).
        const v2::FrameType frame_type = v2::FrameType::DATA;
        uint64_t message_token = 0;
        if (fragment_index < pending_tx_fragment_message_tokens_.size()) {
            message_token = pending_tx_fragment_message_tokens_[fragment_index];
        }

        LOG_MODEM(DEBUG, "Connection: Sending fragment %zu/%zu (%zu bytes, type=%s, flags=0x%02X)",
                  fragment_index + 1, pending_tx_fragments_.size(), chunk_size,
                  v2::frameTypeToString(frame_type), flags);

        // Advance before entering the transport callback. A synchronous ACK can
        // legitimately complete and clear the whole batch before this call returns.
        ++next_fragment_idx_;
        ++submitted_this_call;
        ++new_fragments_submitted;
        const bool sent =
            sendArqPayloadFrame(chunk, frame_type, flags, is_ofdm, message_token);
        if (!sent) {
            // No transport callback ran on refusal, so rolling the local indices
            // back is safe and leaves this exact fragment for a later refill.
            --next_fragment_idx_;
            --submitted_this_call;
            --new_fragments_submitted;
            LOG_MODEM(WARN,
                      "Connection: ARQ refused fragment %zu/%zu; retaining it for a later refill",
                      fragment_index + 1, pending_tx_fragments_.size());
            break;
        }
        noteDataTurnPayloadStarted(chunk_size);

        // Waveforms without a burst transport (narrowband MC-DPSK variants with no burst
        // callback) stay stop-and-wait.
        if (!pipeline_fragments && submitted_this_call >= 1) {
            break;
        }
    }

    // Flush burst buffer
    if (burst_fragments) {
        burst_mode_active_ = false;
        flushBurstBuffer(retransmitted_frames > 0);
    }
    return finish();
}

// =============================================================================
// FRAME DISPATCHING
// =============================================================================

void Connection::onFrameReceived(const Bytes& frame_data,
                                 bool physical_turn_complete) {
    MessageTxStatusDeferralGuard status_guard(*this);
    if (frame_data.size() < 2) {
        return;
    }

    // Check v2 magic
    uint16_t magic = (static_cast<uint16_t>(frame_data[0]) << 8) | frame_data[1];
    if (magic != v2::MAGIC_V2) {
        LOG_MODEM(TRACE, "Connection: Ignoring frame with wrong magic");
        return;
    }
    notePeerHeard();

    auto header = v2::parseHeader(frame_data);
    if (!header.valid) {
        LOG_MODEM(TRACE, "Connection: Ignoring frame with invalid header");
        return;
    }

    // Check if frame is for us
    uint32_t our_hash = v2::hashCallsign(local_call_);
    if (header.dst_hash != our_hash && header.dst_hash != 0xFFFFFF) {
        LOG_MODEM(TRACE, "Connection: Ignoring frame for different station");
        return;
    }

    // A responder remains logically CONNECTED during its close-recovery grace,
    // so ConnectionState alone cannot protect this boundary.  Once teardown is
    // active, only a duplicate/crossed DISCONNECT and (for a local/crossed close)
    // its sentinel ACK are authoritative.  Stale DATA, MODE_CHANGE, turnover,
    // file control, and ordinary ACKs must not mutate ARQ state or trigger egress.
    // A new call during the re-ACK grace after the peer closed: the caller has finished the old
    // session (a station whose ACK faded retries DISCONNECT, it does not call), so the grace ends
    // and the CONNECT is handled as a call to an idle station. Dropped here, a station that hung up
    // and redialed waited out the whole ~24 s grace plus a CONNECT retry (TNC reconnect: 31 s
    // second connects against 15 s, BUG-REDIAL-WAITS-OUT-GRACE).
    if (header.type == v2::FrameType::CONNECT && peerClosedGraceActive()) {
        LOG_MODEM(INFO, "Connection: CONNECT during the peer-close grace - ending the grace for "
                        "the new call");
        close_.resetAnswering();
        enterDisconnected("Remote disconnected");
    }
    if (disconnect_teardown_active_ &&
        !isAllowedDisconnectTeardownRx(header)) {
        LOG_MODEM(DEBUG,
                  "Connection: Dropping %s seq=%u during disconnect teardown",
                  v2::frameTypeToString(header.type), header.seq);
        return;
    }

    // Only a CRC-valid, locally-addressed post-CONNECT header from the established
    // peer proves that peer advanced past CONNECT_ACK. This deliberately excludes
    // duplicate CONNECT, probe traffic, and valid traffic from another station.
    if (isAuthoritativeResponderHandshakeFrame(header)) {
        maybeConfirmResponderHandshake(
            "first CRC-valid classic frame from established initiator");
    }

    // Waveform follow: any CRC-valid frame from the peer ends this end's silence, as a receiver
    // (rx_follow_silence_ms_) and as a sender (the down-crossing's silent rounds): a link that
    // carries the peer's frames is not dead. Otherwise an escape's MODE_CHANGE ACK arriving after
    // a long trough can be followed by a down-crossing on silent rounds counted inside the trough.
    if (!remote_call_.empty() && v2::hashCallsign(remote_call_) == header.src_hash) {
        rx_follow_silence_ms_ = 0;
        follow_silent_rounds_ = 0;
    }

    // Resolve source callsign from hash if possible
    std::string src_call;
    if (!remote_call_.empty() && v2::hashCallsign(remote_call_) == header.src_hash) {
        src_call = remote_call_;
    } else if (!pending_remote_call_.empty() && v2::hashCallsign(pending_remote_call_) == header.src_hash) {
        src_call = pending_remote_call_;
    }

    LOG_MODEM(DEBUG, "Connection: Received %s seq=%d from hash 0x%06X",
              v2::frameTypeToString(header.type), header.seq, header.src_hash);

    // DISCONNECT now uses control-frame encoding (20 bytes) for hardened
    // 1-CW handling. Keep ConnectFrame fallback for legacy peers/log replay.
    if (header.type == v2::FrameType::DISCONNECT) {
        if (auto ctrl = v2::ControlFrame::deserialize(frame_data)) {
            handleDisconnect(*ctrl, src_call);
            return;
        }

        if (auto conn = v2::ConnectFrame::deserialize(frame_data)) {
            std::string frame_src_call = conn->getSrcCallsign();
            if (!frame_src_call.empty()) {
                src_call = frame_src_call;
            }
            handleDisconnectFrame(*conn, src_call);
            return;
        }

        LOG_MODEM(WARN, "Connection: Failed to parse DISCONNECT frame");
        return;
    }

    // Check frame type category and dispatch accordingly
    if (v2::isConnectFrame(header.type)) {
        // CONNECT/CONNECT_ACK/CONNECT_NAK - parse as ConnectFrame (carries full callsigns)
        auto conn = v2::ConnectFrame::deserialize(frame_data);
        if (conn) {
            // Extract callsign from frame if available
            std::string frame_src_call = conn->getSrcCallsign();
            if (!frame_src_call.empty()) {
                src_call = frame_src_call;  // Use verified callsign from frame
            }

            switch (conn->type) {
                case v2::FrameType::CONNECT:
                    handleConnect(*conn, src_call);
                    break;
                case v2::FrameType::CONNECT_ACK:
                    handleConnectAck(*conn, src_call);
                    break;
                case v2::FrameType::CONNECT_NAK:
                    handleConnectNak(*conn, src_call);
                    break;
                default:
                    break;
            }
        }
    } else if (v2::isControlFrame(header.type)) {
        // Control frames (DISCONNECT, ACK, NACK, etc) - parse as ControlFrame
        auto ctrl = v2::ControlFrame::deserialize(frame_data);
        if (ctrl) {
            switch (ctrl->type) {
                case v2::FrameType::ACK:
                    if (state_ == ConnectionState::DISCONNECTING) {
                        if (ctrl->seq == v2::DISCONNECT_SEQ) {
                            LOG_MODEM(INFO, "Connection: Disconnect acknowledged (seq=0x%04X)", ctrl->seq);
                            enterDisconnected("Disconnect complete");
                        } else {
                            LOG_MODEM(DEBUG, "Connection: Ignoring stale data ACK seq=%d while disconnecting", ctrl->seq);
                        }
                    } else if (state_ == ConnectionState::CONNECTED) {
                        // Check if this ACK is for our pending MODE_CHANGE
                        if (mode_change_pending_ && ctrl->seq == mode_change_seq_) {
                            commitPendingModeChange("ACKed");
                        } else {
                            // Regular data ACK
                            if (turn_.localHolds()) {
                                armDataTurnTxGuard(dataTurnAckDiversityGuardMs(*ctrl));
                                if ((ctrl->flags & v2::Flags::TURN_REQUEST) != 0) {
                                    turn_.setPeerRequested(true);
                                    peer_turn_request_mcdpsk_ = last_rx_frame_mcdpsk_;
    peer_turn_request_mod_ = last_rx_frame_mcdpsk_mod_;
                                    LOG_MODEM(INFO,
                                              "Connection: Peer requested DATA turn on ACK seq=%u",
                                              ctrl->seq);
                                }
                            }
                            processArqFrame(frame_data);
                            maybeYieldDataTurn();
                        }
                    }
                    break;
                case v2::FrameType::NACK:
                    if (state_ == ConnectionState::CONNECTED) {
                        processArqFrame(frame_data);
                    }
                    break;
                case v2::FrameType::MODE_CHANGE:
                    handleModeChange(*ctrl, src_call);
                    break;
                case v2::FrameType::TURNOVER:
                    handleTurnover(*ctrl, src_call);
                    break;
                case v2::FrameType::TURN_REQUEST:
                    handleTurnRequest(*ctrl, src_call);
                    break;
                case v2::FrameType::FILE_CANCEL:
                    handleFileCancel(*ctrl, src_call);
                    break;
                case v2::FrameType::PROBE:
                case v2::FrameType::PROBE_ACK:
                    // PROBE not used - ignore (or could respond with CONNECT_NAK)
                    LOG_MODEM(DEBUG, "Connection: Ignoring PROBE (not supported)");
                    break;
                default:
                    break;
            }
        }
    } else {
        // Data frame - pass to ARQ
        if (state_ == ConnectionState::CONNECTED) {
            if (file_cancel_rx_drain_ms_ > 0 || file_cancel_reassert_ms_ > 0) {
                LOG_MODEM(INFO,
                          "Connection: Dropping stale DATA seq=%u during FILE_CANCEL drain/reassert (drain=%ums reassert=%ums)",
                          header.seq, file_cancel_rx_drain_ms_, file_cancel_reassert_ms_);
                if (file_cancel_rx_drain_ms_ == 0) {
                    file_cancel_rx_drain_ms_ = FILE_CANCEL_RX_DRAIN_MS;
                }
                maybeReassertFileCancelForStaleData();
                return;
            }
            if (physical_turn_complete) {
                // The classic path can carry either a full-anchored singleton or
                // the CRC-protected final member recovered after descriptor/head
                // loss. The decoder proved the physical turn is over in both
                // cases. Recreate the same logical group transaction used by
                // onBurstGroupReceived so the cumulative window (including prior
                // orphan DATA), duplicates, and FINAL each emit exactly one SACK
                // with safe reverse-egress provenance.
                // No exact group k/M reaches this classic tail path.  Never let an
                // outstanding startup UP command hitch a ride on its ACK.
                failClosedLatentStartupProbeUnknown("classic physical tail");
                rx_level_verdict_pending_for_group_ = false;
                tone_ack_alc_group_context_ = false;
                tone_ack_group_has_decoded_data_context_ = false;
                tone_ack_group_complete_context_ = true;
                arq_.beginGroupReceive();
                processArqFrame(frame_data);
                arq_.endGroupReceiveAndAck();
                tone_ack_group_complete_context_ = false;
            } else {
                processArqFrame(frame_data);
            }
        }
    }
}

void Connection::noteAnchoredBurstNoGroup(bool payload_seen) {
    if (disconnect_teardown_active_ ||
        state_ != ConnectionState::CONNECTED) {
        return;
    }
    // The peer originates DATA only while it holds the DATA turn (one ISS at a time). While this
    // end holds it, an anchor that framed no group is not a lost peer group - it is a false chirp
    // lock (on band-limited noise, or on the peer's own tone ACK) - and every consequence below
    // would be wrong: receiver-side rate and follow evidence at the sending station, and a
    // "re-confirm" keyed as its own burst ends, exactly when the peer ACKs that burst. Half-duplex,
    // the sender then cannot hear the ACK it is waiting for, and every round expires while the
    // receiver decoded every group (BUG-SENDER-BACKSTOP-STEALS-ACK).
    if (turn_.localHolds()) {
        LOG_MODEM(INFO,
                  "Connection: ANCHORED-BURST BACKSTOP ignored - this end holds the DATA turn, "
                  "the peer originates no group to re-confirm (payload_seen=%d)",
                  payload_seen ? 1 : 0);
        return;
    }
    LOG_MODEM(WARN,
              "Connection: ANCHORED-BURST BACKSTOP — re-confirm ack; "
              "payload_seen=%d group geometry unavailable",
              payload_seen ? 1 : 0);
    // This timer/backstop has no wire-proven group geometry.  Clear a standing startup
    // probe command before every ACK variant, including payload_seen=true where the
    // selector observation itself is intentionally withheld.
    failClosedLatentStartupProbeUnknown("anchored no-group backstop");
    // Waveform follow: an anchored OFDM burst after an up-crossing proves the sender crossed.
    noteRxOfdmBurstAfterCrossing(payload_seen);
    noteFollowOfdmDelivery(payload_seen ? 1 : 0);
    noteRxOfdmGroupForFollow(payload_seen);
    // Crater verdict BEFORE the ack so the command rides it (same ordering as
    // onBurstGroupReceived). A decoded fallback payload makes k=0 false, while
    // the lost descriptor leaves M unknowable; skip the selector observation
    // rather than inventing the latent controller's fallback 0/5 sample.
    if (connection_policy::shouldGradeAnchoredBackstopAsCrater(payload_seen)) {
        updateRxAuthorityCommand(/*all_ok=*/false, /*quality=*/0.0f, /*full_crater=*/true);
    } else if (payload_seen) {
        LOG_MODEM(INFO,
                  "Connection: ANCHORED-BURST selector observation withheld — "
                  "fallback DATA decoded but exact group k/M is unknown");
    }
    // This is a TIMER backstop, not a synchronous physical group boundary.  Its
    // 14.6 s deadline can expire after the peer has already started a new burst,
    // and such an ACK erases the head descriptors of the
    // recovery turn.  Keep asynchronous provenance so the frontend's CCA,
    // recent-RX, and decoder-air gates can defer/drop it safely.  A real group or
    // standalone physical completion uses the explicitly-safe paths instead.
    tone_ack_group_complete_context_ = false;
    rx_level_verdict_pending_for_group_ = false;
    tone_ack_alc_group_context_ = false;
    tone_ack_group_has_decoded_data_context_ = false;
    // BUG-BACKSTOP-RACES-RTO: a re-confirm that cannot end before the sender resends this group is
    // withheld - with or without payload decoded since the anchor (that payload is delivered; the
    // next ACK, cumulative, reports it). Those gates cannot stop it: the
    // backstop fires as the resend keys, before the resend has produced any decoder evidence,
    // and the energy CCA does not see a marginal burst (busy = 6 dB over the floor; a 5 dB
    // signal reads 6.2 dB) - every GUI backstop at ITU Good 5 dB keyed 0.85 s into the resend.
    // The group is unknown (its descriptor is what was lost): the last group this end framed
    // stands for it, the window before any. The ACK's airtime is the LONGEST staircase rung: the
    // frontend picks the duration at keying time from its own median of in-band readings, which
    // this end does not see - an estimate from measured_snr_db_ can read 0.85 s where the frontend
    // keys 3.4 s and let a re-confirm through into the resend. The
    // crater verdict above rides the next ACK, the one this end sends for the resend it now hears
    // whole.
    {
        namespace tba = ultra::waveform::tone_burst_ack;
        const size_t frames_est =
            last_rx_group_frames_ > 0 ? last_rx_group_frames_ : arq_.getWindowSize();
        const uint32_t sender_rto_ms = arq_.ackTimeoutForFrameCount(frames_est);
        constexpr uint32_t kLongestAckMs = tba::kTotalSymbols * tba::kSymbolMsMargSNR;
        const bool fits =
            connection_policy::anchoredBackstopReconfirmFits(sender_rto_ms, kLongestAckMs);
        LOG_MODEM(INFO,
                  "Connection: ANCHORED-BURST BACKSTOP — re-confirm %s: the sender resends a "
                  "%zu-frame group %u ms after its key-up; a %u ms ACK keyed now %s "
                  "(BUG-BACKSTOP-RACES-RTO)",
                  fits ? "sent" : "withheld", frames_est, sender_rto_ms, kLongestAckMs,
                  fits ? "ends before it" : "could not end before it - the verdict rides the next ACK");
        if (!fits) {
            // Nor later: a delayed SACK still pending for that payload would key just as blindly
            // (e.g. deferred until the provisional air end, just before the sender's resend).
            arq_.dropPendingSack();
            return;
        }
    }
    arq_.endGroupReceiveAndAck();
}

void Connection::noteBurstOutcomeUnknown() {
    if (disconnect_teardown_active_) {
        return;
    }
    rx_level_verdict_pending_for_group_ = false;
    tone_ack_alc_group_context_ = false;
    tone_ack_group_has_decoded_data_context_ = false;
    failClosedLatentStartupProbeUnknown("decoder abandoned unproven marker");
}

void Connection::processArqFrame(const Bytes& frame_data) {
    // The frames the next tone ACK answers, when no group size arrives for them (a resend
    // delivered frame by frame): its length cap (publishToneAckAirtimeCap).
    if (const auto h = v2::parseHeader(frame_data); h.valid && !h.is_control) {
        ++tone_ack_frames_since_ack_;
    }
    // TEST HOOK (env ULTRA_DROP_RX_SEQ=N): drop the FIRST receipt of the DATA frame with
    // seq=N to prove SELECTIVE repeat — the ack bitmap must then show only that hole and
    // the sender must resend ONLY that frame. One-shot: the resend is accepted.
    static const long kDropRxSeq = [] {
        const char* e = std::getenv("ULTRA_DROP_RX_SEQ");
        return e ? std::atol(e) : -1L;
    }();
    if (kDropRxSeq >= 0) {
        static std::atomic<bool> dropped_once{false};
        auto hdr = v2::parseHeader(frame_data);
        if (!dropped_once && hdr.valid && !hdr.is_control &&
            hdr.seq == static_cast<uint16_t>(kDropRxSeq)) {
            dropped_once = true;
            LOG_MODEM(WARN, "Connection: TEST-DROP RX DATA seq=%u (one-shot, proving selective repeat)",
                      hdr.seq);
            return;
        }
    }

    const bool outermost = !arq_callback_defer_refill_;
    if (outermost) {
        arq_callback_defer_refill_ = true;
    }

    arq_.onFrameReceived(frame_data);

    if (outermost) {
        arq_callback_defer_refill_ = false;
        runDeferredArqRefill();
    }
}

void Connection::onMCDPSKPartialFrame(const v2::PartialFrameCodewords& partial) {
    if (disconnect_teardown_active_ || state_ != ConnectionState::CONNECTED ||
        negotiated_mode_ != WaveformMode::MC_DPSK) {
        return;
    }
    if (!partial.valid()) {
        return;
    }
    const uint32_t our_hash = v2::hashCallsign(local_call_);
    if (partial.dst_hash != our_hash && partial.dst_hash != 0xFFFFFF) {
        return;
    }

    const bool outermost = !arq_callback_defer_refill_;
    if (outermost) {
        arq_callback_defer_refill_ = true;
    }

    arq_.onPartialFrame(partial);

    if (outermost) {
        arq_callback_defer_refill_ = false;
        runDeferredArqRefill();
    }
}

void Connection::onAcceptedOFDMDataSync(float sync_correlation) {
    notePeerHeard();
    if (disconnect_teardown_active_ || state_ != ConnectionState::CONNECTED || is_initiator_ ||
        !isOFDMMode(negotiated_mode_)) {
        return;
    }
    if (connect_ack_frame_.empty()) {
        return;
    }

    // A sync correlation is not authoritative peer state: a duplicate MC-DPSK
    // CONNECT can read as weak OFDM sync and then decode an empty group.
    // Destroying the cache would make that half-open permanent. A proactive
    // timed re-send is no better: it collides with the initiator's CONNECT retry
    // on the half-duplex channel.
    //
    // There is no scheduled retransmission: retain the immutable ACK bytes so a
    // fully decoded duplicate CONNECT can replay them reactively after the peer's
    // key-down has ended. A CRC-valid post-CONNECT frame from the established peer
    // clears the cache and confirms through maybeConfirmResponderHandshake().
    LOG_MODEM(INFO,
              "Connection: Accepted OFDM DATA sync (corr=%.2f) is not handshake proof; "
              "cached ACK retained for reactive duplicate-CONNECT replay",
              sync_correlation);
}

bool Connection::drainDeferredArqFailureAbort() {
    if (!deferred_arq_failure_abort_) {
        return false;
    }

    const bool failed_file =
        file_transfer_.getState() == FileTransferState::SENDING;
    const bool failed_fragment_batch = !pending_tx_fragments_.empty();
    const uint16_t failed_seq = deferred_arq_failure_seq_;

    // Resolve every status record owned by the active logical fragment batch, but do
    // not invoke application code while iterating the live deque. A FAILED callback is
    // allowed to synchronously send/reset/disconnect; publishing from local copies only
    // after ARQ retirement and epoch bump makes that reentrancy safe.
    std::vector<OutboundMessageTxRecord> failed_message_records;
    for (auto it = outbound_message_tx_records_.begin();
         it != outbound_message_tx_records_.end();) {
        const bool failed_seq_belongs_to_record =
            deferred_arq_failure_seq_valid_ && it->first_seq_valid &&
            (failed_seq == it->first_seq ||
             failed_seq == it->last_seq ||
             (seqBefore(it->first_seq, failed_seq) &&
              seqBefore(failed_seq, it->last_seq)));
        const bool belongs_to_active_fragment_batch =
            std::find(pending_tx_fragment_message_tokens_.begin(),
                      pending_tx_fragment_message_tokens_.end(),
                      it->token) != pending_tx_fragment_message_tokens_.end();
        if (!it->terminal_reported &&
            (failed_seq_belongs_to_record || belongs_to_active_fragment_batch)) {
            it->terminal_reported = true;
            failed_message_records.push_back(*it);
            it = outbound_message_tx_records_.erase(it);
        } else {
            ++it;
        }
    }

    deferred_file_refill_ = false;
    deferred_fragment_refill_ = false;
    burst_mode_active_ = false;
    burst_tx_buffer_.clear();

    // The failed slot was retired before this post-callback drain. Force a fresh
    // move epoch even if it was the only live slot, so the next DATA frame carries
    // EPOCH_REBASE and the peer can skip the deliberately abandoned sequence.
    arq_.abortPendingTx(/*force_move_epoch_bump=*/true);

    // Clear logical-transfer state before publishing any external callback. A callback
    // can now enqueue a new message safely: the old slots are gone, the epoch has
    // already advanced, and no outer iterator references application-owned state.
    if (failed_fragment_batch) {
        const size_t remaining =
            next_fragment_idx_ < pending_tx_fragments_.size()
                ? pending_tx_fragments_.size() - next_fragment_idx_
                : 0;
        LOG_MODEM(WARN,
                  "Connection: Fragment send failed, aborting remaining %zu fragments",
                  remaining);
    }
    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;

    deferred_arq_failure_abort_ = false;
    deferred_arq_failure_seq_valid_ = false;

    if (failed_file && state_ == ConnectionState::CONNECTED) {
        // A failed FILE requires a disconnect: move-epoch resets ARQ, but the peer's
        // file assembler remains RECEIVING and would reject the next FILE_START.
        LOG_MODEM(ERROR, "Connection: Terminal ARQ FILE failure; disconnecting to "
                         "reset peer transfer and sequence state");
        disconnect();
    } else {
        LOG_MODEM(ERROR,
                  "Connection: Terminal ARQ failure aborted the remaining logical "
                  "TX window; next DATA will rebase at move-epoch %u",
                  static_cast<unsigned>(arq_.txMoveEpoch()));
    }

    emitFailedMessageRecords(failed_message_records);

    if (failed_file) {
        file_transfer_.onSendFailed();
    } else if (on_message_sent_) {
        on_message_sent_(false);
    }
    return true;
}

void Connection::runDeferredArqRefill() {
    if (arq_callback_defer_refill_) {
        return;
    }

    drainDeferredArqFailureAbort();

    if (mode_change_pending_) {
        return;
    }

    const bool refill_file = deferred_file_refill_;
    const bool refill_fragments = deferred_fragment_refill_;
    deferred_file_refill_ = false;
    deferred_fragment_refill_ = false;

    if (state_ != ConnectionState::CONNECTED) {
        return;
    }
    // §RETX-PACING §1.3 trigger #1: retx_pace_hold_ms_ > 0 blocks the turn refill exactly
    // like the existing guards — the deferred-refill flags RE-LATCH below, so the refill
    // fires automatically (same [holes]+[new] coalescing, untouched) when the hold expires
    // in the CONNECTED tick.
    if (!turn_.localHolds() || file_cancel_confirm_pending_ || data_turn_tx_guard_ms_ > 0 ||
        retx_pace_hold_ms_ > 0) {
        deferred_file_refill_ = refill_file || deferred_file_refill_;
        deferred_fragment_refill_ = refill_fragments || deferred_fragment_refill_;
        return;
    }
    if (shouldPauseLocalDataForPeerRequest()) {
        deferred_file_refill_ = refill_file || deferred_file_refill_;
        deferred_fragment_refill_ = refill_fragments || deferred_fragment_refill_;
        maybeYieldDataTurn();
        return;
    }

    if (refill_file && file_transfer_.getState() == FileTransferState::SENDING) {
        sendNextFileChunk();
        if (drainDeferredArqFailureAbort()) {
            sendNextQueuedPayloadIfReady();
            return;
        }
    }

    const bool fragment_hole_remains =
        !pending_tx_fragments_.empty() && arq_.getTxInFlightBytes() > 0;
    if (refill_fragments &&
        !pending_tx_fragments_.empty() &&
        (next_fragment_idx_ < pending_tx_fragments_.size() ||
        fragment_hole_remains)) {
        sendNextFragment();
        if (drainDeferredArqFailureAbort()) {
            sendNextQueuedPayloadIfReady();
            return;
        }
    }

    sendNextQueuedPayloadIfReady();
}

void Connection::configureArqForCurrentDataMode() {
    // Each mode supplies its own in-flight timeout table below, or none (the scalar applies).
    arq_.setAckTimeoutTable(nullptr, 0);
    arq_.setTxInFlightCap(0);  // only a young MC-DPSK fallback spell caps it (below)
    arq_.setCodeRate(data_code_rate_);
    // Fixed DATA serialization and the PHY descriptor consume the same (cw, Z) tuple.
    const int physical_data_cw = data_frame_cw_count_;
    constexpr int physical_data_z = 27;
    arq_.setFixedFrameGeometry(physical_data_cw, physical_data_z);
    arq_.setAckBatchThroughMoreFrag(false);
    arq_.setSackDelaySlidesOnData(false);

    if (isOFDMMode(negotiated_mode_) || usesBoundedVariableMCDPSKFrames()) {
        file_transfer_.setMaxChunkPayload(currentDataPayloadCapacity());
    }

    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        const auto timing = connection_policy::mcDpskFrameTiming(
            data_modulation_,
            config_.mc_dpsk_num_carriers,
            config_.mc_dpsk_samples_per_symbol,
            data_frame_cw_count_);
        const size_t window_size = connection_policy::mcDpskWindowSizeForTiming(timing);
        arq_.setWindowSize(window_size);
        // A young fallback spell sends one frame per burst (followFallbackSmallWindowMs); the
        // receive window stays the window (the peer acknowledges at the marked last frame). An
        // up-step probe sends the lower rung's window until the rung is confirmed.
        arq_.setTxInFlightCap(mcDpskTxInFlightCap());
        arq_.setSackDelay(connection_policy::kCarrierSenseSackCoalesceMs);
        arq_.setSackDelayShort(0);
        arq_.setAckBatchThroughMoreFrag(true);
        arq_.setImmediateOutOfOrderSackEnabled(true);
        arq_.setAckRepeatCount(connection_policy::kCarrierSenseAckRepeatCount);
        arq_.setAckRepeatPeerBurstGuardMs(arq_.getSackDelay());
        // BUG-MCDPSK-ACK-COLLISION: the tone-burst partial (hole-bearing) SACK fires this
        // long after the last decoded out-of-order frame. It MUST exceed one MC-DPSK frame
        // airtime (~timing.data_ms), else it lands while the sender is still transmitting a
        // trailing failed frame of the same ~18.7 s window burst -> half-duplex collision ->
        // the sender never hears the NACK -> RTO whole-window resend -> phase-locked
        // livelock -> disconnect. One frame airtime + a T/R/decode margin lands the SACK in
        // the inter-burst gap. Floored at the 1500 ms OFDM default; stays well under the
        // ~31.6 s ACK RTO. (Carrier-sense — defer until the channel is heard idle — is the
        // fully radio-correct generalization; this airtime-scaled guard is the targeted fix.)
        // Compute the receiver tone-burst partial-SACK hold ONCE and feed it to BOTH the
        // receiver (setToneBurstPartialSackDelayMs) AND the sender's ACK RTO budget
        // (computeMCDPSKAckTimeoutMs) — otherwise the sender's deadline omits the hold the
        // receiver actually applies, times out before the ACK round-trip completes, and
        // blind-resends the whole window (BUG-MCDPSK-FILE-COMPLETION: the resulting doubled
        // airtime means the FINAL file chunk is never reached in-session -> never finalizes).
        // Previously the RTO was passed arq_.getSackDelay() = 30 ms carrier-sense coalesce,
        // NOT this ~6.4 s hold.
        const uint32_t sack_hold_ms = connection_policy::mcDpskPartialSackHoldMs(timing);
        arq_.setToneBurstPartialSackDelayMs(sack_hold_ms);
        uint32_t ack_timeout_ms = connection_policy::computeMCDPSKAckTimeoutMs(
            timing, window_size, sack_hold_ms,
            connection_policy::kCarrierSenseAckRepeatCount);
        if (data_modulation_ == Modulation::DBPSK &&
            config_.mc_dpsk_samples_per_symbol >= 2048) {
            ack_timeout_ms = std::max<uint32_t>(
                ack_timeout_ms, connection_policy::kMCDPSKRobustLowAckTimeoutFloorMs);
        }
        arq_.setAckTimeout(ack_timeout_ms);
        // BUG-MCDPSK-RTO-FULL-WINDOW: the same timeout at every outstanding-frame count, so a
        // resend of one frame waits for one frame's round trip, not a full window's (43.6 s at
        // DBPSK). Entry [window] is the scalar above.
        uint32_t table[selective_repeat_arq_policy::kMaxWindow + 1] = {};
        const size_t win = std::min<size_t>(window_size, selective_repeat_arq_policy::kMaxWindow);
        for (size_t n = 1; n <= win; ++n) {
            uint32_t t = connection_policy::computeMCDPSKAckTimeoutMs(
                timing, n, sack_hold_ms, connection_policy::kCarrierSenseAckRepeatCount);
            if (data_modulation_ == Modulation::DBPSK &&
                config_.mc_dpsk_samples_per_symbol >= 2048) {
                t = std::max<uint32_t>(t, connection_policy::kMCDPSKRobustLowAckTimeoutFloorMs);
            }
            table[n] = t;
        }
        arq_.setAckTimeoutTable(table, win + 1);
        LOG_MODEM(INFO, "Connection: MC-DPSK in-flight timeout n=1..%zu -> %ums..%ums "
                  "(scalar=%ums; identity at n=window %s)",
                  win, table[1], table[win], ack_timeout_ms,
                  table[win] == ack_timeout_ms ? "OK" : "MISMATCH");
        LOG_MODEM(INFO, "Connection: ARQ window=%zu, timeout=%.1fs (data=%ums, ack=%ums x%d), carrier_sense_sack_coalesce=%ums, cw=%d (MC-DPSK %s %s, carriers=%d, sps=%d)",
                  window_size,
                  ack_timeout_ms / 1000.0f,
                  timing.data_ms,
                  timing.ack_ms,
                  connection_policy::kCarrierSenseAckRepeatCount,
                  arq_.getSackDelay(),
                  data_frame_cw_count_,
                  modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_),
                  config_.mc_dpsk_num_carriers,
                  config_.mc_dpsk_samples_per_symbol);
    } else if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        // A burst is 16 codewords in frames of this session's size (narrowOFDMBurstFrames: 2 at
        // the default 8; prepareUnifiedBurstWindow caps each key-down to it), and the selective-
        // repeat window is two bursts (narrowOFDMArqWindowFrames), so a round's holes ride the next
        // burst with new frames. Every coherent narrowband burst pays a chirp anchor, a descriptor
        // and a turnaround (~3.4 s at 500 ms chirps) whatever its length; the burst's codeword count
        // sets how often that fixed cost is paid. The ACK timeout is one burst's
        // (computeNarrowOFDMAckTimeoutMs).
        const size_t kNarrowWindow =
            connection_policy::narrowOFDMArqWindowFrames(data_frame_cw_count_);
        const size_t kNarrowBurst =
            connection_policy::narrowOFDMBurstFrames(data_frame_cw_count_);
        arq_.setWindowSize(kNarrowWindow);
        arq_.setMaxRetries(15);
        arq_.setSackDelay(connection_policy::kCarrierSenseSackCoalesceMs);
        arq_.setSackDelayShort(0);
        arq_.setImmediateOutOfOrderSackEnabled(true);
        arq_.setAckRepeatCount(connection_policy::kCarrierSenseAckRepeatCount);
        arq_.setAckRepeatPeerBurstGuardMs(arq_.getSackDelay());

        const auto timing = connection_policy::narrowOFDMFrameTiming(
            data_modulation_, data_code_rate_, data_frame_cw_count_);
        uint32_t timeout_ms = connection_policy::computeNarrowOFDMAckTimeoutMs(
            data_modulation_, data_code_rate_, data_frame_cw_count_, kNarrowBurst,
            arq_.getSackDelay());
        arq_.setAckTimeout(timeout_ms);

        LOG_MODEM(INFO, "Connection: ARQ window=%zu, timeout=%.2fs (data=%ums, ack=%ums), carrier_sense_sack_coalesce=%ums, ack_repeat=%d, cw=%d (OFDM_NARROW %s %s)",
                  kNarrowWindow, timeout_ms / 1000.0f, timing.data_ms, timing.ack_ms,
                  arq_.getSackDelay(),
                  connection_policy::kCarrierSenseAckRepeatCount,
                  data_frame_cw_count_,
                  modulationToString(data_modulation_), codeRateToString(data_code_rate_));
    } else {
        // Selection-flavored consumers (the connect-SNR pool aggregate) —
        // a lone trough snapshot could deny the window-16 gate for the whole session.
        const float window_snr_db = rateSelectionSnrDb();
        const bool near_awgn_ofdm =
            connection_policy::isNearAwgnOFDM(fading_index_, window_snr_db);
        arq_.setWindowSize(connection_policy::ofdmWindowSizeForChannel(
            data_modulation_, data_code_rate_, fading_index_, window_snr_db));
        // The tone-burst ack carries a 16-bit frame_mask, so cap the in-flight window to 16. An N-frame
        // message then streams as ≤16-frame windows, each fully covered by one tone-burst
        // snapshot — no mask truncation, no spurious resend of frames past the mask. (MC-DPSK
        // 1-5 and OFDM_NARROW 3 are already within it.) The timing math below then sizes
        // timeouts for the capped window.
        if (arq_.getWindowSize() > connection_policy::kToneBurstAckWindowCapFrames) {
            LOG_MODEM(INFO, "Connection: capped ARQ window %zu -> %zu (tone-burst 16-bit mask)",
                      arq_.getWindowSize(),
                      connection_policy::kToneBurstAckWindowCapFrames);
            arq_.setWindowSize(connection_policy::kToneBurstAckWindowCapFrames);
        }
        arq_.setMaxRetries(15);
        arq_.setAckBatchSize(connection_policy::ofdmAckBatchSize(near_awgn_ofdm));

        const auto timing = connection_policy::wideOFDMFrameTiming(
            data_modulation_, data_code_rate_, physical_data_cw,
            physical_data_z);
        const auto control_timing = connection_policy::wideOFDMFrameTiming(
            wideOFDMControlModulationForData(data_modulation_), CodeRate::R1_4);
        const bool adaptive_short_reanchor =
            connection_policy::shouldUseWideOFDMShortReanchor(
                negotiated_mode_, data_modulation_, fading_index_);
        const uint32_t continuation_reanchor_ms =
            adaptive_short_reanchor
                ? connection_policy::wideOFDMShortReanchorChirpDurationMs()
                : 0;
        const uint32_t control_ack_airtime_ms =
            control_timing.ack_ms + continuation_reanchor_ms;
        const uint32_t burst_airtime_ms = connection_policy::wideOFDMBurstAirtimeMs(
            data_modulation_, data_code_rate_, arq_.getWindowSize(),
            physical_data_cw, continuation_reanchor_ms, physical_data_z);
        // The tone-burst group-ack fires ONE prompt ack per received burst; a lost ack is
        // backstopped by the sender's ARQ retransmit (which re-sends the group, and the
        // receiver re-acks). Repeating it would key the receiver down for seconds of
        // redundant acks, deaf to the sender the whole time.
        const int kWideOFDMAckRepeatCount = 1;
        const uint32_t physical_sack_hold_ms = burst_airtime_ms +
            connection_policy::kCarrierSenseSackCoalesceMs;
        const uint64_t sliding_sack_delay_ms =
            static_cast<uint64_t>(timing.data_ms) + timing.ack_ms +
            connection_policy::kCarrierSenseSackCoalesceMs;
        const uint32_t sack_delay_ms = static_cast<uint32_t>(
            std::min<uint64_t>(sliding_sack_delay_ms, UINT32_MAX));
        arq_.setSackDelay(adaptive_short_reanchor ? physical_sack_hold_ms : sack_delay_ms);
        arq_.setSackDelayShort(connection_policy::wideOFDMSackTailDelayMs());
        arq_.setSackDelaySlidesOnData(!adaptive_short_reanchor);
        arq_.setImmediateOutOfOrderSackEnabled(!adaptive_short_reanchor);
        arq_.setAckRepeatCount(kWideOFDMAckRepeatCount);
        arq_.setAckRepeatPeerBurstGuardMs(
            adaptive_short_reanchor ? 0 : arq_.getSackDelay());
        arq_.setAckRepeatDelay(ackRepeatDelayForControlAirtimeMs(control_ack_airtime_ms));

        uint32_t ack_timeout_ms = physical_data_z == 81
            ? connection_policy::unifiedBurstAckTimeoutMs(
                  data_modulation_, data_code_rate_, physical_data_cw,
                  arq_.getWindowSize(), physical_data_z,
                  wideOFDMControlModulationForData(data_modulation_),
                  arq_.getSackDelay(), continuation_reanchor_ms)
            : connection_policy::computeWideOFDMAckTimeoutMs(
                  data_modulation_, data_code_rate_, arq_.getWindowSize(),
                  arq_.getSackDelay(), kWideOFDMAckRepeatCount,
                  physical_data_cw, continuation_reanchor_ms);
        const uint32_t ack_repeat_tail_ms =
            selective_repeat_arq_policy::ackRepeatTailGuardMs(
                control_ack_airtime_ms,
                arq_.getAckRepeatPeerBurstGuardMs(),
                arq_.getAckRepeatDelay(),
                kWideOFDMAckRepeatCount,
                true);
        const uint32_t decode_jitter_margin_ms =
            std::max<uint32_t>(700, timing.data_ms / 2) + 700;
        const uint64_t repeat_covered_timeout_ms =
            static_cast<uint64_t>(burst_airtime_ms) +
            static_cast<uint64_t>(physical_sack_hold_ms) +
            static_cast<uint64_t>(ack_repeat_tail_ms) +
            static_cast<uint64_t>(decode_jitter_margin_ms);
        if (adaptive_short_reanchor) {
            ack_timeout_ms = std::max<uint32_t>(
                ack_timeout_ms,
                static_cast<uint32_t>(
                    std::min<uint64_t>(repeat_covered_timeout_ms, 0xFFFFFFFFull)));
        }
        arq_.setAckTimeout(ack_timeout_ms);

        LOG_MODEM(INFO,
                  "Connection: ARQ window=%zu, timeout=%.2fs (data=%ums, burst=%ums, ack=%ums/control=%ums x%d), max_retries=%d, ack_batch=%u, sack_delay=%ums, sack_slides=%d, physical_sack_hold=%ums, tail_sack=%ums, ack_repeat=%d, ack_repeat_delay=%ums, ack_repeat_guard=%ums, cw=%d, z=%d, continuation_reanchor=%ums (OFDM %s %s)",
                  arq_.getWindowSize(),
                  ack_timeout_ms / 1000.0f,
                  timing.data_ms,
                  burst_airtime_ms,
                  timing.ack_ms,
                  control_ack_airtime_ms,
                  kWideOFDMAckRepeatCount,
                  arq_.getMaxRetries(),
                  arq_.getAckBatchSize(),
                  arq_.getSackDelay(),
                  arq_.getSackDelaySlidesOnData() ? 1 : 0,
                  physical_sack_hold_ms,
                  arq_.getSackDelayShort(),
                  kWideOFDMAckRepeatCount,
                  arq_.getAckRepeatDelay(),
                  arq_.getAckRepeatPeerBurstGuardMs(),
                  physical_data_cw,
                  physical_data_z,
                  continuation_reanchor_ms,
                  modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_));
    }

    configureSoftCombineHARQBounds();
}

void Connection::configureSoftCombineHARQBounds() {
    const size_t max_entries = arq_.getWindowSize() *
        static_cast<size_t>(v2::sanitizeFixedFrameCodewords(
            data_frame_cw_count_));
    soft_combine_harq_.setMaxEntries(max_entries);
}

bool Connection::usesBoundedVariableMCDPSKFrames() const {
    return negotiated_mode_ == WaveformMode::MC_DPSK;
}

LatentRateCandidateGeometry Connection::latentRateCandidateGeometryFor(
    Modulation mod, CodeRate rate, bool force_full_group_start) const {
    LatentRateCandidateGeometry out;
    out.force_full_group_start = force_full_group_start;
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        // A narrowband burst, priced from the same timing its ARQ timeout is built on: every burst
        // carries the chirp anchor and the descriptor, then the window's 4-codeword frames; the
        // round adds the tone ACK, the receiver's SACK hold and the turnaround (the wideband median
        // non-data time plus the hold). A rung switch costs no extra anchor: every burst has one.
        out.force_full_group_start = false;
        out.cw_count = connection_policy::receiverRateCommandCandidateCWCount(
            mod, rate, WaveformMode::OFDM_NARROW, config_.forced_cw_count);
        constexpr int lifting_z = 27;
        const size_t arq_payload = v2::ofdmSessionPayloadCapacity(rate, out.cw_count, lifting_z);
        if (arq_payload <= FileTransferController::FILE_DATA_OVERHEAD) {
            return out;
        }
        const auto timing = connection_policy::narrowOFDMFrameTiming(mod, rate, out.cw_count);
        out.frames_per_cycle = connection_policy::narrowOFDMBurstFrames(out.cw_count);
        out.burst_airtime_ms = connection_policy::kNarrowOFDMFullAnchorExtraMs + timing.ack_ms +
                               timing.data_ms * static_cast<uint32_t>(out.frames_per_cycle);
        constexpr uint32_t kMedianNonDataCycleMs = 1790;
        out.value = {
            static_cast<float>(arq_payload - FileTransferController::FILE_DATA_OVERHEAD),
            static_cast<int>(out.frames_per_cycle),
            static_cast<float>(out.burst_airtime_ms + kMedianNonDataCycleMs +
                               connection_policy::kToneBurstReceiverSackHoldMs) /
                1000.0f,
        };
        out.value.frame_airtime_s = static_cast<float>(timing.data_ms) / 1000.0f;
        return out;
    }
    out.cw_count = connection_policy::receiverRateCommandCandidateCWCount(
        mod, rate, WaveformMode::OFDM_CHIRP, config_.forced_cw_count);
    constexpr int lifting_z = 27;

    const size_t arq_payload = v2::ofdmSessionPayloadCapacity(
        rate, out.cw_count, lifting_z);
    if (arq_payload <= FileTransferController::FILE_DATA_OVERHEAD) {
        return out;
    }
    const size_t candidate_window = connection_policy::ofdmWindowSize(
        mod, rate, /*near_awgn_ofdm=*/false);
    // The sender's clean-ACK streak is private state.  In particular, a receiver
    // may decode the same clean group repeatedly while every ACK is lost, so its
    // local clean-group count is not a lower bound on the sender's count.  Price
    // the guaranteed base ceiling; the sender remains free to exploit its own
    // delivery-proven escalation when it has actually heard enough clean ACKs.
    const uint32_t candidate_ceiling = connection_policy::burstAirtimeCeilingMs(
        mod, rate, /*sender_clean_group_streak=*/0);
    out.frames_per_cycle = connection_policy::wideOFDMBurstFrameBudget(
        mod, rate, out.cw_count, candidate_window, candidate_ceiling,
        /*continuation_reanchor_ms=*/0, lifting_z,
        force_full_group_start
            ? connection_policy::kWideOFDMFullAnchorExtraMs
            : 0u);
    out.burst_airtime_ms = connection_policy::wideOFDMBurstAirtimeMs(
        mod, rate, out.frames_per_cycle, out.cw_count,
        /*continuation_reanchor_ms=*/0, lifting_z);
    if (force_full_group_start && out.frames_per_cycle > 1) {
        out.burst_airtime_ms += connection_policy::kWideOFDMFullAnchorExtraMs;
    }

    constexpr uint32_t kMedianNonDataCycleMs = 1790;
    out.value = {
        static_cast<float>(arq_payload - FileTransferController::FILE_DATA_OVERHEAD),
        static_cast<int>(out.frames_per_cycle),
        static_cast<float>(out.burst_airtime_ms + kMedianNonDataCycleMs) / 1000.0f,
    };
    out.value.frame_airtime_s =
        static_cast<float>(connection_policy::wideOFDMFrameTiming(
                               mod, rate, out.cw_count, lifting_z).data_ms) /
        1000.0f;
    return out;
}

void Connection::appendSilentSingletonDescriptorPad(std::vector<Bytes>& frames) const {
    const bool data_singleton = frames.size() == 1 && [&] {
        const auto header = v2::parseHeader(frames.front());
        return header.valid && !header.is_control;
    }();
    if (!data_singleton) return;
    // Every OFDM burst transport. On 500 Hz (since 2026-12-03, two frames per burst) the lone
    // resend after a lost ACK is common, and its full-anchor frame reached a WARM receiver as a
    // group-start marker: it accumulated for a second member, abandoned the "burst" with no
    // descriptor and no CRC tail, and sent no ACK - three resends unanswered, 60-77 s per stall
    // (GUI, Good 15 dB, the fixed-rung arm).
    const bool after_silence = connection_policy::silentSingletonCarriesDescriptor(
        isOFDMMode(negotiated_mode_) && on_transmit_burst_ != nullptr,
        frames.size(), coherentRungIndexFor(data_modulation_, data_code_rate_),
        rto_rounds_since_peer_ack_,
        /*silence_is_crossing_evidence=*/negotiated_mode_ == WaveformMode::OFDM_CHIRP);
    const bool unconfirmed_rung = connection_policy::unconfirmedRungSingletonCarriesDescriptor(
        isOFDMMode(negotiated_mode_) && on_transmit_burst_ != nullptr, frames.size(),
        rung_switch_unconfirmed_);
    // 500 Hz: EVERY lone data frame. Its receiver is WARM after nearly every group (no structure
    // acquisition: it waits for the next group's light LTS), and a full-anchor singleton read as a
    // group-start marker was abandoned unanswered whether it followed a silent round or a NACK
    // (GUI 2026-12-03, Moderate 15: 70 s on one frame). As a two-frame group it takes the
    // descriptor path. Costs one pad frame per lone round (~1 round in 8 at 15 % FER).
    const bool narrow_singleton =
        negotiated_mode_ == WaveformMode::OFDM_NARROW && on_transmit_burst_ != nullptr;
    if (!after_silence && !unconfirmed_rung && !narrow_singleton) return;
    const int cw = data_frame_cw_count_;
    constexpr int z = 27;
    frames.push_back(v2::makeFixedDataFrame(
        local_call_, v2::kOFDMBurstPadCallsign, v2::kOFDMBurstPadSeq,
        makeOFDMBurstPadPayload(data_code_rate_, cw, /*pad_index=*/0, z),
        data_code_rate_, cw, z).serialize());
    LOG_MODEM(INFO,
              "Connection: singleton %s padded 1 -> 2 frames so a descriptor carries it (%s %s)",
              unconfirmed_rung ? "on an unconfirmed rung switch"
              : after_silence  ? "after a silent round"
                               : "on a 500 Hz link",
              modulationToString(data_modulation_), codeRateToString(data_code_rate_));
}

void Connection::noteRungSwitchBurstEgress(const std::vector<Bytes>& frames) {
    if (!rung_switch_unconfirmed_) return;
    const bool carries_data = std::any_of(frames.begin(), frames.end(), [](const Bytes& f) {
        const auto header = v2::parseHeader(f);
        return header.valid && !header.is_control;
    });
    if (carries_data) rung_switch_burst_sent_ = true;
}

size_t Connection::burstAirtimeBudgetFrames(
    size_t max_frames,
    bool force_full_group_start) const {
    if (max_frames <= 1) {
        return std::max<size_t>(1, max_frames);
    }
    // Soft half-duplex airtime ceiling for ONE key-down. A real 100 W PA derates on
    // long key-downs and the T/R turnaround must catch air, so a single burst can't run
    // arbitrarily long; it also must not outlive its own tone-burst ack window. SOFT:
    // we just want "not ~10 s straight" — a burst that lands a touch over the nominal
    // 6 s (e.g. one more frame at ~6.8 s) is fine. This is the ONLY fixed number — the
    // frame count is DERIVED from the live per-frame airtime below, so it adapts across
    // modulation (bits/carrier), code rate (pilot spacing — N=648 coded bits is
    // rate-invariant, only pilots move), cw count, and fading (re-anchor) by construction.
    //
    // GROUP SIZE is this airtime ceiling for ONE key-down; the frame count is DERIVED from the
    // live per-frame airtime above. Default 8600 ms = a 5-frame group at the nominal z=27
    // QPSK-R2/3-cw8 rung (1392 ms/frame + 1200 ms dual-chirp anchor: 5 frames = 8560 ms <= 8600;
    // a 6th would be 10052 ms). Groups 5 and 6 tie on goodput on ITU Good@16 (within run-to-run
    // noise), so the smaller group wins on NON-speed grounds: shorter 8.6 s key-down (easier on a
    // real PA than group 6's ~10 s), fewer frames lost per fade, and well below the 16-bit SACK
    // frame_mask ceiling (thin-frame cw5 bursts can fill the budget — a cw8 burst stays
    // airtime-bound at 5 frames regardless). A 3-frame group would re-pay the 1.2 s anchor +
    // turnaround every 3 frames. Env-overridable for sweeps (ULTRA_MAX_BURST_AIRTIME_MS).
    // GROUP-SIZE LEVER (docs/GROUP_SIZE_LEVER_2026_07_07.md §2.3):
    // STREAK-GATED ceiling escalation. After 2 consecutive CLEAN groups at the
    // current rung (full retire, no holes — burst_clean_group_streak_), the
    // ceiling rises to 11,500 ms → N=8 at the duration-normalized rungs
    // (1200 + 8×1272 = 11,376 ≤ 11,500 < 12,648 for the 9th). Economics
    // (measured constants): cycle efficiency 64.7 % → 74.6 %, fade-taxed
    // ≈ +11.6 %; N=8 never loses across the observed 5-20 % group-loss range.
    // Any crater / holey round resets to the 8,600 base — rough epochs (knee
    // ≈ N 6.7) keep short key-downs. Duty: 11.10 s key-down ≈ 77 % inside the
    // deliberate [5000,12000] PA clamp; the ~2 s turnaround stays the cooling
    // gap. Same evidence doctrine as the predictive climb: prove it, then
    // spend it.
    // RUNG GATE: the streak alone over-escalates at
    // Moderate — clean pairs happen between fades there, and 11 s key-downs
    // then eat the next fade. The ACTIVE RUNG
    // is the receiver's measured channel verdict (authority-commanded, anchor
    // columns encode fading class): Moderate-class operation lives at QPSK
    // rungs by construction, so requiring a dense rung (>= QAM8 R2/3) makes
    // long key-downs reachable exactly when the receiver's own measurement
    // rates the channel calm — no new estimator, no new threshold.
    // A forced/operator-pinned dense profile is not evidence that the channel
    // earned a longer key-down.  Only an adaptive, delivery-proven link may spend
    // the two-clean-group escalation; a pin stays at the base ceiling.
    const int trusted_clean_streak =
        rateAdaptationActive() ? burst_clean_group_streak_ : 0;
    const uint32_t ceiling_ms = connection_policy::burstAirtimeCeilingMs(
        data_modulation_, data_code_rate_, trusted_clean_streak);
    const uint32_t reanchor_ms =
        connection_policy::shouldUseWideOFDMShortReanchor(
            negotiated_mode_, data_modulation_, fading_index_)
            ? connection_policy::wideOFDMShortReanchorChirpDurationMs()
            : 0;
    return connection_policy::wideOFDMBurstFrameBudget(
        data_modulation_, data_code_rate_, data_frame_cw_count_, max_frames,
        ceiling_ms, reanchor_ms, /*lifting_z=*/27,
        force_full_group_start
            ? connection_policy::kWideOFDMFullAnchorExtraMs
            : 0u);
}

uint32_t Connection::unifiedBurstAckTimeoutMs(size_t burst_frames) const {
    const uint32_t reanchor_ms =
        connection_policy::shouldUseWideOFDMShortReanchor(
            negotiated_mode_, data_modulation_, fading_index_)
            ? connection_policy::wideOFDMShortReanchorChirpDurationMs()
            : 0;
    // DATA and control frames are both short LDPC (z=27).
    constexpr int data_z = 27;
    // Single source of truth (testable across the whole mod/rate/cw/z matrix):
    // connection_policy::unifiedBurstAckTimeoutMs. It budgets burst airtime + the receiver's
    // SACK-coalesce holdoff (omit it and the sender times out before the receiver's held ACK)
    // + decode jitter + ack-return + turnaround + the
    // reliability full-anchor reserve. arq_.getSackDelay() is only a FLOOR here — the free function
    // takes max(it, the mod/rate-modeled wideOFDMSackDelayMs), and that model floor is what
    // guarantees coverage of the receiver's full physical hold (the sender's own configured value is
    // its shorter sliding delay, not necessarily the peer's full-burst coalesce hold).
    return connection_policy::unifiedBurstAckTimeoutMs(
        data_modulation_, data_code_rate_, data_frame_cw_count_, burst_frames, data_z,
        wideOFDMControlModulationForData(data_modulation_), arq_.getSackDelay(), reanchor_ms);
}

size_t Connection::prepareUnifiedBurstWindow(bool repair_turn) {
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        // One burst's codewords (narrowOFDMBurstFrames); the window holds two bursts' worth.
        return connection_policy::narrowOFDMBurstFrames(data_frame_cw_count_);
    }
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        return std::numeric_limits<size_t>::max();  // other waveforms: fill the whole window
    }
    // Logical submission keeps the conservative mode-wide slot timeout. The physical
    // egress commits an exact deadline only to frames that really go on air.
    return burstAirtimeBudgetFrames(
        arq_.getWindowSize(), repair_turn || desc_switch_full_anchor_pending_);
}

uint32_t Connection::finalizeUnifiedBurstWindow(
    const std::vector<Bytes>& transmitted_frames,
    uint32_t queue_delay_ms,
    bool force_full_group_start) {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP || transmitted_frames.empty()) {
        return 0;
    }

    const size_t physical_frame_count = transmitted_frames.size();
    const auto timing = physicalDataRoundTiming(
        transmitted_frames, force_full_group_start);
    const uint64_t timeout_with_queue =
        static_cast<uint64_t>(timing.ack_timeout_ms) + queue_delay_ms;
    const uint32_t timeout_ms = static_cast<uint32_t>(
        std::min<uint64_t>(timeout_with_queue, UINT32_MAX));
    const size_t rearmed =
        arq_.rearmTransmittedDataFrames(transmitted_frames, timeout_ms);
    LOG_MODEM(INFO,
              "Connection: Finalized DATA round: physical=%zu, ARQ=%zu, "
              "cw_total=%u, cw_max=%u, variable=%zu, waveform=%ums, keyed=%ums, "
              "queue=%ums, timeout=%ums",
              physical_frame_count, rearmed, timing.total_codewords,
              static_cast<unsigned>(timing.max_codewords), timing.variable_frames,
              timing.waveform_airtime_ms, timing.airtime_ms, queue_delay_ms,
              timeout_ms);
    return timeout_ms;
}

void Connection::armToneBurstAckListenWindow(uint32_t explicit_timeout_ms) {
    if (!(on_arm_tone_burst_ack_monitor_)) {
        return;
    }
    // Listen for the ack as long as we'd wait before resending — the ARQ ack timeout is
    // burst-aware (it covers the burst airtime + decode jitter + ack return), so the
    // monitor can never expire mid-round-trip. Floor at the interactive value for short
    // MC-DPSK/interactive sends. Each physical DATA round replaces the prior round's
    // deadline and the monitor auto-disarms the instant an ACK decodes.
    uint32_t window_ms = kInteractiveToneAckWindowMs;
    if (isOFDMMode(negotiated_mode_) ||
        negotiated_mode_ == WaveformMode::MC_DPSK) {
        const uint32_t timeout_ms = explicit_timeout_ms > 0
            ? explicit_timeout_ms
            : arq_.getAckTimeout();
        window_ms = std::max(window_ms, timeout_ms);
    }
    tone_ack_armed_span_.store(arq_.txOutstanding(), std::memory_order_relaxed);
    on_arm_tone_burst_ack_monitor_(window_ms);
}

void Connection::flushBurstBuffer(bool retransmission_required) {
    if (disconnect_teardown_active_) {
        burst_tx_buffer_.clear();
        return;
    }
    if (deferred_arq_failure_abort_) {
        LOG_MODEM(WARN,
                  "Connection: Discarding buffered DATA after terminal ARQ failure");
        burst_tx_buffer_.clear();
        return;
    }
    if (burst_tx_buffer_.empty()) return;

    const size_t real_frame_count = burst_tx_buffer_.size();
    const bool final_file_tail =
        file_transfer_.getState() == FileTransferState::SENDING &&
        isFinalDataFrame(burst_tx_buffer_.back());
    if (!final_file_tail &&
        shouldPadPartialOFDMBurst(negotiated_mode_,
                                  data_modulation_,
                                  data_code_rate_,
                                  fading_index_,
                                  measured_snr_db_,
                                  file_transfer_.getState(),
                                  real_frame_count)) {
        const size_t remainder =
            real_frame_count % connection_policy::kBurstGroupFrames;
        const size_t pad_count =
            connection_policy::kBurstGroupFrames - remainder;
        const int pad_cw = data_frame_cw_count_;
        constexpr int pad_z = 27;
        for (size_t i = 0; i < pad_count; ++i) {
            auto pad_frame = v2::makeFixedDataFrame(
                local_call_,
                v2::kOFDMBurstPadCallsign,
                static_cast<uint16_t>(v2::kOFDMBurstPadSeq - i),
                makeOFDMBurstPadPayload(data_code_rate_, pad_cw, i, pad_z),
                data_code_rate_,
                pad_cw,
                pad_z).serialize();
            burst_tx_buffer_.push_back(pad_frame);
        }
        LOG_MODEM(INFO,
                  "Connection: Padded OFDM burst %zu -> %zu frames for burst interleaver",
                  real_frame_count,
                  burst_tx_buffer_.size());
    }

    appendSilentSingletonDescriptorPad(burst_tx_buffer_);
    noteRungSwitchBurstEgress(burst_tx_buffer_);

    // This is the first point where the physical round geometry is exact: optional
    // interleave padding has been appended, and nothing else below changes the frame
    // count. Re-time only the matching live ARQ slots and arm once before handing the
    // group to a transport callback (which is allowed to synchronously loop back ACKs).
    const bool expects_data_ack = std::any_of(
        burst_tx_buffer_.begin(), burst_tx_buffer_.end(), [](const Bytes& frame) {
            const auto header = v2::parseHeader(frame);
            return header.valid && !header.is_control;
        });
    const bool descriptor_bearing_burst =
        burst_tx_buffer_.size() > 1 && on_transmit_burst_;
    // Structure acquisition (ULTRA_BURST_ACQ=structure): an ACK-revealed repair or a
    // descriptor-committed rung switch no longer needs a chirp — the receiver ACKed (so it is
    // acquiring), and the descriptor is the same control-profile template on every rung. Only
    // the RTO path (transmitFrameBatch: no ACK evidence at all) keeps the full chirp.
    const bool structure_acq = sync::structureAcquisitionEnabled();
    // A 500 Hz rate switch keeps its chirp+LTS anchor under structure acquisition
    // (rateSwitchCarriesAnchor, BUG-NARROW-SWITCH-GROUP-COLD-MISS).
    const bool desc_switch_anchor =
        descriptor_bearing_burst && desc_switch_full_anchor_pending_ &&
        rateSwitchCarriesAnchor(coherentRungIndexFor(data_modulation_, data_code_rate_));
    const bool force_full_group_start =
        descriptor_bearing_burst &&
        ((!structure_acq && retransmission_required) || desc_switch_anchor);
    const uint8_t anchor_reason =
        (descriptor_bearing_burst && !structure_acq && retransmission_required)
            ? kAnchorReasonResend
            : (desc_switch_anchor ? kAnchorReasonModeSwitch : kAnchorReasonNone);
    const uint32_t queue_delay_ms = noteDataBurstKeydown(
        burst_tx_buffer_, force_full_group_start);
    const uint32_t round_timeout_ms = finalizeUnifiedBurstWindow(
        burst_tx_buffer_, queue_delay_ms, force_full_group_start);

    if (expects_data_ack) {
        // Wide OFDM supplies its exact serialized-round deadline.  Narrow OFDM and
        // MC-DPSK deliberately return zero and retain their waveform-specific scalar
        // ARQ/monitor timeout.  Buffering suppresses the per-frame arm in the ARQ
        // transmit callback, so arm exactly once here for every physical group.
        armToneBurstAckListenWindow(round_timeout_ms);
    }

    // Detach the committed physical round before entering a host callback. A test
    // transport may synchronously return an ACK, and that ACK is allowed to build the
    // next burst recursively; keeping the outer round in the shared member would let
    // the nested refill clear/overwrite it (or let the outer cleanup erase the refill).
    std::vector<Bytes> committed_frames;
    committed_frames.swap(burst_tx_buffer_);

    if (committed_frames.size() == 1 && on_transmit_) {
        // Single frame, no burst needed. NOTE: desc_switch_full_anchor_pending_ is
        // deliberately NOT consumed here — a single-frame send carries no BURST_HEADER
        // descriptor (encodeBurstLight:476-489), so the one-shot stays armed for the
        // next descriptor-bearing (multi-frame) burst.
        //
        // This one frame IS the whole physical turn, so it carries the CRC-protected
        // PHYSICAL_BURST_END marker (on a private wire copy; the ARQ's logical frame stays
        // byte-stable) — the receiver then ACKs it as a completed turn instead of holding
        // the ACK on decoder evidence until it is dropped (MC-DPSK: BUG-MCDPSK-ACK-DROPPED;
        // OFDM: BUG-OFDM-SINGLETON-UNMARKED).
        on_transmit_(physicalTurnEndWireCopy(committed_frames[0]));
    } else if (on_transmit_burst_) {
        LOG_MODEM(INFO, "Connection: Flushing burst of %zu frames", committed_frames.size());
        // DESC-SWITCH §5.1 step 2: the first burst group after a descriptor-committed
        // mode switch carries the full chirp+LTS anchor (one-shot; the §2.6-arm-3
        // geometry-change mitigation). The anchor reason stays bound to this physical
        // request through the frontend and resets the encoder's anchor-skip clean streak
        // at encode time (warm_descriptor=false path).
        desc_switch_full_anchor_pending_ = false;
        // An ACK-revealed hole is just as much negative delivery evidence as an
        // RTO.  The receiver already closed the failed group and deliberately
        // overrides that descriptor's stale NEXT_LIGHT bit.  Mark this refill as
        // a resend so both the descriptor and group start carry a full anchor and
        // the encoder's delivery-earned skip streak is recooled.  A resend takes
        // precedence over the weaker mode-switch reason when both coincide.
        // The descriptor names this end's window anchor (INV-DESC-WINDOW-001).
        uint8_t wire_anchor = anchor_reason;
        if (negotiated_mode_ == WaveformMode::OFDM_NARROW &&
            anchor_reason == kAnchorReasonNone && peer_reports_steady_) {
            wire_anchor = static_cast<uint8_t>(wire_anchor | kAnchorFlagSteadyDelivery);
        }
        on_transmit_burst_(committed_frames, burstWindowAnchorWord(), wire_anchor);
    } else if (on_transmit_) {
        // Fallback: send individually
        for (const auto& frame : committed_frames) {
            on_transmit_(frame);
        }
    }
}

void Connection::handleArqTimeoutBatch(const std::vector<Bytes>& frame_data_list) {
    if (disconnect_teardown_active_ || frame_data_list.empty()) return;
    if (!arq_tick_in_progress_) {
        transmitFrameBatch(frame_data_list);
        return;
    }

    // One ARQ tick produces at most one timeout batch. Account the missing ACK now so
    // the tick's escapes can consume this very round, but delay every irreversible
    // physical side effect (play-head, timeout commit, monitor arm, encoder queue).
    noteArqRoundOutcome(0, "rto");
    staged_timeout_batch_ = frame_data_list;
    staged_timeout_mod_ = data_modulation_;
    staged_timeout_rate_ = data_code_rate_;
    staged_timeout_cw_ = data_frame_cw_count_;
    if (tx_latent_startup_probe_active_ && tx_latent_startup_probe_airborne_ &&
        coherentRungIndexFor(data_modulation_, data_code_rate_) == kRungIdxQpskR23) {
        // Do not commit this higher-rung retransmission. The post-ARQ-tick handler
        // starts a robust synchronized rollback; the normal staged-batch flush then
        // cancels/suspends these old-geometry intents under mode_change_pending_.
        tx_latent_startup_probe_timeout_rollback_pending_ = true;
    }
    LOG_MODEM(DEBUG,
              "Connection: Staged ARQ timeout batch of %zu frame(s) pending escape check",
              staged_timeout_batch_.size());
}

void Connection::handleLatentStartupProbeTimeoutRollback() {
    if (!tx_latent_startup_probe_timeout_rollback_pending_) return;

    tx_latent_startup_probe_timeout_rollback_pending_ = false;
    const uint8_t base = tx_latent_startup_probe_base_rung_;
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }
    if (mode_change_pending_) {
        // Never erase the probe identity and silently return here. The peer may have
        // applied either this target descriptor or the unrelated pending control; there
        // is no safe way to overwrite/queue a second MODE_CHANGE while preserving order.
        // Disconnect leaves the staged target timeout obsolete and prevents any refill.
        LOG_MODEM(ERROR,
                  "Connection: LATENT startup-probe RTO collided with pending "
                  "MODE_CHANGE; refusing ambiguous geometry and disconnecting");
        disconnect();
        return;
    }
    if (base == kRungIdxNone || base >= kRungIdxCount) {
        LOG_MODEM(ERROR,
                  "Connection: LATENT startup-probe RTO has no valid base rung; "
                  "disconnecting instead of retransmitting target DATA");
        disconnect();
        return;
    }
    const CoherentPick rollback = coherentRungFromIndex(base);
    if (rollback.mod == data_modulation_ && rollback.rate == data_code_rate_) {
        tx_latent_startup_probe_active_ = false;
        tx_latent_startup_probe_airborne_ = false;
        tx_latent_startup_probe_base_rung_ = kRungIdxNone;
        return;
    }

    LOG_MODEM(WARN,
              "Connection: LATENT startup probe ACK timeout — suppressing target "
              "retransmit and synchronizing rollback to idx %u",
              base);
    // ACK silence does not prove whether the receiver adopted the target descriptor.
    // Always use the robust control-plane handshake, even when move-epoch is enabled.
    requestModeChange(rollback.mod, rollback.rate, wireSnrDb(),
                      v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT);
    if (!mode_change_pending_ ||
        pending_reason_ != v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT) {
        LOG_MODEM(ERROR,
                  "Connection: LATENT startup-probe rollback could not be armed; "
                  "disconnecting before target DATA can refill");
        disconnect();
        return;
    }
    // The synchronized rollback now owns egress and its special retry-exhaustion path
    // disconnects instead of resuming target intents. It is safe to disarm the physical
    // probe interceptor only after that ownership is established.
    tx_latent_startup_probe_active_ = false;
    tx_latent_startup_probe_airborne_ = false;
    tx_latent_startup_probe_base_rung_ = kRungIdxNone;
}

void Connection::flushStagedArqTimeoutBatch() {
    if (staged_timeout_batch_.empty()) return;

    const bool obsolete =
        state_ != ConnectionState::CONNECTED || deferred_arq_failure_abort_ ||
        mode_change_pending_ || data_modulation_ != staged_timeout_mod_ ||
        data_code_rate_ != staged_timeout_rate_ ||
        data_frame_cw_count_ != staged_timeout_cw_;
    if (obsolete) {
        std::vector<Bytes> canceled;
        canceled.swap(staged_timeout_batch_);
        // A legacy synchronized MODE_CHANGE keeps the old ARQ identities live while
        // control-plane agreement is pending. Suspend exactly these expired intents so
        // repeated ticks cannot burn retries or launch DATA under the control exchange.
        // Successful regrid invalidates them by exact identity; give-up resumes them.
        const bool suspend_for_mode_change =
            state_ == ConnectionState::CONNECTED && mode_change_pending_ &&
            !deferred_arq_failure_abort_;
        const size_t matched = arq_.cancelDeferredTimeoutRetransmits(
            canceled, suspend_for_mode_change);
        LOG_MODEM(WARN,
                  "Connection: Discarding staged old-geometry timeout batch (%zu frame(s)); "
                  "matched=%zu suspended=%d; mode/escape boundary owns next egress",
                  canceled.size(), matched, suspend_for_mode_change ? 1 : 0);
        return;
    }

    std::vector<Bytes> intents;
    intents.swap(staged_timeout_batch_);
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP ||
        negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        const size_t repair_cap =
            negotiated_mode_ == WaveformMode::OFDM_NARROW
                ? connection_policy::narrowOFDMBurstFrames(data_frame_cw_count_)
                : burstAirtimeBudgetFrames(arq_.getWindowSize(),
                                           /*force_full_group_start=*/true);
        if (intents.size() > repair_cap) {
            LOG_MODEM(INFO,
                      "Connection: Capping full-anchor timeout repair %zu -> %zu "
                      "frame(s) to the physical burst ceiling",
                      intents.size(), repair_cap);
            // Omitted expired intents remain live without spending retry budget.
            // finalizeUnifiedBurstWindow() suspends them behind this stop-and-wait
            // physical round; ACK-driven refill emits them on the next turn.
            intents.resize(repair_cap);
        }
    }
    auto committed = arq_.commitDeferredTimeoutRetransmits(intents);
    if (committed.terminal_failure) {
        // The terminal callback is deliberately deferred to this post-escape commit
        // boundary. Drain it NOW; the earlier post-tick drain ran before commit and
        // therefore could not observe it.
        drainDeferredArqFailureAbort();
        return;
    }
    if (!committed.frames.empty()) {
        transmitFrameBatch(committed.frames, /*account_rto_round=*/false);
    }
}

// The frame that ends a physical turn carries the CRC-protected PHYSICAL_BURST_END marker, on a
// private wire copy (the ARQ's logical frame stays byte-stable), so the receiver ACKs it as a
// completed turn instead of holding the ACK on decoder evidence. Bursts get it from the encoder
// (shouldStampPhysicalBurstEnd); single frames from here, on every path.
// MC-DPSK: BUG-MCDPSK-ACK-DROPPED. OFDM (BUG-OFDM-SINGLETON-UNMARKED): frame-structure
// acquisition finds every frame (an accepted anchor does not prove a standalone frame), so an
// unmarked single frame makes the receiver hold its ACK to the descriptorless air ceiling
// (~11 s) - past the sender's whole ACK window.
Bytes Connection::physicalTurnEndWireCopy(const Bytes& frame) const {
    if (negotiated_mode_ != WaveformMode::MC_DPSK && !isOFDMMode(negotiated_mode_)) {
        return frame;
    }
    auto parsed = v2::DataFrame::deserialize(frame);
    if (!parsed || !v2::isDataFrame(parsed->type) ||
        parsed->type == v2::FrameType::DATA_REPAIR) {
        return frame;
    }
    parsed->flags = static_cast<uint8_t>(parsed->flags | v2::Flags::PHYSICAL_BURST_END);
    return parsed->serialize();
}

void Connection::transmitFrameBatch(const std::vector<Bytes>& frame_data_list,
                                    bool account_rto_round) {
    if (disconnect_teardown_active_ || frame_data_list.empty()) {
        return;
    }
    if (deferred_arq_failure_abort_) {
        // ARQ tick may assemble a timeout batch after one slot in that same scan
        // terminal-fails. The failure callback already owns the logical outcome;
        // never key residual retries before the post-tick abort drains the window.
        LOG_MODEM(WARN,
                  "Connection: Suppressing timeout batch after terminal ARQ failure");
        return;
    }

    std::vector<Bytes> physical_frames = frame_data_list;
    // Lost-ACK/RTO egress is never eligible for the descriptor-only shortcut,
    // even if a delayed progress-bearing ACK arrives while this full repair is live.

    // §RETX-PACING §1.1: this callback fires ONLY as the ARQ slot-RTO batch (arq_.tick →
    // transmitDataBatch), and an RTO round is zero-progress BY DEFINITION — a timeout IS
    // the absence of an ack. Account the round BEFORE stamping this resend's own key-down
    // end time (the elapsed-listening subtraction must reference the PREVIOUS burst). The
    // collapse escape itself is polled from the CONNECTED tick, never fired from inside
    // this ARQ transmit callback.
    if (account_rto_round) {
        noteArqRoundOutcome(0, "rto");
    }
    // After the accounting: this resend is itself the answer to a silent round.
    appendSilentSingletonDescriptorPad(physical_frames);
    noteRungSwitchBurstEgress(physical_frames);
    const bool burst_capable_mode =
        isOFDMMode(negotiated_mode_) || negotiated_mode_ == WaveformMode::MC_DPSK;
    const bool force_full_group_start =
        physical_frames.size() > 1 && on_transmit_burst_ && burst_capable_mode;
    const uint32_t queue_delay_ms = noteDataBurstKeydown(
        physical_frames, force_full_group_start);

    // A timeout batch is a new physical round and may contain only a subset of the
    // still-open window. Commit the exact n-frame deadline to those identities only;
    // unsent holes retain their previous countdown.
    const uint32_t round_timeout_ms = finalizeUnifiedBurstWindow(
        physical_frames, queue_delay_ms, force_full_group_start);
    const bool expects_data_ack = std::any_of(
        physical_frames.begin(), physical_frames.end(), [](const Bytes& frame) {
            const auto header = v2::parseHeader(frame);
            return header.valid && !header.is_control;
        });
    if (expects_data_ack) {
        armToneBurstAckListenWindow(round_timeout_ms);
    }

    if (physical_frames.size() == 1 || !on_transmit_burst_ || !burst_capable_mode) {
        // The last frame ends the physical turn: an MC-DPSK resend of one frame without the
        // marker leaves the receiver waiting for a continuation, with no ACK, until the next RTO;
        // an OFDM one has its ACK held to the descriptorless air ceiling (BUG-OFDM-SINGLETON-UNMARKED).
        for (size_t i = 0; i < physical_frames.size(); ++i) {
            transmitFrame(i + 1 == physical_frames.size()
                              ? physicalTurnEndWireCopy(physical_frames[i])
                              : physical_frames[i]);
        }
        return;
    }

    // A timed-out burst is resent as a WHOLE RE-INTERLEAVED BURST on one anchor —
    // NOT as N standalone full-anchor frames (the old SR-ARQ "standalone repair
    // anchors" path, §14.20 throw). Standalone repair frames threw away the
    // cross-frame burst interleaving (so the resend had no fade diversity and was
    // just as likely to fail on the next fade) AND paid N chirp anchors instead of
    // one — the dominant goodput sink on Good fading. encodeBurstLight re-interleaves
    // the group, so the resend gets fresh fade diversity at ~1/N the preamble cost.
    //
    // RESEND USES A FULL CHIRP+LTS ANCHOR (force_full_preamble=true), not warm light-LTS.
    // A timeout almost always means the receiver MISSED the group's light-LTS acquisition at
    // the warm-handoff boundary — it never completed the group, so it never acked. On that
    // miss the RX side ALREADY arms expect_full_anchor=1 ("waiting for a full chirp on the
    // resend", §16.4 escalation). Resending with light-LTS again just re-misses the same
    // preamble; a full chirp re-acquires deterministically. Costs ~1.4 s extra airtime ONLY
    // on resends (rare) — first-attempt groups keep warm light-LTS (+goodput). Restores the
    // pre-unification reliability coupling the merge dropped when it hardcoded this to false.
    LOG_MODEM(INFO, "Connection: Resending ARQ timeout-repair as re-interleaved burst of %zu frames (full anchor)",
              physical_frames.size());
    on_transmit_burst_(physical_frames, burstWindowAnchorWord(),
                       /*anchor_reason=*/kAnchorReasonResend);  // full chirp re-anchor +
                                                              // recool the skip streak
}

} // namespace protocol
} // namespace ultra
