// Connection state machine - core logic
// Frame handlers are in connection_handlers.cpp
// Split by topic: connection_session.cpp, connection_data.cpp, connection_rate.cpp,
// connection_arq.cpp, connection_follow.cpp

#include "connection.hpp"
#include "link_control_plan.hpp"
#include "connection_policy.hpp"
#include "waveform_selection.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <cctype>
#include "connection_internal.hpp"

namespace ultra {
namespace protocol {

namespace {
bool isNormalArqAckFrame(const Bytes& frame_data) {
    if (frame_data.size() < v2::ControlFrame::SIZE ||
        static_cast<v2::FrameType>(frame_data[2]) != v2::FrameType::ACK) {
        return false;
    }

    return !v2::isDisconnectTeardownFrame(frame_data);
}

bool expectsFullOFDMAnchorAfterTx(const Bytes& frame_data) {
    if (v2::isDisconnectTeardownFrame(frame_data)) {
        // Teardown is a cold, control-only half-duplex transaction.  Both the
        // request and every sentinel ACK are full-anchored, so explicitly arm
        // the matching acquisition contract instead of inheriting whatever
        // expectation happened to survive the final DATA turn.
        return true;
    }
    if (isNormalArqAckFrame(frame_data)) {
        return true;
    }
    if (frame_data.size() < v2::ControlFrame::SIZE) {
        return false;
    }

    const auto type = static_cast<v2::FrameType>(frame_data[2]);
    return type == v2::FrameType::TURNOVER ||
           type == v2::FrameType::TURN_REQUEST ||
           type == v2::FrameType::FILE_CANCEL;
}

}

const char* connectionStateToString(ConnectionState state) {
    switch (state) {
        case ConnectionState::DISCONNECTED:  return "DISCONNECTED";
        case ConnectionState::PROBING:       return "PROBING";
        case ConnectionState::CONNECTING:    return "CONNECTING";
        case ConnectionState::CONNECTED:     return "CONNECTED";
        case ConnectionState::DISCONNECTING: return "DISCONNECTING";
        default: return "UNKNOWN";
    }
}

// =============================================================================
// CONSTRUCTOR
// =============================================================================

Connection::Connection(const ConnectionConfig& config)
    : config_(config)
    , arq_(config.arq)
{
    data_frame_cw_count_ = v2::sanitizeFixedFrameCodewords(config_.fixed_frame_codewords);
    config_.fixed_frame_codewords = data_frame_cw_count_;
    arq_.setFixedFrameCodewords(data_frame_cw_count_);
    // Gate/test hook: a shorter station-ID interval, so a short transfer exercises the mid-session
    // ID (setStationIdIntervalMs never lets it exceed kStationIdIntervalMs).
    if (const char* env = std::getenv("ULTRA_STATION_ID_INTERVAL_MS")) {
        setStationIdIntervalMs(static_cast<uint32_t>(std::strtoul(env, nullptr, 10)));
    }

    // Burst transport is THE OFDM-wideband file path, unconditionally. Burst is itself
    // selective-repeat (the tone-burst ACK carries the 16-bit SACK frame_mask).
    // SelectiveRepeatARQ (`arq_`) still serves MC-DPSK/narrow/control; this is NOT
    // "remove SR-ARQ".


    // Wire up ARQ callbacks
    arq_.setTransmitCallback([this](const Bytes& data) {
        if (disconnect_teardown_active_) {
            LOG_MODEM(DEBUG,
                      "Connection: Suppressing ARQ egress during disconnect teardown");
            return;
        }
        const auto header = v2::parseHeader(data);
        const bool expects_data_ack = header.valid && !header.is_control;
        if (deferred_arq_failure_abort_ && expects_data_ack) {
            LOG_MODEM(WARN,
                      "Connection: Dropping DATA egress requested after terminal ARQ failure");
            return;
        }
        // A buffered physical group is committed and armed once at flush.  This covers
        // wide/narrow OFDM and MC-DPSK; restricting it to OFDM made MC arm once per
        // logical frame and then again for the same key-down at flush.
        const bool unified_group_is_buffering =
            burst_mode_active_ && static_cast<bool>(on_transmit_burst_);
        uint32_t explicit_timeout_ms = 0;
        if (!unified_group_is_buffering && expects_data_ack) {
            // A descriptor-less singleton cannot carry exact group k/M provenance
            // for the descriptor-only repair experiment.
            const uint32_t queue_delay_ms = noteDataBurstKeydown({data});
            explicit_timeout_ms =
                finalizeUnifiedBurstWindow({data}, queue_delay_ms);
            // Arm before handing the frame to the host: transport callbacks are allowed to
            // synchronously loop an ACK back into the protocol. The modeled timeout already
            // includes the small encode/queue latency.
            armToneBurstAckListenWindow(explicit_timeout_ms);
        }
        // A payload that fits one frame is the whole physical turn (startPayloadNow submits it
        // alone and the turn gate holds the next payload until it is ACKed), so it carries the
        // CRC-protected PHYSICAL_BURST_END marker like every other singleton egress
        // (BUG-OFDM-SINGLETON-UNMARKED). Unmarked, the receiver cannot prove the turn is over
        // and holds its ACK to the ~11 s air ceiling, past the sender's ACK window (8.75 s for
        // a QPSK R1/2 singleton), so every short message or TNC block would cost a resend
        // (BUG-SINGLE-FRAME-MESSAGE-UNMARKED). Only that submission: frames
        // the ARQ emits back to back without burst buffering are not each a turn end.
        transmitFrame((single_frame_payload_submit_ && !unified_group_is_buffering &&
                       expects_data_ack)
                          ? physicalTurnEndWireCopy(data)
                          : data);
        // A buffered group is finalized once, after its exact frame+padding count is
        // known. A standalone new send/NACK resend/RTO resend is finalized above and
        // armed once at the transport handoff boundary; control frames expect no DATA ACK.
    });

    arq_.setDataReceivedCallback([this](const Bytes& data) {
        handleDataPayload(data, arq_.lastRxHadMoreData(), arq_.lastRxFrameType(),
                          arq_.lastRxFlags());
    });

    arq_.setReceiveWindowAdvancedCallback([this](uint16_t base_seq, size_t window_size) {
        soft_combine_harq_.retainOnlySeqWindow(base_seq, window_size);
    });
    arq_.setTxFrameSubmittedCallback([this](uint16_t seq) {
        handleArqFrameSubmitted(seq);
        // ACK-monitor arming belongs to the physical egress callbacks above/below, not
        // logical submission: only egress knows the exact group size and queue edge.
    });
    arq_.setTxBaseAdvancedCallback([this](uint16_t base_seq) {
        handleArqTxBaseAdvanced(base_seq);
    });
    arq_.setTxFrameFailedCallback([this](uint16_t seq) {
        handleArqFrameFailed(seq);
    });
    arq_.setTurnRequestCallback([this]() {
        return noteTurnRequestOnAckIfNeeded();
    });
    // A rate/CW-change abort re-sends SACKed FILE ranges too (a SACK mark can be
    // era-corrupted); the receiver dedups them by offset.
    // COMPLETION GATE: the ARQ is the completion ground truth.
    file_transfer_.setCompletionGate(
        [this]() { return arq_.getTxInFlightBytes() == 0; });
    file_transfer_.setSentCallback(
        [this](bool success, const std::string& error) {
            ladderTelemetryFinish(success);
            if (on_file_sent_) {
                on_file_sent_(success, error);
            }
        });

    // The ARQ's SACK goes out as a tone-burst ACK (low-6 base_seq + the RX bitmap
    // truncated to the 16-bit wire mask) instead of a SACK control frame; the sender arms
    // its monitor (above) and consumes it in onToneBurstAck().
    arq_.setEmitToneBurstSackCallback(
        [this](uint16_t base_seq, uint32_t bitmap, bool has_final,
               uint8_t move_epoch) {
            if (disconnect_teardown_active_ || !on_transmit_tone_burst_ack_) {
                return;
            }
            // The startup UP command is valid only on the synchronous ACK of a
            // wire-proven completed group.  Any delayed/keepalive/timer SACK has no
            // outcome provenance and must fail closed before its bits are serialized.
            // This single stamp-site invariant also covers marker abandonment paths
            // that intentionally produce no immediate group callback.
            if (latent_startup_probe_waiting_ &&
                !tone_ack_group_complete_context_) {
                failClosedLatentStartupProbeUnknown(
                    "asynchronous tone-SACK without completed-group provenance");
            }
            ultra::waveform::tone_burst_ack::ToneBurstAckPayload tba;
            // frame_mask width tracks the wire layout (16 bits) so the
            // SACK can address a 16-frame in-flight window — see kToneBurstAckWindowCapFrames.
            constexpr uint32_t kFrameMaskWire =
                (1u << ultra::waveform::tone_burst_ack::kPayloadFrameMaskBits) - 1u;
            tba.group_seq = static_cast<uint8_t>(base_seq & 0x3F);
            tba.frame_mask = static_cast<uint16_t>(bitmap & kFrameMaskWire);
            tba.type = ultra::waveform::tone_burst_ack::AckType::Ack;
            // MOVE-EPOCH echo (BUG-ARQ-SEQ-COLLISION): payload bits 40-41.
            tba.move_epoch = move_epoch;
            // RX-AUTHORITY: the five bits [rate_hint(3)|rung_cmd(2)] are the receiver's
            // ABSOLUTE canonical rung command (waveform_selection.hpp kRungIdx*; 0 = no
            // command). The WAITING-REBASE voice is a NACK, emitted elsewhere.
            // A logical FINAL retires the peer's transfer.  Advertising a NEW
            // rung in this ACK cannot accelerate any remaining payload, but it
            // can make the sender pay a standalone MODE_CHANGE after its file
            // has already drained.  Preserve the proven current rung; a future
            // transfer will produce fresh evidence before changing it.
            if (has_final) {
                const uint8_t current = coherentRungIndexFor(
                    data_modulation_, data_code_rate_);
                if (current != kRungIdxNone && rx_authority_cmd_ != current) {
                    LOG_MODEM(INFO,
                              "Connection: RX-AUTHORITY FINAL hold idx %u "
                              "(discarding tail-only idx %u command)",
                              current, rx_authority_cmd_);
                    rx_authority_cmd_ = current;
                }
                if (latent_startup_probe_waiting_) {
                    latent_startup_probe_waiting_ = false;
                    latent_startup_probe_spent_ = true;
                    latent_startup_probe_clean_groups_ = 0;
                    latent_startup_probe_pending_base_groups_ = 0;
                    latent_startup_probe_rollback_pending_ = false;
                    LOG_MODEM(INFO,
                              "Connection: LATENT startup probe suppressed at "
                              "logical FINAL (no next physical group)");
                }
            }
            uint8_t wire_authority_cmd = rx_authority_cmd_;
            if (!has_final && tone_ack_group_complete_context_ &&
                latent_startup_probe_waiting_ &&
                rx_authority_cmd_ == kRungIdxQpskR23) {
                wire_authority_cmd |= kRungAuthorityStartupProbeFlag;
            }
            tba.rate_hint = static_cast<uint8_t>(wire_authority_cmd & 0x7);
            tba.rung_cmd = static_cast<uint8_t>((wire_authority_cmd >> 3) & 0x3);
            // MC-DPSK rate change: in an MC-DPSK session the same five bits carry this
            // receiver's constellation command (connection_policy::McDpskRateController).
            if (negotiated_mode_ == WaveformMode::MC_DPSK) {
                const uint8_t word = mcDpskRungCommandForAck(bitmap & kFrameMaskWire);
                tba.rate_hint = static_cast<uint8_t>(word & 0x7);
                tba.rung_cmd = static_cast<uint8_t>((word >> 3) & 0x3);
            }
            // Waveform follow: a down-crossing this receiver decided in an OFDM session rides
            // this ACK in place of the authority's rung (it does not apply to a waveform
            // being left). The MC-DPSK path above already returns its up-crossing word.
            if (rx_command_.pending() && negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
                tba.rate_hint = static_cast<uint8_t>(rx_command_.word() & 0x7);
                tba.rung_cmd = static_cast<uint8_t>((rx_command_.word() >> 3) & 0x3);
            }
            // The rung this ACK commands is the receiver's prior for a burst whose descriptor it
            // loses (INV-DESC-RUNG-PRIOR-001).
            publishRxRungPrior(static_cast<uint8_t>(tba.rate_hint | (tba.rung_cmd << 3)));
            // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): stamp the drive advisory
            // from the per-burst RX level verdict fed via setRxLevelVerdict just
            // before this group's delivery. Down IMMEDIATELY on a clip signature
            // (fast attack); up only after kAlcLowStreakForUp consecutive fresh
            // LOW verdicts (fade hysteresis, slow release). ULTRA_SOFTWARE_ALC=0
            // pins the advisory to hold (the receiver advisory LOG still runs in
            // the decoder). Cached RF repeats retain the already-rendered
            // advisory; later timer/classic/backstop SACKs have no current-group
            // level provenance and therefore stay HOLD.
            if (connection_policy::softwareAlcEnabled() &&
                tone_ack_alc_group_context_) {
                if (rx_level_clipped_) {
                    tba.drive_advisory =
                        ultra::waveform::tone_burst_ack::kDriveAdvisoryDown;
                } else if (rx_level_low_streak_ >=
                               connection_policy::kAlcLowStreakForUp &&
                           tone_ack_group_has_decoded_data_context_) {
                    // ALC RUNAWAY GUARD: a LOW level
                    // reading is drive evidence ONLY while at least one CRC-valid,
                    // locally-addressed frame from THIS physical group decoded at
                    // that level (genuinely level-starved but workable chain).
                    // Aggregate `quality` cannot provide that provenance: the burst
                    // decoder deliberately assigns exactly 0.0 to every partial
                    // group, including useful 2/8..7/8 deliveries. A LOW reading on
                    // a zero-delivery group is a FADE TROUGH -- the ladder owns
                    // fades; drive must not chase them. Without this gate every
                    // trough ratchets the peer's tx_drive up toward the cap, TX
                    // compression then craters the thin-margin rungs at 30+ dB
                    // readings, and no RX clip signature brings the drive back down.
                    tba.drive_advisory =
                        ultra::waveform::tone_burst_ack::kDriveAdvisoryUp;
                }
            }
            // A steady 500 Hz channel (the receiver's own measurement) rides the reserved advisory
            // value on an ACK whose level verdict is hold: the sender may omit its steady bursts'
            // descriptor (kDriveAdvisorySteadyHold).
            if (negotiated_mode_ == WaveformMode::OFDM_NARROW && rx_steady_channel_ &&
                tba.type == ultra::waveform::tone_burst_ack::AckType::Ack &&
                tba.drive_advisory == ultra::waveform::tone_burst_ack::kDriveAdvisoryHold) {
                tba.drive_advisory = ultra::waveform::tone_burst_ack::kDriveAdvisorySteadyHold;
            }
            // Station identification (INV-STATION-ID-001): the receiver's IDENT goes at the head of
            // a group-boundary ACK once the interval has passed, where it costs the ACK no rung
            // (publishToneAckAirtimeCap); past the hard limit at the head of any ACK, whatever it costs.
            const bool id_forced = stationIdDue(stationIdHardLimitMs());
            uint32_t id_lead_ms = 0;
            if (id_forced ||
                (tone_ack_group_complete_context_ && stationIdDue(station_id_interval_ms_))) {
                id_lead_ms = renderStationIdLead();
            }
            const bool id_fits = publishToneAckAirtimeCap(id_lead_ms, id_forced);
            if (id_lead_ms > 0 && !id_fits) {
                withdrawStationIdLead();
                id_lead_ms = 0;
            }
            tone_ack_station_id_lead_ms_.store(id_lead_ms, std::memory_order_release);
            if (id_lead_ms > 0) commitStationIdLead(id_lead_ms, "ahead of the tone ACK");
            on_transmit_tone_burst_ack_(
                tba, tone_ack_group_complete_context_);
            tone_ack_station_id_lead_ms_.store(0, std::memory_order_release);
        });
    // The protocol callback is installed during construction, before the GUI/TNC
    // supplies its physical tone transmitter. Until then, retain the control-frame ACK/NACK
    // plane instead of silently suppressing feedback into an unwired callback.
    arq_.setToneBurstSackTransportReady(false);

    arq_.setSendCompleteCallback([this](bool success) {
        if (deferred_arq_failure_abort_) {
            // A terminal slot failure owns the whole logical transfer. ARQ may now
            // advance across a contiguous SACKed suffix, which normally emits one
            // success completion per retired slot. Suppress every completion until
            // the post-unwind drain publishes exactly one terminal failure.
            LOG_MODEM(DEBUG,
                      "Connection: Suppressed ARQ completion success=%d during "
                      "terminal-failure unwind",
                      success ? 1 : 0);
            return;
        }
        if (file_transfer_.getState() == FileTransferState::SENDING) {
            if (success) {
                file_transfer_.onChunkAcked();
                if (arq_callback_defer_refill_) {
                    deferred_file_refill_ = true;
                } else {
                    sendNextFileChunk();
                }
            } else {
                file_transfer_.onSendFailed();
            }
        } else if (!pending_tx_fragments_.empty()) {
            if (!success) {
                // Fragment send failed - abort remaining fragments
                LOG_MODEM(WARN, "Connection: Fragment send failed, aborting remaining %zu fragments",
                          pending_tx_fragments_.size() - next_fragment_idx_);
                pending_tx_fragments_.clear();
                pending_tx_fragment_flags_.clear();
                pending_tx_fragment_message_tokens_.clear();
                next_fragment_idx_ = 0;
                acked_fragment_count_ = 0;
            } else {
                acked_fragment_count_++;

                if (next_fragment_idx_ < pending_tx_fragments_.size()) {
                    // More fragments to submit to ARQ
                    if (arq_callback_defer_refill_) {
                        deferred_fragment_refill_ = true;
                    } else {
                        sendNextFragment();
                    }
                }

                if (acked_fragment_count_ >= pending_tx_fragments_.size()) {
                    // ALL fragments truly ACKed
                    LOG_MODEM(INFO, "Connection: All %zu fragments sent and ACKed",
                              pending_tx_fragments_.size());
                    pending_tx_fragments_.clear();
                    pending_tx_fragment_flags_.clear();
                    pending_tx_fragment_message_tokens_.clear();
                    next_fragment_idx_ = 0;
                    acked_fragment_count_ = 0;
                }
            }
        }
    });
}

Connection::~Connection() {
    // FileTransferController::~FileTransferController() calls cancel(). Its
    // controller-owned callbacks capture this Connection, but callback members
    // declared after file_transfer_ are destroyed before file_transfer_ during
    // implicit member teardown. Clear those callbacks while every Connection
    // member is still alive, then retire transfer state silently; otherwise a
    // Connection destroyed mid-transfer can call through already-destroyed state.
    file_transfer_.setSentCallback({});
    file_transfer_.setReceivedCallback({});
    file_transfer_.cancel("Connection destroyed");
}

// =============================================================================
// CONFIGURATION
// =============================================================================

void Connection::setLocalCallsign(const std::string& call) {
    local_call_ = sanitizeCallsign(call);
}

// =============================================================================
// TIMER / TICK
// =============================================================================

bool Connection::tickDisconnectResponderGrace(uint32_t elapsed_ms) {
    if (!close_.grace) {
        return false;
    }

    if (elapsed_ms >= close_.grace_ms) {
        const bool crossed_close = state_ == ConnectionState::DISCONNECTING;
        close_.resetAnswering();
        enterDisconnected(crossed_close ? "Mutual disconnect complete"
                                        : "Remote disconnected");
        return true;
    }
    close_.grace_ms -= elapsed_ms;
    close_.ack_epoch_elapsed_ms =
        (close_.ack_epoch_elapsed_ms > 0xFFFFFFFFu - elapsed_ms)
            ? 0xFFFFFFFFu
            : close_.ack_epoch_elapsed_ms + elapsed_ms;

    // Proactively re-send ACK periodically because the first copy may fade.
    // A crossed close is already conclusive on both sides; timed symmetric ACK
    // trains would only create another phase lock, so that case stays reactive.
    const int repeat_limit = state_ == ConnectionState::DISCONNECTING
        ? 0
        : disconnectAckMaxProactiveRepeats();
    if (!close_.ack_frame.empty() &&
        close_.ack_repeat_count < repeat_limit) {
        if (elapsed_ms >= close_.ack_retransmit_ms) {
            if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
                const uint64_t safe_finish_ms =
                    static_cast<uint64_t>(close_.ack_epoch_elapsed_ms) +
                    2ULL * static_cast<uint64_t>(disconnectControlKeydownMs()) +
                    static_cast<uint64_t>(
                        connection_policy::kCarrierSenseSackCoalesceMs);
                if (safe_finish_ms >= disconnectRetryIntervalMs()) {
                    close_.ack_repeat_count = repeat_limit;
                    close_.ack_retransmit_ms = 0;
                    LOG_MODEM(DEBUG,
                              "Connection: Skipping late disconnect ACK copy "
                              "at %ums; preserving quiet retry window",
                              close_.ack_epoch_elapsed_ms);
                    return false;
                }
            }

            if ((tx_active_provider_ && tx_active_provider_()) ||
                (channel_busy_query_ && channel_busy_query_())) {
                close_.ack_retransmit_ms =
                    connection_policy::kCarrierSenseSackCoalesceMs;
                LOG_MODEM(DEBUG,
                          "Connection: Disconnect ACK repeat due but channel/TX "
                          "busy; polling in %ums without spending repeat budget",
                          close_.ack_retransmit_ms);
                return false;
            }

            close_.ack_repeat_count++;
            close_.ack_retransmit_ms = disconnectAckRetransmitMs();
            LOG_MODEM(INFO,
                      "Connection: Re-sending disconnect ACK (proactive %d/%d, "
                      "%dms grace remaining)",
                      close_.ack_repeat_count,
                      repeat_limit,
                      close_.grace_ms);
            answerOnArrivalWaveform(ControlKind::DisconnectAck, close_.ack_mcdpsk, "DISCONNECT ack repeat", close_.ack_mod);
            transmitFrame(close_.ack_frame);
        } else {
            close_.ack_retransmit_ms -= elapsed_ms;
        }
    }
    return false;
}

void Connection::tick(uint32_t elapsed_ms) {
    soft_combine_harq_.tick(elapsed_ms);
    // Age the connect-SNR pool on the modem-time tick (elapsed_ms is
    // the same clock every timer here runs on — never Date/wall-clock). Ticks in ALL
    // states: handshake readings accumulate age while DISCONNECTED/CONNECTING too.
    ageConnectSnrReadings(elapsed_ms);  // with the burst-verdict age (mcDpskBurstSpanMs)
    // The fading-freshness clock ages on the same tick (saturating).
    ms_since_fading_update_ =
        (ms_since_fading_update_ > 0x7FFFFFFF - elapsed_ms)
            ? 0x7FFFFFFF
            : ms_since_fading_update_ + elapsed_ms;
    // A call parked for the operator ages on the same clock (DISCONNECTED only; nothing else parks).
    tickParkedCall(elapsed_ms);

    switch (state_) {
        case ConnectionState::PROBING:
            tickProbing(elapsed_ms);
            break;

        case ConnectionState::CONNECTING:
            tickConnecting(elapsed_ms);
            break;

        case ConnectionState::CONNECTED:
            tickConnected(elapsed_ms);
            break;

        case ConnectionState::DISCONNECTING:
            tickDisconnecting(elapsed_ms);
            break;

        default:
            break;
    }
}

// PROBING: the call's first PING (held by carrier sense) and the PING retries.
void Connection::tickProbing(uint32_t elapsed_ms) {
    // Fast presence check via PING/PONG
    if (elapsed_ms >= timeout_remaining_ms_ &&
        probe_defer_ms_ < pingTimeoutMsForCurrentProfile() && handshakeChannelBusy()) {
        // BUG-SIMULTANEOUS-PING-LOCKSTEP: listen before keying a PING retry. Two stations
        // calling each other keep keying their PINGs over each other (both radios
        // half-duplex: neither hears the other) until both give up. The
        // station that defers hears the other's PING - the same chirp as a PONG - and goes
        // straight on to CONNECT. Polls without spending retry budget, for at most one PING
        // timeout per retry (a channel that never reads quiet - QRM - is keyed over).
        probe_defer_ms_ += elapsed_ms;
        timeout_remaining_ms_ = connection_policy::kCarrierSenseSackCoalesceMs;
        return;
    }
    if (elapsed_ms >= timeout_remaining_ms_) {
        probe_defer_ms_ = 0;
        if (first_ping_pending_) {
            // INV-PING-LBT-001: the call's first PING, held by carrier sense: not a retry.
            first_ping_pending_ = false;
            LOG_MODEM(INFO, "Connection: channel clear - Sending PING via %s",
                      waveformModeToString(connect_waveform_));
            if (on_ping_tx_) {
                on_ping_tx_();
            }
            timeout_remaining_ms_ = pingTimeoutMsForCurrentProfile() + pingRetryJitterMs();
            return;
        }
        ping_retry_count_++;
        if (ping_retry_count_ >= MAX_PING_RETRIES) {
            // No response after all PINGs - give up
            LOG_MODEM(INFO, "Connection: No response after %d PINGs, giving up",
                      MAX_PING_RETRIES);
            stats_.connects_failed++;
            enterDisconnected("No response");
        } else {
            LOG_MODEM(INFO, "Connection: PING timeout, retrying (%d/%d)",
                      ping_retry_count_, MAX_PING_RETRIES);
            if (on_ping_tx_) {
                on_ping_tx_();
            }
            timeout_remaining_ms_ = pingTimeoutMsForCurrentProfile() + pingRetryJitterMs();
        }
    } else {
        timeout_remaining_ms_ -= elapsed_ms;
    }
}

// CONNECTING: the CONNECT retries (held by carrier sense) until the peer answers or the budget
// runs out.
void Connection::tickConnecting(uint32_t elapsed_ms) {
    if (elapsed_ms >= timeout_remaining_ms_ &&
        connect_defer_ms_ < connectRetryIntervalMs() && handshakeChannelBusy()) {
        // BUG-SIMULTANEOUS-CALL-FADING: listen before keying a CONNECT retry, as the PING
        // retry does. Two stations calling each other can overlap their 3.5-5 s MC-DPSK
        // CONNECTs on every retry and never decode the other's. The station that defers
        // hears the other's CONNECT and handleConnect's callsign tie-break settles who
        // answers. No retry budget spent; bounded by one retry interval per retry.
        connect_defer_ms_ += elapsed_ms;
        timeout_remaining_ms_ = connection_policy::kCarrierSenseSackCoalesceMs;
        return;
    }
    if (elapsed_ms >= timeout_remaining_ms_) {
        connect_defer_ms_ = 0;
        connect_retry_count_++;
        if (connect_retry_count_ >= config_.connect_retries) {
            LOG_MODEM(ERROR, "Connection: Connect failed after %d attempts",
                      config_.connect_retries);
            stats_.connects_failed++;
            char reason[64];
            snprintf(reason, sizeof(reason), "Connection timeout after %d attempts", config_.connect_retries);
            enterDisconnected(reason);
        } else {
            LOG_MODEM(WARN, "Connection: Connect timeout, retrying via %s (%d/%d)",
                      waveformModeToString(connect_waveform_),
                      connect_retry_count_ + 1, config_.connect_retries);
            auto connect_frame = v2::ConnectFrame::makeConnect(local_call_, remote_call_,
                                                                config_.mode_capabilities,
                                                                static_cast<uint8_t>(config_.preferred_mode),
                                                                static_cast<uint8_t>(outbound_forced_modulation_),
                                                                static_cast<uint8_t>(outbound_forced_code_rate_));
            connect_frame.tx_release_10ms = txRelease10ms();
            if (on_expect_connect_ack_tone_) connect_frame.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
            transmitFrame(connect_frame.serialize());
            // Random back-off like the PING retry (BUG-SIMULTANEOUS-CONNECT-LOCKSTEP): two
            // stations whose CONNECTs crossed retried on the same fixed interval, each
            // keyed over the other's every time (TNC simultaneous, ITU Good 8 dB: 10
            // CONNECTs each, 0.6 s apart, never heard).
            timeout_remaining_ms_ =
                connectRetryIntervalMs() + retryJitterMs(connectRetryIntervalMs() / 2u);
            expectConnectAckTone();
        }
    } else {
        timeout_remaining_ms_ -= elapsed_ms;
    }
}

// CONNECTED: the session's timers, the data turn, the responder's handshake wait, the
// MODE_CHANGE retry, then the ARQ round.
void Connection::tickConnected(uint32_t elapsed_ms) {
    connected_time_ms_ += elapsed_ms;
    stats_.connected_time_ms = connected_time_ms_;
    // Teardown is egress-exclusive. Once peer close intent is accepted,
    // only its ACK/grace machinery may run while the responder remains
    // logically CONNECTED for duplicate recovery.
    if (close_.grace) {
        (void)tickDisconnectResponderGrace(elapsed_ms);
        return;
    }
    tickConnectedHoldTimers(elapsed_ms);
    if (tickPeerSilence(elapsed_ms)) {
        return;
    }
    tickYieldedTurnWait(elapsed_ms);
    tickInteractiveFirstTurnYield(elapsed_ms);
    sendDueFileCancelConfirm();
    tickTurnRequest(elapsed_ms);

    if (tickResponderHandshakeTimers(elapsed_ms)) {
        return;
    }

    tickModeChangeRetry(elapsed_ms);

    tickArqRound(elapsed_ms);
}

// The CONNECTED countdowns (turn guard, pacing hold, turn-request holdoff, file-cancel windows)
// and the contended-turn clock.
void Connection::tickConnectedHoldTimers(uint32_t elapsed_ms) {
    if (data_turn_tx_guard_ms_ > 0) {
        data_turn_tx_guard_ms_ =
            elapsed_ms >= data_turn_tx_guard_ms_ ? 0 : data_turn_tx_guard_ms_ - elapsed_ms;
    }
    // §RETX-PACING §1.3: tick the trough-pacing hold down BEFORE the
    // runDeferredArqRefill() below, so an expiring hold releases the latched
    // deferred refill in the SAME tick (the deferred-refill flags stay latched
    // while the hold runs — no resubmission logic changes).
    if (retx_pace_hold_ms_ > 0) {
        retx_pace_hold_ms_ =
            elapsed_ms >= retx_pace_hold_ms_ ? 0 : retx_pace_hold_ms_ - elapsed_ms;
    }
    if (turn_request_holdoff_ms_ > 0) {
        turn_request_holdoff_ms_ =
            elapsed_ms >= turn_request_holdoff_ms_ ? 0 : turn_request_holdoff_ms_ - elapsed_ms;
    }
    if (file_cancel_rx_drain_ms_ > 0) {
        file_cancel_rx_drain_ms_ =
            elapsed_ms >= file_cancel_rx_drain_ms_ ? 0 : file_cancel_rx_drain_ms_ - elapsed_ms;
    }
    if (file_cancel_reassert_ms_ > 0) {
        file_cancel_reassert_ms_ =
            elapsed_ms >= file_cancel_reassert_ms_ ? 0 : file_cancel_reassert_ms_ - elapsed_ms;
    }
    if (file_cancel_reassert_cooldown_ms_ > 0) {
        file_cancel_reassert_cooldown_ms_ =
            elapsed_ms >= file_cancel_reassert_cooldown_ms_
                ? 0
                : file_cancel_reassert_cooldown_ms_ - elapsed_ms;
    }
    if (turn_.localHolds() && turn_.peerRequested()) {
        data_turn_contended_ms_ += elapsed_ms;
    }
}

// Returns true when the peer's silence ended the session (link lost).
bool Connection::tickPeerSilence(uint32_t elapsed_ms) {
    // Receiver link supervision. A receiver owed more of a transfer by a peer it no
    // longer hears needs a way out: after the sender's ABORT (or loss of the sender) its
    // host would stay CONNECTED indefinitely (BUG-IRS-NEVER-NOTICES-LOST-PEER). Silence is no
    // proof inside the sender's own retry budget - a deep fade lasts that long - so the
    // link is declared lost only past it (peerSilentLinkLostMs). An idle session (nothing
    // owed) is left to the hosts: no traffic there is no evidence either way.
    ms_since_peer_heard_ = (ms_since_peer_heard_ > UINT32_MAX - elapsed_ms)
                               ? UINT32_MAX
                               : ms_since_peer_heard_ + elapsed_ms;
    ms_since_peer_data_ = (ms_since_peer_data_ > UINT32_MAX - elapsed_ms)
                              ? UINT32_MAX
                              : ms_since_peer_data_ + elapsed_ms;
    // The sender side too (BUG-ABORT-PEER-NOTICE-SLOW): a sender whose peer vanished
    // (its host's ABORT, its radio off) would retry every frame max_retries times - ~12 min
    // on MC-DPSK - and then, with move-epoch, stay CONNECTED and do it again for the next
    // message. Either side owed an exchange and hearing nothing at all - no frame, no tone
    // ACK, no sync - past peerSilentLinkLostMs() declares the link lost.
    {
        const bool peer_owes_data =
            !turn_.localHolds() && !disconnect_teardown_active_ &&
            (arq_.lastRxHadMoreData() || rx_reassembly_active_ ||
             file_transfer_.getState() == FileTransferState::RECEIVING);
        const bool we_await_ack =
            !disconnect_teardown_active_ &&
            (arq_.getTxInFlightBytes() > 0 ||
             file_transfer_.getState() == FileTransferState::SENDING);
        if ((peer_owes_data || we_await_ack) &&
            ms_since_peer_heard_ >= peerSilentLinkLostMs()) {
            LOG_MODEM(WARN,
                      "Connection: link lost - nothing heard from %s for %u ms while %s "
                      "(bound %u ms)",
                      remote_call_.c_str(), ms_since_peer_heard_,
                      we_await_ack ? "awaiting its ACK" : "it owed data",
                      peerSilentLinkLostMs());
            enterDisconnected("Link lost (peer silent)");
            return true;
        }
    }
    return false;
}

void Connection::tickYieldedTurnWait(uint32_t elapsed_ms) {
    // While we've yielded and are waiting for the peer's first DATA burst, keep
    // the decoder armed to COLD-acquire its full chirp+LTS anchor. Ordinary GUI
    // message replies reverse the DATA turn too; this is therefore driven by the
    // actual turn state, not the stronger half-duplex-interactive B2F policy.
    // The one-shot armed on the yield-TURNOVER gets consumed in the gap (stray
    // detect / warm-sync DEGRADED), so re-arm periodically until the peer's data
    // actually arrives (turn_.yieldedWaitingForPeerData() clears). The peer
    // force-fulls its first frame on turn-acquire, so this meets it (BUG-TNC-B2F-001).
    // A yield waits for the peer's DATA (the B2F responder speaks first), but a peer with
    // nothing to say never sends any and never hands the turn back: this station's own
    // queued data would wait forever (BUG-TURN-YIELD-DEADLOCK). A peer with data starts it
    // within one TURN_REQUEST
    // cadence of our TURNOVER; past that, ask for the turn. A peer that does have data
    // takes the request through the normal fair-budget path, so asking is harmless.
    if (turn_.yieldedWaitingForPeerData() && !turn_.localHolds()) {
        yielded_turn_wait_ms_ += elapsed_ms;
        if (hasLocalDataWaitingForTurn() &&
            yielded_turn_wait_ms_ >= turnRequestRetransmitMs()) {
            LOG_MODEM(INFO,
                      "Connection: peer sent no DATA %u ms after our TURNOVER; "
                      "requesting the turn for %zu queued payload(s)",
                      yielded_turn_wait_ms_, queued_payloads_.size());
            turn_.setYieldedWaiting(false);
            yielded_turn_wait_ms_ = 0;
            turn_.setRequestPending(false);
            turn_request_holdoff_ms_ = 0;
            sendTurnRequestIfNeeded();
        }
    } else {
        yielded_turn_wait_ms_ = 0;
    }
    if (turn_.yieldedWaitingForPeerData() &&
        !turn_.localHolds() && on_full_ofdm_anchor_expected_) {
        if (elapsed_ms >= interactive_anchor_rearm_ms_) {
            interactive_anchor_rearm_ms_ = 400;
            on_full_ofdm_anchor_expected_();
        } else {
            interactive_anchor_rearm_ms_ -= elapsed_ms;
        }
    }
}

void Connection::tickInteractiveFirstTurnYield(uint32_t elapsed_ms) {
    // Interactive turnaround: the ISS with an empty TX buffer yields to the
    // IRS so the B2F responder can send its SID. Fire once, ~1.5 s after connect.
    if (half_duplex_interactive_ && is_initiator_ && !interactive_initiator_yield_done_) {
        const bool ready = turn_.localHolds() && connected_time_ms_ >= 1500 &&
                           data_turn_tx_guard_ms_ == 0 &&
                           !hasLocalDataWaitingForTurn() && !file_transfer_.isBusy() &&
                           arq_.isReadyToSend();
        if (ready) {
            // Force a full chirp+LTS anchor on this TURNOVER — it is our first OFDM
            // frame after the MC-DPSK handshake, so the peer hasn't tracked our OFDM
            // timing and a light preamble won't decode (BUG-TNC-B2F-001).
            if (on_data_turn_acquired_) {
                on_data_turn_acquired_();
            }
            auto turnover = v2::ControlFrame::makeTurnover(local_call_, remote_call_);
            transmitFrame(turnover.serialize());
            turn_.initiatorHandOver();
            resetDataTurnFairness();
            armDataTurnTxGuard(dataTurnControlGuardMs());
            interactive_initiator_yield_done_ = true;
            LOG_MODEM(INFO, "Connection: interactive ISS yielded first DATA turn to %s (B2F responder speaks first)",
                      remote_call_.c_str());
        } else {
            interactive_yield_log_throttle_ms_ += elapsed_ms;
            if (interactive_yield_log_throttle_ms_ >= 2000) {
                interactive_yield_log_throttle_ms_ = 0;
                LOG_MODEM(DEBUG, "Connection: interactive yield WAIT: turn=%d conn_ms=%u guard=%u data_waiting=%d file_busy=%d arq_ready=%d",
                          turn_.localHolds() ? 1 : 0, connected_time_ms_, data_turn_tx_guard_ms_,
                          hasLocalDataWaitingForTurn() ? 1 : 0, file_transfer_.isBusy() ? 1 : 0,
                          arq_.isReadyToSend() ? 1 : 0);
            }
        }
    }
}

void Connection::sendDueFileCancelConfirm() {
    if (file_cancel_confirm_pending_ &&
        data_turn_tx_guard_ms_ == 0 &&
        arq_.isReadyToSend()) {
        transmitFileCancelControl(" (confirm)");
        file_cancel_confirm_pending_ = false;
        armDataTurnTxGuard(fileCancelConfirmDataGuardMs());
    }
}

// A station with data waiting asks for the turn, and asks again when the request goes
// unanswered.
void Connection::tickTurnRequest(uint32_t elapsed_ms) {
    if (!turn_.localHolds() && hasLocalDataWaitingForTurn() && !turn_.requestPending()) {
        sendTurnRequestIfNeeded();
    }
    if (!turn_.localHolds() && hasLocalDataWaitingForTurn() && turn_.requestPending()) {
        if (elapsed_ms >= turn_request_retransmit_ms_) {
            turn_.setRequestPending(false);
            noteTurnRequestRetryDue();
            sendTurnRequestIfNeeded(/*retry=*/true);
        } else {
            turn_request_retransmit_ms_ -= elapsed_ms;
        }
    }
}

// Returns true when the half-open timeout released the session.
bool Connection::tickResponderHandshakeTimers(uint32_t elapsed_ms) {
    // Responder fail-safe: after the initiator's CONNECT retry window, keep the
    // responder quiet until a real post-CONNECT frame arrives. A duplicate
    // CONNECT means the initiator is still in MC-DPSK setup, so do not mark
    // the protocol handshake confirmed on a timer.
    if (!is_initiator_ && !handshake_confirmed_ &&
        responder_handshake_wait_ms_ > 0) {
        if (elapsed_ms >= responder_handshake_wait_ms_) {
            responder_handshake_wait_ms_ = 0;
            LOG_MODEM(WARN,
                      "Connection: Responder handshake still unconfirmed after initiator retry window; waiting for initiator frame");
        } else {
            responder_handshake_wait_ms_ -= elapsed_ms;
        }
    }
    // HALF-OPEN TIMEOUT: a one-way CONNECT_ACK loss would leave the responder
    // "Connected" indefinitely while the initiator has cleanly given up after its
    // connect retries. If the handshake NEVER
    // confirms — no classic frame, no burst group, nothing — the initiator is
    // provably gone once its whole retry ladder (~340 s) has elapsed: release
    // the session and return to listening. 240,000 ms > 6x the worst normal
    // confirm time observed (~38 s) and inside the initiator give-up bound.
    if (!is_initiator_ && !handshake_confirmed_) {
        responder_half_open_ms_ += elapsed_ms;
        responder_quiet_ms_ += elapsed_ms;
        if (responder_half_open_ms_ >= 240000) {
            LOG_MODEM(WARN,
                      "Connection: handshake never confirmed %u ms after "
                      "CONNECT_ACK — initiator presumed gone (one-way ACK "
                      "loss); releasing the half-open session",
                      responder_half_open_ms_);
            enterDisconnected("handshake never confirmed (half-open timeout)");
            return true;
        }
    } else {
        responder_half_open_ms_ = 0;
    }
    return false;
}

void Connection::tickModeChangeRetry(uint32_t elapsed_ms) {
    // Handle MODE_CHANGE timeout.
    // BUG-MC-RETRY-SPURIOUS: the deadline HOLDS
    // while our own TX is keyed — half-duplex means we cannot have decoded
    // the peer's MC-ACK during our key-down, so wall time spent transmitting
    // is not evidence of ACK loss. The MODE_CHANGE can ride the TAIL of a
    // bundled data key-down (~10 s), which alone would eat most of a
    // request-anchored deadline.
    // Unwired provider (tests/headless) => the deadline always runs.
    if (mode_change_pending_ && tx_active_provider_ && tx_active_provider_()) {
        // keyed: hold the deadline (neither decrement nor fire)
    } else if (mode_change_pending_) {
        if (elapsed_ms >= mode_change_timeout_ms_) {
            // A MODE_CHANGE retry is a new half-duplex key-down.  Even after
            // its control-geometry deadline expires, never launch it over a
            // reverse ACK (or any other inbound signal).  Poll again after the
            // existing carrier-sense coalesce interval without consuming retry
            // budget; an unwired provider keeps the headless/test behavior.
            // Held at most one retry interval, as the handshake's retries are
            // (INV-PING-LBT-001): a channel that never reads quiet is keyed over.
            if (channel_busy_query_ && channel_busy_query_() &&
                mode_change_busy_hold_ms_ < modeChangeRetryMs()) {
                if (mode_change_busy_holding_) mode_change_busy_hold_ms_ += elapsed_ms;
                mode_change_busy_holding_ = true;
                mode_change_timeout_ms_ =
                    connection_policy::kCarrierSenseSackCoalesceMs;
                LOG_MODEM(DEBUG,
                          "Connection: MODE_CHANGE retry due but channel busy; "
                          "holding retry budget for %ums",
                          mode_change_timeout_ms_);
            } else {
                if (mode_change_busy_holding_ &&
                    mode_change_busy_hold_ms_ >= modeChangeRetryMs()) {
                    LOG_MODEM(INFO,
                              "Connection: channel read busy for a whole MODE_CHANGE "
                              "retry interval (%u ms) - keying the retry over it",
                              mode_change_busy_hold_ms_);
                }
                mode_change_busy_holding_ = false;
                mode_change_busy_hold_ms_ = 0;
                mode_change_retry_count_++;
                if (mode_change_retry_count_ > MODE_CHANGE_MAX_RETRIES) {
                    const bool startup_probe_control =
                        pending_reason_ ==
                            v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT ||
                        pending_reason_ ==
                            v2::ModeChangeReason::STARTUP_PROBE_BEGIN;
                    LOG_MODEM(WARN,
                              "Connection: MODE_CHANGE ACK unresolved after %d retries; keeping current %s %s because peer ACK was not proven",
                              MODE_CHANGE_MAX_RETRIES,
                              modulationToString(data_modulation_),
                              codeRateToString(data_code_rate_));
                    mode_change_pending_ = false;
                    mode_change_timeout_ms_ = 0;
                    mode_change_retry_count_ = 0;
                    pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
                    // Old-geometry timeout intents were suspended while the
                    // synchronized exchange owned egress. The peer never confirmed
                    // the switch, so make those exact live slots promptly eligible
                    // again at the retained geometry.
                    if (startup_probe_control) {
                        // For BEGIN, the peer may already have applied R2/3 even
                        // though every ACK was lost; for TIMEOUT, resuming these
                        // intents would put a second unACKed target group on air.
                        // In both cases peer geometry is ambiguous. If robust
                        // control diversity cannot synchronize the episode, reset
                        // the session instead of resuming split-rung DATA.
                        LOG_MODEM(ERROR,
                                  "Connection: startup-probe control could not "
                                  "be confirmed; refusing ambiguous DATA intents "
                                  "and disconnecting (reason=%u)",
                                  pending_reason_);
                        disconnect();
                    } else {
                        arq_.resumeDeferredTimeoutRetransmits(/*timeout_ms=*/1);
                        runDeferredArqRefill();
                    }
                } else {
                    LOG_MODEM(WARN, "Connection: MODE_CHANGE timeout, retrying (%d/%d)",
                              mode_change_retry_count_, MODE_CHANGE_MAX_RETRIES);
                    // Resend MODE_CHANGE with same parameters (incl. CW)
                    auto frame = v2::ControlFrame::makeModeChange(local_call_, remote_call_,
                                                                   mode_change_seq_, pending_modulation_,
                                                                   pending_code_rate_, pending_snr_db_,
                                                                   pending_fading_index_,
                                                                   pending_reason_,
                                                                   pending_cw_count_,
                                                                   pending_ladder_rung_id_);
                    transmitFrame(frame.serialize());
                    mode_change_timeout_ms_ = modeChangeRetryMs();
                }
            }
        } else {
            mode_change_timeout_ms_ -= elapsed_ms;
        }
    }
}

// The rung fallbacks and the waveform follow, the ARQ tick, then the decisions that act on its
// timeouts and the next egress.
void Connection::tickArqRound(uint32_t elapsed_ms) {
    maybeFallBackMcDpskRungOnTimeout(elapsed_ms);
    // Waveform follow: the spell clocks and the sender's first-burst timeout - before the
    // ARQ tick resends anything.
    tickWaveformFollow(elapsed_ms);
    maybeAbandonCrossingOnTimeout(elapsed_ms);
    arq_tick_in_progress_ = true;
    arq_.tick(elapsed_ms);
    arq_tick_in_progress_ = false;
    if (drainDeferredArqFailureAbort() &&
        state_ != ConnectionState::CONNECTED) {
        return;
    }
    handleLatentStartupProbeTimeoutRollback();

    // Waveform follow first: with a waveform below OFDM available, rounds without
    // progress cross to it instead of escaping to another OFDM rung.
    maybeCrossDownOnCollapse();
    maybeEscapeStuckFrame();
    // The timeout batch was serialized by ARQ before these escape decisions, but
    // has not gone on air. Commit it only if the rung/geometry is still current;
    // otherwise the mode-change refill owns the next physical turn.
    flushStagedArqTimeoutBatch();
    maybeYieldDataTurn();
    runDeferredArqRefill();
    sendNextQueuedPayloadIfReady();
}

// DISCONNECTING: the close's own DISCONNECT retries and hard timeout, or the mutual-close grace.
void Connection::tickDisconnecting(uint32_t elapsed_ms) {
    // Mutual close: once the peer's own DISCONNECT is decoded, its close
    // intent is conclusive. Keep its ACK alive for one responder grace
    // window and suppress our phase-locked local DISCONNECT retries.
    if (close_.grace) {
        (void)tickDisconnectResponderGrace(elapsed_ms);
        return;
    }
    if (elapsed_ms >= timeout_remaining_ms_) {
        LOG_MODEM(INFO, "Connection: Disconnect timeout, forcing disconnect");
        enterDisconnected("Disconnect timeout");
    } else {
        timeout_remaining_ms_ -= elapsed_ms;

        // Retransmit DISCONNECT periodically (fading can lose the frame)
        if (elapsed_ms >= close_.retransmit_ms) {
            const uint32_t response_window_ms =
                disconnectRetryIntervalMs();
            if (close_.retry_count >= DISCONNECT_MAX_RETRIES ||
                close_.disconnect_frame.empty()) {
                close_.retransmit_ms = timeout_remaining_ms_;
            } else if (timeout_remaining_ms_ <= response_window_ms) {
                // The hard timeout wins ties. Never launch a request that
                // cannot retain one complete physical response window.
                LOG_MODEM(INFO,
                          "Connection: Suppressing late DISCONNECT retry "
                          "(%ums remain, %ums response window required)",
                          timeout_remaining_ms_, response_window_ms);
                close_.retry_count = DISCONNECT_MAX_RETRIES;
                close_.retransmit_ms = timeout_remaining_ms_;
            } else if ((tx_active_provider_ && tx_active_provider_()) ||
                       (channel_busy_query_ && channel_busy_query_())) {
                // A due retry is a new half-duplex key-down. Poll without
                // consuming retry budget rather than transmitting over an
                // ACK or an already-running local waveform.
                close_.retransmit_ms =
                    connection_policy::kCarrierSenseSackCoalesceMs;
                LOG_MODEM(DEBUG,
                          "Connection: DISCONNECT retry due but channel/TX "
                          "busy; polling in %ums without spending budget",
                          close_.retransmit_ms);
            } else {
                close_.retry_count++;
                LOG_MODEM(INFO, "Connection: Retransmitting DISCONNECT (%d/%d)",
                          close_.retry_count, DISCONNECT_MAX_RETRIES);
                // The link-control plan (link_control_plan.hpp): R5 an unanswered MC-DPSK close
                // steps one rung down (BUG-MCDPSK-CLOSE-STUCK-ON-UNPROVEN-RUNG); R4 the last
                // useful retry of an OFDM session rides MC-DPSK, which the peer's dual-listen
                // listener decodes 10+ dB below OFDM (BUG-DISCONNECT-LOST-IN-FADE).
                ControlEvent retry_event;
                retry_event.kind = ControlKind::DisconnectRetry;
                retry_event.retry_count = close_.retry_count;
                retry_event.useful_retry_count = disconnectUsefulRetryCount();
                const ControlTxPlan retry_plan = planControlTx(linkFacts(), retry_event);
                if (retry_plan.step_down_to != Modulation::AUTO) {
                    LOG_MODEM(INFO, "Connection: MC-DPSK close retry steps down %s -> %s",
                              modulationToString(data_modulation_),
                              modulationToString(retry_plan.step_down_to));
                    data_modulation_ = retry_plan.step_down_to;
                    notifyDataModeChanged(measured_snr_db_, wireFadingIndex(),
                                          /*snr_is_wire=*/false);
                }
                if (retry_plan.robust_once && on_robust_control_once_) {
                    LOG_MODEM(INFO, "Connection: last DISCONNECT retry on the robust "
                                    "waveform (MC-DPSK)");
                    on_robust_control_once_(retry_plan.robust_mod);
                }
                transmitFrame(close_.disconnect_frame);
                // For the rung this copy actually rides (a step down lengthens the frame).
                close_.retransmit_ms = disconnectRetryIntervalMs();
            }
        } else {
            close_.retransmit_ms -= elapsed_ms;
        }
    }
}

// =============================================================================
// STATE TRANSITIONS
// =============================================================================

void Connection::transmitFrame(const Bytes& frame_data) {
    if (disconnect_teardown_active_ &&
        !isDisconnectTeardownWireFrame(frame_data)) {
        const auto header = v2::parseHeader(frame_data);
        LOG_MODEM(DEBUG,
                  "Connection: Suppressing %s egress during disconnect teardown",
                  header.valid ? v2::frameTypeToString(header.type) : "invalid frame");
        return;
    }
    LOG_MODEM(DEBUG, "Connection: TX %zu bytes", frame_data.size());
    const bool teardown_control = isDisconnectTeardownWireFrame(frame_data);
    const bool can_expect_peer_reply =
        state_ == ConnectionState::CONNECTED ||
        (state_ == ConnectionState::DISCONNECTING && teardown_control);
    const bool expect_full_anchor_after_tx =
        negotiated_mode_ == WaveformMode::OFDM_CHIRP &&
        can_expect_peer_reply &&
        expectsFullOFDMAnchorAfterTx(frame_data);

    // If burst mode is active, buffer instead of transmitting immediately
    if (burst_mode_active_ && on_transmit_burst_) {
        burst_tx_buffer_.push_back(frame_data);
        return;
    }

    if (on_transmit_info_) {
        on_transmit_info_(frame_data, expect_full_anchor_after_tx);
        return;
    }

    if (on_transmit_) {
        on_transmit_(frame_data);
    }

    if (expect_full_anchor_after_tx && on_full_ofdm_anchor_expected_) {
        on_full_ofdm_anchor_expected_();
    }
}

uint32_t Connection::currentDataFrameAirtimeMs() const {
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        return connection_policy::wideOFDMFrameTiming(
            data_modulation_, data_code_rate_, data_frame_cw_count_).data_ms;
    }
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        return connection_policy::narrowOFDMFrameTiming(
            data_modulation_, data_code_rate_, data_frame_cw_count_).data_ms;
    }
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        return connection_policy::mcDpskFrameTiming(
            data_modulation_,
            config_.mc_dpsk_num_carriers,
            config_.mc_dpsk_samples_per_symbol,
            data_frame_cw_count_).data_ms;
    }
    return 1000;
}

uint32_t Connection::currentControlFrameAirtimeMs() const {
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        return connection_policy::wideOFDMFrameTiming(
            kWideOFDMControlModulation, CodeRate::R1_4).ack_ms;
    }
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        return connection_policy::narrowOFDMFrameTiming(
            data_modulation_, data_code_rate_, data_frame_cw_count_).ack_ms;
    }
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        return connection_policy::mcDpskFrameTiming(
            data_modulation_,
            config_.mc_dpsk_num_carriers,
            config_.mc_dpsk_samples_per_symbol,
            data_frame_cw_count_).ack_ms;
    }
    return 500;
}

uint32_t Connection::currentBurstAnchorAirtimeMs() const {
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        return connection_policy::kWideOFDMFullAnchorExtraMs;
    }
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        return connection_policy::kMCDPSKDualChirpPreambleMs;
    }
    return 0;
}

uint32_t Connection::connectControlFrameAirtimeMs() const {
    return connectControlFrameAirtimeMs(v2::kConnectFrameCodewords);
}

uint32_t Connection::connectControlFrameAirtimeMs(int codewords) const {
    // The GUI/OTASim cold-call MC-DPSK profile is Robust-Mid DBPSK. Forced
    // MC-DPSK profiles can override this, but AUTO should match the waveform
    // engine's real handshake modulation rather than the connected data default.
    Modulation control_mod = Modulation::DBPSK;
    if (config_.forced_modulation == Modulation::DBPSK ||
        config_.forced_modulation == Modulation::DQPSK ||
        config_.forced_modulation == Modulation::D8PSK) {
        control_mod = config_.forced_modulation;
    }

    const int connect_cw_count = std::max(1, codewords);
    // A 500 Hz session's handshake rides the narrowband MC-DPSK profile (4 carriers, 2.2 s chirp
    // preamble): its CONNECT is 9.3 s, not the wideband's ~5 s. Priced as wideband, the initiator's
    // CONNECT_ACK wait (4 x airtime) ended ~0.8 s after a prompt ACK arrived, and listen-before-talk
    // watched half a CONNECT (BUG-NARROW-HANDSHAKE-AIRTIME-MODEL).
    const bool narrowband = narrowband_override_ == WaveformMode::OFDM_NARROW ||
                            config_.preferred_mode == WaveformMode::OFDM_NARROW;
    const auto timing = connection_policy::mcDpskFrameTiming(
        control_mod,
        narrowband ? connection_policy::kNarrowMCDPSKControlCarriers : config_.mc_dpsk_num_carriers,
        narrowband ? connection_policy::kNarrowMCDPSKControlSamplesPerSymbol
                   : config_.mc_dpsk_samples_per_symbol,
        connect_cw_count);

    const uint64_t airtime_ms =
        static_cast<uint64_t>(connection_policy::mcDpskBurstAirtimeMs(
            timing, 1,
            narrowband ? connection_policy::kNarrowMCDPSKDualChirpPreambleMs
                       : connection_policy::kMCDPSKDualChirpPreambleMs)) +
        2ULL * static_cast<uint64_t>(connection_policy::kMCDPSKInterFrameGuardMs);
    return static_cast<uint32_t>(std::min<uint64_t>(airtime_ms, 0xFFFFFFFFull));
}

// =============================================================================
// CALLBACKS
// =============================================================================

void Connection::setTransmitCallback(TransmitCallback cb) {
    on_transmit_ = std::move(cb);
}

void Connection::setTransmitInfoCallback(TransmitInfoCallback cb) {
    on_transmit_info_ = std::move(cb);
}

void Connection::setTransmitBurstCallback(TransmitBurstCallback cb) {
    on_transmit_burst_ = std::move(cb);
    if (on_transmit_burst_) {
        arq_.setDeferredTimeoutCommitEnabled(true);
        arq_.setTransmitBatchCallback([this](const std::vector<Bytes>& frames) {
            handleArqTimeoutBatch(frames);
        });
    } else {
        arq_.setTransmitBatchCallback(SelectiveRepeatARQ::TransmitBatchCallback{});
        arq_.setDeferredTimeoutCommitEnabled(false);
    }
}

void Connection::setForcedModulation(Modulation mod) {
    if (!v2::isRequestableModulation(mod)) {
        LOG_MODEM(WARN, "Connection: forced modulation %u has no mode; using AUTO",
                  static_cast<unsigned>(mod));
        mod = Modulation::AUTO;
    }
    config_.forced_modulation = mod;
}

void Connection::setForcedCodeRate(CodeRate rate) {
    if (!v2::isRequestableCodeRate(rate)) {
        LOG_MODEM(WARN, "Connection: forced code rate %u has no code; using AUTO",
                  static_cast<unsigned>(rate));
        rate = CodeRate::AUTO;
    }
    config_.forced_code_rate = rate;
}

void Connection::setPhyMaskV1Negotiated(bool enabled) {
    if (phy_mask_v1_negotiated_ == enabled) {
        return;
    }
    phy_mask_v1_negotiated_ = enabled;
    LOG_MODEM(INFO, "Connection: PHY_MASK_V1 %s",
              enabled ? "negotiated" : "disabled");
    if (on_phy_mask_v1_negotiated_) {
        on_phy_mask_v1_negotiated_(enabled);
    }
}

void Connection::setConnectedCallback(ConnectedCallback cb) {
    on_connected_ = std::move(cb);
}

void Connection::setDisconnectedCallback(DisconnectedCallback cb) {
    on_disconnected_ = std::move(cb);
}

void Connection::setDisconnectTeardownCallback(DisconnectTeardownCallback cb) {
    on_disconnect_teardown_ = std::move(cb);
    // Registration can occur while a session is already closing (notably a TNC
    // rebind).  Publish the current level immediately instead of requiring an edge.
    if (on_disconnect_teardown_) {
        on_disconnect_teardown_(disconnect_teardown_active_);
    }
}

void Connection::setMessageReceivedCallback(MessageReceivedCallback cb) {
    on_message_received_ = std::move(cb);
}

void Connection::setMessageTxStatusCallback(MessageTxStatusCallback cb) {
    on_message_tx_status_ = std::move(cb);
}

void Connection::setIncomingCallCallback(IncomingCallCallback cb) {
    on_incoming_call_ = std::move(cb);
}

void Connection::setDataReceivedCallback(DataReceivedCallback cb) {
    on_data_received_ = std::move(cb);
}

void Connection::setFileProgressCallback(FileProgressCallback cb) {
    file_transfer_.setProgressCallback(std::move(cb));
}

void Connection::setFileReceivedCallback(FileReceivedCallback cb) {
    // Wrap so the "incoming burst" GUI indicator clears the moment the file finishes
    // (success or fail), not only on disconnect.
    file_transfer_.setReceivedCallback(
        [this, cb = std::move(cb)](const std::string& path, bool success,
                                   const std::string& error) {
            burst_activity_ = BurstActivity{};
            if (cb) cb(path, success, error);
        });
}

void Connection::setFileSentCallback(FileSentCallback cb) {
    // The controller-owned wrapper is installed in the constructor so internal
    // transfer cleanup still runs when the application does not register a
    // callback. Store only the outward notification here.
    on_file_sent_ = std::move(cb);
}

// =============================================================================
// STATS & RESET
// =============================================================================

ConnectionStats Connection::getStats() const {
    ConnectionStats s = stats_;
    s.arq = arq_.getStats();
    return s;
}

void Connection::resetStats() {
    stats_ = ConnectionStats{};
    arq_.resetStats();
}

void Connection::setSoftCombiningHARQ(bool enable) {
    soft_combine_harq_.setEnabled(enable);
    LOG_MODEM(INFO, "Connection: soft-combining HARQ %s",
              enable ? "ENABLED" : "disabled");
}

void Connection::reset() {
    auto failed_message_records = detachOutboundMessageRecords();
    state_ = ConnectionState::DISCONNECTED;
    resetAdaptiveDecisionState();
    latent_bootstrap_rung_ = kRungIdxNone;
    staged_timeout_batch_.clear();
    arq_tick_in_progress_ = false;
    is_initiator_ = false;
    handshake_confirmed_ = false;
    setPhyMaskV1Negotiated(false);
    remote_call_.clear();
    releaseParkedCall("connection reset");
    pending_remote_call_.clear();
    timeout_remaining_ms_ = 0;
    connect_retry_count_ = 0;
    connect_defer_ms_ = 0;
    connected_time_ms_ = 0;
    narrowband_override_ = WaveformMode::AUTO;  // Clear session-scoped narrowband override
    negotiated_mode_ = WaveformMode::OFDM_CHIRP;
    remote_capabilities_ = ModeCapabilities::OFDM_CHIRP;
    remote_preferred_ = WaveformMode::OFDM_CHIRP;
    mode_change_pending_ = false;
    mode_change_timeout_ms_ = 0;
    mode_change_retry_count_ = 0;
    pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
    desc_switch_full_anchor_pending_ = false;
    last_rx_group_frames_ = 0;
    tone_ack_burst_frames_ = 0;
    tone_ack_group_sized_ = false;
    tone_ack_frames_since_ack_ = 0;
    follow_spell_fading_ = NAN;
    follow_spell_fading_clusters_ = 0;
    data_modulation_ = Modulation::DQPSK;
    data_code_rate_ = CodeRate::R1_4;
    connect_waveform_ = WaveformMode::MC_DPSK;  // Reset to DPSK for next connect attempt
    responder_handshake_wait_ms_ = 0;
    connect_ack_frame_.clear();
    close_.reset();
    turn_.reset(/*local_holds=*/false);
    resetDataTurnFairness();
    data_turn_tx_guard_ms_ = 0;
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = 0;
    file_cancel_rx_drain_ms_ = 0;
    clearFileCancelReassertion();
    file_cancel_confirm_pending_ = false;
    burst_mode_active_ = false;
    burst_tx_buffer_.clear();
    arq_callback_defer_refill_ = false;
    deferred_file_refill_ = false;
    deferred_fragment_refill_ = false;
    deferred_arq_failure_abort_ = false;
    deferred_arq_failure_seq_valid_ = false;
    arq_.reset();
    arq_.setFixedFrameCodewords(data_frame_cw_count_);
    soft_combine_harq_.clear();
    file_transfer_.cancel();
    queued_file_path_.reset();
    queued_file_order_ = 0;
    next_queued_operation_order_ = 1;
    queued_payloads_.clear();
    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;
    rx_reassembly_buffer_.clear();
    rx_reassembly_active_ = false;
    rx_reassembly_binary_ = false;
    rx_reassembly_epoch_ = 0;
    rx_resume_stash_.clear();
    // Message-object identity is per-session: ids restart at 1 on the next
    // connection, so a stale delivered-set would suppress a NEW message.
    delivered_message_object_ids_.clear();
    next_outbound_message_object_id_ = 1;
    // Per-connection channel-coherence verdict (see setChannelCoherence hold-last-valid).
    coherence_score_ = 0.0f;
    coherence_doppler_hz_ = 0.0f;
    coherence_valid_ = false;
    // §RETX-PACING: trough-pacing / collapse-escape round state is per-connection.
    zero_progress_rounds_ = 0;
    retx_pace_hold_ms_ = 0;
    last_data_burst_end_valid_ = false;
    rebase_voice_event_seq_ = 0;
    rx_rebase_voice_seq_seen_ = -1;
    ladder_telemetry_active_ = false;
    // The connect-SNR pool is per-session (its entry horizon IS the
    // handshake scope); the defer one-shot re-arms for the next handshake.
    connect_snr_pool_.clear();
    setDisconnectTeardownActive(false);
    emitFailedMessageRecords(failed_message_records);
    LOG_MODEM(DEBUG, "Connection: Full reset");
}

} // namespace protocol
} // namespace ultra
