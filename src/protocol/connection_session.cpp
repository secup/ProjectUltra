// Connection - session lifecycle: connect/accept/reject/disconnect/abort, handshake
// confirmation, handshake/turn/disconnect timing, enterConnected/enterDisconnected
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

// =============================================================================
// CONNECTION CONTROL
// =============================================================================

bool Connection::connect(const std::string& remote_call) {
    if (state_ != ConnectionState::DISCONNECTED) {
        LOG_MODEM(WARN, "Connection: Cannot connect, state=%s",
                  connectionStateToString(state_));
        return false;
    }

    if (local_call_.empty()) {
        LOG_MODEM(ERROR, "Connection: Local callsign not set");
        return false;
    }

    remote_call_ = sanitizeCallsign(remote_call);
    if (remote_call_.empty() || !isValidCallsign(remote_call_)) {
        LOG_MODEM(ERROR, "Connection: Invalid remote callsign: %s", remote_call.c_str());
        return false;
    }

    outbound_forced_modulation_ = Modulation::AUTO;
    outbound_forced_code_rate_ = CodeRate::AUTO;

    LOG_MODEM(INFO, "Connection: Connecting to %s (starting with PING probe)", remote_call_.c_str());

    // Use current connect_waveform_ (can be pre-set via setInitialConnectWaveform)
    // Notify the modem of the waveform to use
    if (on_connect_waveform_changed_) {
        on_connect_waveform_changed_(connect_waveform_);
    }

    // Start with PROBING state - send PING for fast presence check
    state_ = ConnectionState::PROBING;
    ping_retry_count_ = 0;
    probe_defer_ms_ = 0;
    timeout_remaining_ms_ = pingTimeoutMsForCurrentProfile() + pingRetryJitterMs();  // first retry jittered too
    stats_.connects_initiated++;

    // Send PING (modem will generate preamble + "ULTR")
    if (on_ping_tx_) {
        LOG_MODEM(INFO, "Connection: Sending PING via %s",
                  waveformModeToString(connect_waveform_));
        on_ping_tx_();
    } else {
        // Fallback: no ping callback, send CONNECT directly
        LOG_MODEM(WARN, "Connection: No ping callback, sending CONNECT directly");
        sendFullConnect();
    }

    return true;
}

void Connection::acceptCall() {
    if (state_ != ConnectionState::DISCONNECTED || pending_remote_call_.empty()) {
        LOG_MODEM(WARN, "Connection: No pending call to accept");
        return;
    }

    remote_call_ = pending_remote_call_;
    pending_remote_call_.clear();

    negotiated_mode_ = negotiateMode(remote_capabilities_, remote_preferred_);

    // Check if initiator forced specific modes (0xFF = AUTO, else forced)
    Modulation rec_mod;
    CodeRate rec_rate;

    // Use centralized algorithm from waveform_selection.hpp. #58: the selection value
    // is basis-corrected (fade-effective reading vs dial-calibrated anchors). Increment
    // 3: snr_db is the connect-SNR-pool aggregate (clustered dB-mean of the handshake's data-aided readings — same population the
    // +5 basis was calibrated on, so the basis composes unchanged and is applied ONCE,
    // downstream).
    const float snr_db = rateSelectionSnrDb();
    // Increment 4: entry-pick fading is pooled like the SNR (single-frame fading
    // scatters 0.24-0.74 across the 0.65 boundary at Watterson Good).
    const float entry_fading_raw = rateSelectionFadingIndex();
    // Entry classification shrinkage — same rationale as handleConnect (see the
    // helper's provenance comment).
    const float entry_fading = connection_policy::entryClassificationFadingIndex(
        entry_fading_raw,
        connect_snr_pool_.effectiveCount(
            connectSnrPoolTcMs(), /*handshake_only=*/true,
            /*max_age_ms=*/UINT64_MAX));
    const bool accept_snr_data_aided = rateSelectionSnrDataAided();
    const float accept_selection_snr_db =
        connection_policy::connectSelectionSnrDb(snr_db, entry_fading,
                                                 accept_snr_data_aided,
                                                 physical_channel_mean_db_,
                                                 physical_channel_n_,
                                                 physical_channel_spread_db_);
    recommendDataMode(accept_selection_snr_db, negotiated_mode_, rec_mod, rec_rate, entry_fading);

    // Bootstrap safety: the connect-time reading can overestimate first OFDM frame
    // quality (it is the data-aided fade-averaged estimate).
    if (isOFDMMode(negotiated_mode_) && entryRateCapsApply()) {
        CodeRate capped = capInitialOFDMRate(accept_selection_snr_db, entry_fading, rec_rate, rec_mod);
        if (capped != rec_rate) {
            LOG_MODEM(INFO, "Connection: Bootstrap cap %s -> %s for initial OFDM setup (SNR=%.1f (%s), fading=%.2f)",
                      codeRateToString(rec_rate), codeRateToString(capped), snr_db,
                      snrSourceToString(measured_snr_source_), entry_fading);
            rec_rate = capped;
        }
    }

    const EnvironmentForcedDataProfile environment_force =
        forcedDataProfileFromEnvironment();
    if (environment_force.malformed) {
        LOG_MODEM(ERROR,
                  "Connection: malformed ULTRA_FORCE_DATA_MOD/RATE profile on "
                  "manual accept; ignoring the environment override as one unit");
    }
    const Modulation environment_forced_mod = environment_force.modulation;
    const CodeRate environment_forced_rate = environment_force.code_rate;
    const bool environment_forced_rung = environment_force.forced();

    // Experiment knob: ULTRA_MAX_OFDM_RATE caps both the initial selection AND the
    // adaptive climb at the given code rate (stronger FEC -> fewer drop-on-timeout
    // cascades). No-op when the env is unset.
    if (const char* env = std::getenv("ULTRA_MAX_OFDM_RATE")) {
        const std::string s(env);
        const CodeRate cap = (s == "R1_2" || s == "r1_2") ? CodeRate::R1_2
                           : (s == "R2_3" || s == "r2_3") ? CodeRate::R2_3
                           : (s == "R3_4" || s == "r3_4") ? CodeRate::R3_4
                           : CodeRate::AUTO;  // anything else = no cap (AUTO sentinel)
        if (cap != CodeRate::AUTO && rec_rate > cap) {
            LOG_MODEM(INFO, "Connection: ULTRA_MAX_OFDM_RATE cap %s -> %s",
                      codeRateToString(rec_rate), codeRateToString(cap));
            rec_rate = cap;
        }
    }

    // ULTRA_FORCE_DATA_* is an exact operator profile, while MAX is only an
    // automatic-selector ceiling.  The exact profile has the same final precedence as
    // serialized CONNECT force fields below.  Re-apply only the valid forced halves so
    // a partial force retains the automatically resolved complementary field.
    if (environment_forced_mod != Modulation::AUTO) {
        rec_mod = environment_forced_mod;
    }
    if (environment_forced_rate != CodeRate::AUTO) {
        rec_rate = environment_forced_rate;
    }

    // Preserve the automatic selector's belief separately from the conservative
    // physical first-group cap.  A forced operator rung below replaces this seed.
    const uint8_t automatic_latent_seed_rung =
        isOFDMMode(negotiated_mode_)
            ? coherentRungIndexFor(rec_mod, rec_rate)
            : kRungIdxNone;

    // Keep manual-accept and auto-accept bootstrap behavior identical.  This is
    // intentionally before the forced-mode overrides below: an operator probing
    // an exact rung still gets the requested modulation/rate unchanged.
    const auto authority_entry = capRxAuthorityInitialRung(
        rec_mod, rec_rate, entryRateCapsApply(),
        environment_forced_rung);
    if (authority_entry.mod != rec_mod || authority_entry.rate != rec_rate) {
        LOG_MODEM(INFO,
                  "Connection: RX-AUTHORITY measured-entry probe %s %s -> QPSK R1/2 "
                  "(first coherent group owns the next decision)",
                  modulationToString(rec_mod), codeRateToString(rec_rate));
        rec_mod = authority_entry.mod;
        rec_rate = authority_entry.rate;
    }

    if (pending_forced_modulation_ != Modulation::AUTO) {
        // Initiator forced a specific modulation - honor it
        rec_mod = pending_forced_modulation_;
        LOG_MODEM(INFO, "Connection: Using FORCED modulation %s from initiator",
                  modulationToString(rec_mod));
    }

    if (pending_forced_code_rate_ != CodeRate::AUTO) {
        // Initiator forced a specific code rate - honor it
        rec_rate = pending_forced_code_rate_;
        LOG_MODEM(INFO, "Connection: Using FORCED code rate %s from initiator",
                  codeRateToString(rec_rate));
    }

    // What the negotiated waveform carries (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT).
    if (const Modulation carried = connection_policy::committedModulationFor(negotiated_mode_, rec_mod);
        carried != rec_mod) {
        LOG_MODEM(WARN, "Connection: %s is not carried on %s; committing %s",
                  modulationToString(rec_mod), waveformModeToString(negotiated_mode_),
                  modulationToString(carried));
        rec_mod = carried;
    }

    const bool forced_rung =
        environment_forced_rung ||
        pending_forced_modulation_ != Modulation::AUTO ||
        pending_forced_code_rate_ != CodeRate::AUTO;
    latent_bootstrap_rung_ =
        isOFDMMode(negotiated_mode_)
            ? (forced_rung
                   ? coherentRungIndexFor(rec_mod, rec_rate)
                   : automatic_latent_seed_rung)
            : kRungIdxNone;

    // Pick negotiated CW count (honor initiator's forced value, else auto).
    // Computed BEFORE building CONNECT_ACK so the embedded byte and the
    // initiator's view match what we'll actually use locally.
    int negotiated_cw = (pending_forced_cw_count_ != 0)
        ? v2::sanitizeFixedFrameCodewords(pending_forced_cw_count_)
        : connection_policy::recommendCWCountForChannel(
              rec_mod, rec_rate, negotiated_mode_, entry_fading, snr_db);

    // Clear pending forced modes
    pending_forced_modulation_ = Modulation::AUTO;
    pending_forced_code_rate_ = CodeRate::AUTO;
    pending_forced_cw_count_ = 0;

    LadderRungId rung_id = LadderRungId::UNKNOWN;
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        rung_id = connection_policy::rungForMCDPSKConfig(
            rec_mod, config_.mc_dpsk_num_carriers,
            config_.mc_dpsk_samples_per_symbol, negotiated_cw).id;
    } else if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        rung_id = LadderRungId::OFDM_CHIRP;
    } else if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        rung_id = LadderRungId::OFDM_NARROW;
    }

    // ULTRA_FRAME_CW env override (sweep knob): pins the cw count per frame in
    // [kMinFixedFrameCodewords, kMaxFixedFrameCodewords]. Unset = the negotiated value.
    if (const char* env = std::getenv("ULTRA_FRAME_CW")) {
        const int v = std::atoi(env);
        if (v >= v2::kMinFixedFrameCodewords && v <= v2::kMaxFixedFrameCodewords) {
            LOG_MODEM(INFO, "Connection: ULTRA_FRAME_CW override %d -> %d",
                      negotiated_cw, v);
            negotiated_cw = v;
        }
    }

    // Set our local data mode immediately.
    applyDataMode(rec_mod, rec_rate, negotiated_cw, rung_id);

    LOG_MODEM(INFO, "Connection: Accepting call from %s (waveform=%s, data=%s %s, cw=%d)",
              remote_call_.c_str(), waveformModeToString(negotiated_mode_),
              modulationToString(data_modulation_), codeRateToString(data_code_rate_),
              data_frame_cw_count_);

    // CONNECT_ACK wire bytes: the pool aggregates (always fresh at this instant by
    // construction — never the stale sentinel). SNR and fading get the SAME treatment so the
    // initiator's display shows the values that actually drove this pick.
    auto ack = v2::ConnectFrame::makeConnectAck(local_call_, remote_call_,
                                                 static_cast<uint8_t>(negotiated_mode_),
                                                 data_modulation_, data_code_rate_,
                                                 snr_db, entry_fading,
                                                 static_cast<uint8_t>(data_frame_cw_count_),
                                                 rung_id);
    if (forced_rung) {
        ack.flags |= v2::Flags::CONNECT_FORCED_PROFILE;
    }
    ack.tx_release_10ms = txRelease10ms();
    Bytes ack_data = ack.serialize();
    connect_ack_frame_ = ack_data;
    const uint32_t responder_handshake_failsafe_ms = responderHandshakeFailSafeMs();

    LOG_MODEM(INFO, "Connection: Sending CONNECT_ACK (%zu bytes, SNR=%.1f dB (%s))",
              ack_data.size(), snr_db, snrSourceToString(measured_snr_source_));
    transmitFrame(ack_data);

    // We are the responder - we received CONNECT and are sending CONNECT_ACK
    is_initiator_ = false;
    handshake_confirmed_ = false;  // Responder waits for first frame to confirm
    responder_handshake_wait_ms_ = responder_handshake_failsafe_ms;

    // A manual modulation/rate request is an operator experiment, not permission for
    // the automatic controller to move away from it.  Pass the gate through connected
    // entry so it is established before the application's on_connected callback.
    enterConnected(/*automatic_rate_allowed=*/!forced_rung);

    // Notify application of initial data mode (LOCAL reading — responder pick;
    // entry_fading = the pooled value that drove the pick)
    notifyDataModeChanged(snr_db, entry_fading, /*snr_is_wire=*/false);
}

void Connection::rejectCall() {
    if (pending_remote_call_.empty()) {
        return;
    }

    LOG_MODEM(INFO, "Connection: Rejecting call from %s", pending_remote_call_.c_str());

    auto nak = v2::ConnectFrame::makeConnectNak(local_call_, pending_remote_call_);
    Bytes nak_data = nak.serialize();

    LOG_MODEM(INFO, "Connection: Sending CONNECT_NAK (%zu bytes)", nak_data.size());
    transmitFrame(nak_data);

    pending_remote_call_.clear();
}

bool Connection::isDisconnectTeardownWireFrame(const Bytes& frame_data) {
    const auto header = v2::parseHeader(frame_data);
    return header.valid && header.seq == v2::DISCONNECT_SEQ &&
           (header.type == v2::FrameType::DISCONNECT ||
            header.type == v2::FrameType::ACK);
}

bool Connection::isAllowedDisconnectTeardownRx(
    const v2::HeaderInfo& header) const {
    if (!header.valid || header.seq != v2::DISCONNECT_SEQ) {
        return false;
    }
    if (header.type == v2::FrameType::DISCONNECT) {
        return true;  // duplicate request or crossed close
    }
    return state_ == ConnectionState::DISCONNECTING &&
           header.type == v2::FrameType::ACK;
}

void Connection::setDisconnectTeardownActive(bool active) {
    if (disconnect_teardown_active_ == active) {
        return;
    }

    disconnect_teardown_active_ = active;
    if (active) {
        // Connection::tick is egress-exclusive during grace, but application and
        // decoder callbacks can arrive between ticks.  Detach any half-built DATA
        // request now; the wire gate below then makes the quarantine exhaustive.
        burst_mode_active_ = false;
        burst_tx_buffer_.clear();
        staged_timeout_batch_.clear();
        tone_ack_group_complete_context_ = false;
        rx_level_verdict_pending_for_group_ = false;
        tone_ack_alc_group_context_ = false;
        tone_ack_group_has_decoded_data_context_ = false;
        deferred_file_refill_ = false;
        deferred_fragment_refill_ = false;
        file_cancel_confirm_pending_ = false;
        LOG_MODEM(INFO,
                  "Connection: disconnect teardown ACTIVE — control-only RX and "
                  "close-only egress required");
    } else {
        LOG_MODEM(DEBUG, "Connection: disconnect teardown cleared");
    }

    if (on_disconnect_teardown_) {
        on_disconnect_teardown_(active);
    }
}

void Connection::disconnect() {
    if (state_ == ConnectionState::DISCONNECTED) {
        return;
    }

    // A connect attempt that has not reached CONNECTED is cancelled outright: there is no peer
    // session to close. PROBING (the PING phase) was missing here, so a host that hung up or
    // sent DISCONNECT while we were still pinging left the retries running and every later
    // CONNECT refused (GitHub #38).
    if (state_ == ConnectionState::CONNECTING || state_ == ConnectionState::PROBING) {
        enterDisconnected("Cancelled");
        return;
    }

    if (state_ == ConnectionState::CONNECTED) {
        LOG_MODEM(INFO, "Connection: Disconnecting from %s", remote_call_.c_str());
        // BUG-CLOSE-DURING-UNCONFIRMED-UPCROSS: a close that starts while this end's up-crossing
        // is unconfirmed (the peer, which commanded it, has not yet heard OFDM from us) goes back
        // to MC-DPSK at the rung the session left. The peer's PRIMARY decoder is still MC-DPSK
        // there: OFDM copies reached only its listener, and their shared chirp sent its MC-DPSK
        // decoder into long failed decodes that swallowed the robust copy - the peer's host never
        // learned the session ended (a host closes as soon as its data is acknowledged, and that
        // ACK can carry the up-crossing command). Every
        // copy, its retry timing and the ACK then follow the waveform both stations decode.
        ControlEvent close_start;
        close_start.kind = ControlKind::DisconnectStart;
        if (planControlTx(linkFacts(), close_start).revert_up_crossing) {
            const int rung = connection_policy::mcDpskRungIndexFor(probation_.returnMod());
            if (rung >= 0 &&
                applyWaveformCrossing(connection_policy::encodeMcDpskRungCommand(rung),
                                      "close before the peer heard the up-crossing")) {
                // A down-crossing lands on ROBUST_MID; the peer's primary still runs the rung the
                // session left, so the close goes out at that constellation.
                const Modulation back_to = probation_.returnMod();
                endCrossingProbe();
                applyMcDpskTxModulation(back_to, "close before the peer heard the up-crossing");
            }
        }

        auto disc = v2::ControlFrame::makeDisconnect(local_call_, remote_call_);
        close_.disconnect_frame = disc.serialize();

        // Publish/quarantine the close phase before handing bytes to a host callback.
        // Host transports are allowed to loop a decoded ACK back synchronously; the
        // old queue-first ordering would then see CONNECTED and misroute the sentinel
        // ACK through the DATA ARQ before DISCONNECTING was assigned.
        state_ = ConnectionState::DISCONNECTING;
        timeout_remaining_ms_ = disconnectHardTimeoutMs();
        close_.retry_count = 0;
        close_.retransmit_ms = disconnectRetryIntervalMs();
        setDisconnectTeardownActive(true);
        stats_.disconnects++;
        LOG_MODEM(INFO, "Connection: Sending DISCONNECT (%zu bytes)", close_.disconnect_frame.size());
        transmitFrame(close_.disconnect_frame);
        if (state_ != ConnectionState::DISCONNECTING) {
            return;  // A synchronous host loopback already completed the close.
        }
        LOG_MODEM(INFO,
                  "Connection: DISCONNECT retry armed at %ums from queue "
                  "(control_keydown=%ums, timeout=%ums)",
                  close_.retransmit_ms, disconnectControlKeydownMs(),
                  timeout_remaining_ms_);
    }
}

// Hard abort (host ABORT, or the host went away): stop every transmission and retry, and return to
// DISCONNECTED now, in any state, without the DISCONNECT handshake. The peer's own timeouts end its
// side. After this a CONNECT is accepted immediately (GitHub #38: only a restart recovered the TNC).
void Connection::abort() {
    abortTxNow();
    if (state_ != ConnectionState::DISCONNECTED) {
        LOG_MODEM(INFO, "Connection: Aborted in state %s", connectionStateToString(state_));
        enterDisconnected("Aborted");
    }
}

void Connection::abortTxNow() {
    const bool aborting_disconnect_teardown = disconnect_teardown_active_;
    const bool had_pending_payload =
        !queued_payloads_.empty() || !pending_tx_fragments_.empty() ||
        !outbound_message_tx_records_.empty() || arq_.getTxInFlightBytes() > 0;
    auto failed_message_records = detachOutboundMessageRecords();

    // Cancel all outbound ARQ activity (data retransmit timers, delayed ACK repeats,
    // delayed SACK, in-flight TX slots) while preserving RX reassembly state.
    arq_.abortPendingTx();

    // Cancel pending local TX assembly/burst state.
    queued_payloads_.clear();
    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;
    burst_mode_active_ = false;
    burst_tx_buffer_.clear();
    arq_callback_defer_refill_ = false;
    deferred_file_refill_ = false;
    deferred_fragment_refill_ = false;
    deferred_arq_failure_abort_ = false;
    deferred_arq_failure_seq_valid_ = false;
    staged_timeout_batch_.clear();
    arq_tick_in_progress_ = false;

    // Cancel file TX if active. Keep RX file state untouched.
    queued_file_path_.reset();
    queued_file_order_ = 0;
    next_queued_operation_order_ = 1;
    if (file_transfer_.getState() == FileTransferState::SENDING) {
        file_transfer_.cancel();
    }

    // Cancel pending control-path retries/timeouts.
    mode_change_pending_ = false;
    mode_change_timeout_ms_ = 0;
    mode_change_retry_count_ = 0;
    desc_switch_full_anchor_pending_ = false;
    close_.reset();
    timeout_remaining_ms_ = 0;
    connect_retry_count_ = 0;
    connect_defer_ms_ = 0;
    ping_retry_count_ = 0;
    probe_defer_ms_ = 0;
    responder_handshake_wait_ms_ = 0;
    connect_ack_frame_.clear();

    // Stop transient connection attempts immediately.
    if (aborting_disconnect_teardown ||
        state_ == ConnectionState::PROBING ||
        state_ == ConnectionState::CONNECTING ||
        state_ == ConnectionState::DISCONNECTING) {
        emitFailedMessageRecords(failed_message_records);
        if (had_pending_payload && on_message_sent_) {
            on_message_sent_(false);
        }
        enterDisconnected("TX aborted");
        return;
    }

    // Connected state remains established; only outbound transfer is aborted.
    if (state_ == ConnectionState::CONNECTED) {
        emitFailedMessageRecords(failed_message_records);
        if (had_pending_payload && on_message_sent_) {
            on_message_sent_(false);
        }
    }

    LOG_MODEM(INFO, "Connection: TX abort applied (state=%s)",
              connectionStateToString(state_));
}

void Connection::setForcedFrameCodewords(int cw_count, bool forced) {
    cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    const uint8_t previous_forced_cw = config_.forced_cw_count;
    const bool logical_cw_changed = cw_count != data_frame_cw_count_;
    const bool force_policy_changed =
        forced && static_cast<uint8_t>(cw_count) != previous_forced_cw;
    if (!logical_cw_changed && !force_policy_changed) {
        return;
    }

    // This public operator/configuration API must not bypass applyDataMode() and
    // re-grid the ARQ window underneath a fragmented message. Reject the runtime
    // change while any DATA operation owns the current geometry. Startup calls
    // and clean file-group boundaries remain admissible.
    if (hasGeometryBoundDataOperation()) {
        LOG_MODEM(WARN,
                  "Connection: Refusing fixed-CW override %d while a DATA operation owns the current geometry",
                  cw_count);
        return;
    }

    if (forced) {
        // Operator override: initiator embeds in CONNECT.data_frame_cw_count
        // so responder honors and echoes via CONNECT_ACK. One-sided
        // propagation — caller only needs to set this on one peer.
        config_.forced_cw_count = static_cast<uint8_t>(cw_count);
    }
    // Note: !forced is the boot-time default path (host wiring up encoder/
    // decoder before connection). It MUST NOT touch config_.forced_cw_count
    // or every connect would advertise the default as a forced override
    // and bypass auto-pick on the responder.

    if (logical_cw_changed) {
        data_frame_cw_count_ = cw_count;
        config_.fixed_frame_codewords = cw_count;
    }

    const bool bounded_variable_mc_dpsk = usesBoundedVariableMCDPSKFrames();
    if (isOFDMMode(negotiated_mode_) || bounded_variable_mc_dpsk) {
        // Re-evaluate the ARQ's physical geometry and timing even when the
        // logical CW is unchanged.
        configureArqForCurrentDataMode();
    }

    LOG_MODEM(INFO, "Connection: Fixed data frame CW count set to %d", data_frame_cw_count_);
}

// Responder handshake confirmation (BUG-RESPONDER-HANDSHAKE-NEVER-CONFIRMS):
// the single site that flips a responder's handshake_confirmed_ and
// fires on_handshake_confirmed_() (→ the modem switches TX onto the negotiated OFDM
// data waveform instead of the handshake last-RX-waveform mirror). It must run on the
// burst path too, not only the classic onFrameReceived path: the descriptor-committed
// control plane carries no classic frames, so a burst-only session would never confirm
// and the responder's rare classic control TXs (frame NACKs) would go out as 3.1 s
// MC-DPSK DBPSK full-preamble frames.
// A CRC-valid post-CONNECT frame addressed to us and sourced by the established
// peer is equally hard evidence the initiator heard our CONNECT_ACK. A PHY sync or
// an empty/all-failed group is not: a duplicate MC-DPSK CONNECT can read as weak
// OFDM sync while the initiator is still waiting for the ACK.
bool Connection::isAuthoritativeResponderHandshakeFrame(
    const v2::HeaderInfo& header) const {
    if (!header.valid || local_call_.empty() || header.src_hash == 0 ||
        header.dst_hash != v2::hashCallsign(local_call_)) {
        return false;
    }

    // Handshake/probe traffic is not evidence that the initiator advanced into
    // the negotiated session. In particular, duplicate CONNECT proves the
    // opposite and must retain the cached ACK for the reactive replay path.
    switch (header.type) {
        case v2::FrameType::CONNECT:
        case v2::FrameType::CONNECT_ACK:
        case v2::FrameType::CONNECT_NAK:
        case v2::FrameType::PROBE:
        case v2::FrameType::PROBE_ACK:
            return false;
        default:
            break;
    }

    const uint32_t remote_call_hash =
        remote_call_.empty() ? 0 : v2::hashCallsign(remote_call_);
    const uint32_t pending_call_hash =
        pending_remote_call_.empty() ? 0 : v2::hashCallsign(pending_remote_call_);
    return (remote_hash_ != 0 && header.src_hash == remote_hash_) ||
           (pending_remote_hash_ != 0 && header.src_hash == pending_remote_hash_) ||
           (remote_call_hash != 0 && header.src_hash == remote_call_hash) ||
           (pending_call_hash != 0 && header.src_hash == pending_call_hash);
}

void Connection::maybeConfirmResponderHandshake(const char* evidence) {
    if (state_ != ConnectionState::CONNECTED || is_initiator_ || handshake_confirmed_) {
        return;
    }
    LOG_MODEM(INFO, "Connection: Handshake confirmed (%s)", evidence);
    // Authoritative peer traffic makes cached reactive CONNECT_ACK recovery
    // obsolete. Clear it before the callback so a re-entrant application cannot
    // observe or replay stale handshake bytes.
    connect_ack_frame_.clear();
    handshake_confirmed_ = true;
    responder_handshake_wait_ms_ = 0;
    if (on_handshake_confirmed_) {
        on_handshake_confirmed_();
    }
    // Initial data mode is already carried in CONNECT_ACK.
}

// Carrier sense for the handshake's retries (PING, CONNECT): keyed ourselves, the energy query, or a
// chirp the decoder locked within one CONNECT airtime - the peer's PING or CONNECT, whose body may
// still be on the air. The energy query alone is OFDM-only and reads idle for every handshake frame
// (the peer sits at the noise floor there), so on its own the retries' listen-before-talk
// would never hear the peer (BUG-SIMULTANEOUS-CALL-FADING).
bool Connection::handshakeChannelBusy() const {
    if (tx_active_provider_ && tx_active_provider_()) return true;
    if (channel_busy_query_ && channel_busy_query_()) return true;
    return rx_activity_query_ && rx_activity_query_(connectControlFrameAirtimeMs());
}

uint32_t Connection::connectRetryIntervalMs() const {
    const uint64_t control_ms = std::max<uint32_t>(1, connectControlFrameAirtimeMs());
    const uint64_t interval_ms =
        4ULL * control_ms +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);
    return static_cast<uint32_t>(std::min<uint64_t>(interval_ms, 0xFFFFFFFFull));
}

uint32_t Connection::responderHandshakeFailSafeMs() const {
    const uint64_t attempts = static_cast<uint64_t>(
        std::max(1, config_.connect_retries));
    const uint64_t initiator_retry_window_ms =
        attempts * static_cast<uint64_t>(connectRetryIntervalMs()) +
        static_cast<uint64_t>(connectControlFrameAirtimeMs());
    const uint64_t failsafe_ms = std::max<uint64_t>(
        RESPONDER_HANDSHAKE_FAILSAFE_MS,
        initiator_retry_window_ms);
    return static_cast<uint32_t>(std::min<uint64_t>(failsafe_ms, 0xFFFFFFFFull));
}

uint32_t Connection::dataTurnAckDiversityGuardMs(const v2::ControlFrame& ack) const {
    const uint32_t control_airtime_ms = currentControlFrameAirtimeMs();
    uint64_t guard_ms = static_cast<uint64_t>(control_airtime_ms / 2) +
                        connection_policy::kCarrierSenseSackCoalesceMs;

    const auto ack_payload = v2::NackPayload::decode(ack.payload);
    const bool ack_has_final = (ack.flags & v2::Flags::FINAL) != 0;
    const bool guard_half_duplex_repeat =
        ack_payload.cw_bitmap == 0 && !ack_has_final;
    const uint32_t repeat_tail_ms =
        selective_repeat_arq_policy::ackRepeatTailGuardMs(
            control_airtime_ms,
            arq_.getAckRepeatPeerBurstGuardMs(),
            arq_.getAckRepeatDelay(),
            arq_.getAckRepeatCount(),
            guard_half_duplex_repeat);
    if (repeat_tail_ms > 0) {
        guard_ms = std::max<uint64_t>(
            guard_ms,
            static_cast<uint64_t>(repeat_tail_ms) +
                connection_policy::kCarrierSenseSackCoalesceMs);
    }

    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(DATA_TURN_ACK_DIVERSITY_GUARD_FLOOR_MS, guard_ms),
        0xFFFFFFFFull));
}

uint32_t Connection::dataTurnConnectGuardMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(currentBurstAnchorAirtimeMs()) +
        static_cast<uint64_t>(currentControlFrameAirtimeMs()) +
        static_cast<uint64_t>(currentDataFrameAirtimeMs() / 2);
    return static_cast<uint32_t>(
        std::max<uint64_t>(DATA_TURN_CONNECT_GUARD_FLOOR_MS, guard_ms));
}

uint32_t Connection::dataTurnControlGuardMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(currentBurstAnchorAirtimeMs()) +
        static_cast<uint64_t>(currentControlFrameAirtimeMs());
    return static_cast<uint32_t>(
        std::max<uint64_t>(DATA_TURN_CONTROL_GUARD_FLOOR_MS, guard_ms));
}

uint32_t Connection::turnRequestHoldoffAfterDataMs() const {
    const uint64_t guard_ms =
        2ULL * static_cast<uint64_t>(dataTurnControlGuardMs()) +
        static_cast<uint64_t>(currentDataFrameAirtimeMs());
    return static_cast<uint32_t>(
        std::max<uint64_t>(TURN_REQUEST_HOLDOFF_FLOOR_MS, guard_ms));
}

// How long a station owed an exchange waits, hearing NOTHING from its peer, before it declares the
// link lost. Never past the sender's whole retry budget (every max_retries resend one full-window
// retransmission timeout apart, plus the first send): the sender cannot still be trying then. And
// no sooner than the longer of
//  - four retransmission rounds: by then a sender has taken its timeout fallbacks (an MC-DPSK
//    sender drops to the bottom rung on its second silent round) and resent there twice, and a
//    live receiver answers every burst it hears with a tone ACK; and
//  - kLinkLossSilenceFloorMs (180 s): longer than any total outage a session is known to ride out
//    (1-2.5 min 0 dB dips survive); an HF path silent both ways for 3 min
//    is gone for any operator.
// MC-DPSK 16-FSK-F (45 s RTO): 3 min. OFDM: 3 min.
uint32_t Connection::peerSilentLinkLostMs() const {
    const uint64_t rto = std::max<uint64_t>(
        arq_.ackTimeoutForFrameCount(std::max<size_t>(1, arq_.getWindowSize())),
        arq_.ackTimeoutForFrameCount(1));
    const uint64_t budget = static_cast<uint64_t>(arq_.getMaxRetries() + 1) * rto;
    constexpr uint64_t kLinkLossRounds = 4;
    constexpr uint64_t kLinkLossSilenceFloorMs = 180000;
    const uint64_t bound = std::min(budget, std::max(kLinkLossRounds * rto, kLinkLossSilenceFloorMs));
    return static_cast<uint32_t>(std::min<uint64_t>(bound, UINT32_MAX));
}

uint32_t Connection::turnRequestRetransmitMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(turnRequestHoldoffAfterDataMs()) +
        static_cast<uint64_t>(currentControlFrameAirtimeMs());
    // The request is not lost until its answer could have arrived: our TURN_REQUEST on the air
    // (a turn token goes behind a full anchor: dataTurnControlGuardMs, with the TX lead-in and
    // tail), the peer finding it (one full-anchor search window), its TURNOVER on the air the same
    // way, and us finding that. Retransmitting sooner keyed a duplicate request just as the
    // TURNOVER arrived; the peer re-asserted TURNOVER over our first DATA frame, which it then
    // missed, and every direction change cost a resend (TNC ping-pong, AWGN 10 dB: 15-19 s per
    // turn; BUG-TURN-REQUEST-RETRANSMIT-RACE).
    const uint64_t token_on_air_ms =
        static_cast<uint64_t>(connection_policy::kDefaultTxLeadInMs) +
        static_cast<uint64_t>(dataTurnControlGuardMs()) +
        static_cast<uint64_t>(connection_policy::kDefaultTxTailMs);
    const uint64_t round_trip_ms =
        2ULL * (token_on_air_ms +
                static_cast<uint64_t>(connection_policy::kFullAnchorSearchWindowMs));
    // The waveform's own round trip for one frame and its answer, as the ARQ times it: on MC-DPSK
    // a turn token is 2.3 s on the air and is found ~6 s after it ends (the receiver tries the
    // session rung's span first), so the OFDM search window above is far short. With a 10 s
    // retransmit against an ~18 s round trip the request and the TURNOVER collided in lock step
    // and the turn never changed (TNC ping-pong, AWGN 0 dB, 400 s).
    // Only where the ARQ has a one-frame timeout (MC-DPSK's table). Wideband OFDM's ARQ timeout is
    // the whole window's burst round trip (44.8 s at window 16): a lost TURN_REQUEST after a bulk
    // waited that long for its retry (TNC bulk_then_short, ITU Good 15 dB: 61.6 s for 30 bytes),
    // when its round trip is the token exchange above.
    // Narrowband keeps the ARQ term: its tokens' round trip is not measured without it.
    const bool arq_timeout_is_one_frame =
        arq_.hasPerFrameCountTimeouts() || negotiated_mode_ != WaveformMode::OFDM_CHIRP;
    const uint64_t arq_round_trip_ms =
        arq_timeout_is_one_frame ? static_cast<uint64_t>(arq_.ackTimeoutForFrameCount(1)) : 0;
    return static_cast<uint32_t>(std::max<uint64_t>(
        {static_cast<uint64_t>(TURN_REQUEST_RETRANSMIT_FLOOR_MS), guard_ms, round_trip_ms,
         arq_round_trip_ms}));
}

// One control frame and its answer on the robust waveform (MC-DPSK at the dual-listen listener's
// geometry: 8 carriers, 1024 samples/symbol, ModemEngine::transmit's robust_once): each is a dual
// chirp plus one codeword on the air (TX lead-in and tail around it), the receiver finds and decodes
// each within about its own airtime again, and the same turnaround margin as the MC-DPSK ACK
// timeout (computeMCDPSKAckTimeoutMs). 16-FSK-F: ~4.9 s per frame, ~22 s round trip.
uint32_t Connection::robustControlRoundTripMs(Modulation mod) const {
    // The constellation ModemEngine falls back to when the plan names none (ROBUST_MID's).
    if (!isMcDpskModulation(mod)) {
        mod = connection_policy::ladderRungForId(LadderRungId::ROBUST_MID).modulation;
    }
    const auto timing = connection_policy::mcDpskFrameTiming(mod, 8, 1024, 1);
    const uint64_t frame_on_air_ms =
        static_cast<uint64_t>(connection_policy::kDefaultTxLeadInMs) +
        static_cast<uint64_t>(connection_policy::kMCDPSKDualChirpPreambleMs) +
        static_cast<uint64_t>(timing.ack_ms) +
        static_cast<uint64_t>(connection_policy::kDefaultTxTailMs);
    constexpr uint64_t kTurnaroundMarginMs = 3000;
    return static_cast<uint32_t>(std::min<uint64_t>(
        4ULL * frame_on_air_ms + kTurnaroundMarginMs, 0xFFFFFFFFull));
}

uint32_t Connection::turnRequestAckEmbeddedRetransmitMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(turnRequestRetransmitMs()) +
        static_cast<uint64_t>(dataTurnControlGuardMs());
    return static_cast<uint32_t>(
        std::min<uint64_t>(guard_ms, 0xFFFFFFFFull));
}

uint32_t Connection::fileCancelTxGuardMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(dataTurnControlGuardMs()) +
        2ULL * static_cast<uint64_t>(currentDataFrameAirtimeMs());
    return static_cast<uint32_t>(
        std::max<uint64_t>(FILE_CANCEL_TX_GUARD_FLOOR_MS, guard_ms));
}

uint32_t Connection::fileCancelConfirmDataGuardMs() const {
    const uint64_t guard_ms =
        static_cast<uint64_t>(dataTurnControlGuardMs()) +
        static_cast<uint64_t>(currentDataFrameAirtimeMs());
    return static_cast<uint32_t>(
        std::max<uint64_t>(FILE_CANCEL_CONFIRM_DATA_GUARD_FLOOR_MS, guard_ms));
}

uint32_t Connection::modeChangeRetryMs() const {
    // RATIOMETRIC control-exchange round trip at the CURRENT waveform:
    // MODE_CHANGE and its ACK are single control frames — anchor + ctl airtime each
    // way + SACK coalesce — NOT a data-burst object. arq_.getAckTimeout(), the unified
    // multi-frame BURST deadline, is 3-4x larger and scales with the ARQ window, so
    // retries spaced by it would burn tens of seconds per transfer waiting on
    // MODE_CHANGE alone. dataTurnControlGuardMs derives from the current
    // mode's anchor/control airtimes, so this scales with waveform automatically
    // (MC-DPSK control is slower -> longer timer, by construction).

    // Airtime-only RTT (2x anchor+ctl + coalesce) under-budgets the real exchange:
    // USB/CoreAudio buffering and decode scheduling are material on a half-duplex
    // control round.  But borrowing arq_.getAckTimeout() is the opposite error: that
    // scalar is sized for the ENTIRE current DATA window (44.75 s at QPSK R2/3,
    // window 16), although MODE_CHANGE and ACK are each one hardened 1-CW control
    // frame. fixed_default_03 measured exactly that coupling: key-up at 317.337 s,
    // retry at 362.098 s, while the peer had sent all ACK copies by 324.931 s.
    const uint64_t control_round_trip_ms =
        2ULL * static_cast<uint64_t>(dataTurnControlGuardMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);

    // Wide OFDM already has a field-proven one-physical-frame timing policy with
    // the required audio/decode margin and an 8 s floor.  Evaluate that policy at
    // the actual control profile (QPSK/DQPSK R1/4, one frame, one CW), rather than
    // at the current DATA modulation/rate/window.  At the production QPSK control
    // geometry this is 8,000 ms: safely above the observed 3.85-5.06 s key-up->ACK
    // decode paths, yet 5.6x shorter than the unrelated 44.75 s DATA-window scalar.
    uint64_t control_decode_floor_ms = control_round_trip_ms;
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        const Modulation control_mod =
            wideOFDMControlModulationForData(data_modulation_);
        control_decode_floor_ms = connection_policy::computeWideOFDMAckTimeoutMs(
            control_mod,
            CodeRate::R1_4,
            /*window_size=*/1,
            connection_policy::kCarrierSenseSackCoalesceMs,
            /*ack_repeat_count=*/1,
            /*cw_count=*/1);
    } else {
        // Narrow OFDM and MC-DPSK retain their separately-derived DATA deadline;
        // this fix is deliberately scoped to the measured wide-OFDM transaction.
        control_decode_floor_ms =
            std::max<uint64_t>(control_decode_floor_ms, arq_.getAckTimeout());
    }

    // A lost transaction is fade-conditioned.  Space the sender's next REQUEST
    // by at least one coherence interval, capped by the existing 8 s trough-pacing
    // engineering bound so an implausibly slow/noisy estimate cannot recreate the
    // old multi-tens-of-seconds freeze.  Standard Good/Moderate/Poor design Dopplers
    // yield Tc=4230/846/423 ms, all already covered by the 8 s control floor.
    const float retry_doppler_hz = connection_policy::retxTroughDopplerHz(
        coherence_doppler_hz_, fading_index_, coherence_score_, coherence_valid_);
    const uint32_t coherence_ms = connection_policy::coherenceTimeMsForDoppler(
        retry_doppler_hz);
    const uint64_t decorrelation_floor_ms = std::min<uint32_t>(
        coherence_ms, connection_policy::kRetxTroughDeferAbsCapMs);

    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max({control_round_trip_ms,
                  control_decode_floor_ms,
                  decorrelation_floor_ms}),
        0xFFFFFFFFull));
}

uint32_t Connection::disconnectControlKeydownMs() const {
    // Conservative full-control key-down: negotiated full anchor + hardened
    // control waveform, plus the sample-exact ModemEngine lead/tail wrapper.
    // dataTurnControlGuardMs() is millisecond-rounded, so the combined value is a
    // safe upper bound rather than a claim about the final sample count.
    const uint64_t guard_samples = connection_policy::txPostProcessGuardSamples();
    const uint64_t keyed_ms =
        static_cast<uint64_t>(dataTurnControlGuardMs()) +
        connection_policy::sampleDurationCeilMs(guard_samples);
    return static_cast<uint32_t>(std::min<uint64_t>(keyed_ms, 0xFFFFFFFFull));
}

uint32_t Connection::disconnectRetryIntervalMs() const {
    // Scope the measured repair to wide OFDM.  computeWideOFDMAckTimeoutMs()
    // already includes the complete anchored request from queue-time, the ACK
    // path, and decode/audio margin; adding disconnectControlKeydownMs() again
    // would double-count our request airtime.  Do not inherit the MODE_CHANGE env
    // pin: that knob is an A/B override for a different transaction.
    // Every waveform: a retry is not due before the request's answer could have arrived - our
    // DISCONNECT on the air, the peer finding and decoding it, its ACK on the air, us finding that
    // (turnRequestRetransmitMs: two full-anchor control frames and two search windows, the same
    // exchange). Non-OFDM sessions used a fixed 5 s: an MC-DPSK control frame is 2.3-4.9 s on the
    // air, so every retry keyed over the peer's ACK - 18 of 18 MC-DPSK closes needed a retry and
    // most timed out unacknowledged (BUG-DISCONNECT-TIMING-NON-OFDM).
    const uint64_t control_round_trip_ms =
        2ULL * static_cast<uint64_t>(disconnectControlKeydownMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        const uint64_t exchange_ms =
            std::max<uint64_t>(control_round_trip_ms, turnRequestRetransmitMs());
        return static_cast<uint32_t>(std::min<uint64_t>(
            std::max<uint64_t>(exchange_ms, DISCONNECT_RETRANSMIT_FLOOR_MS), 0xFFFFFFFFull));
    }

    const Modulation control_mod =
        wideOFDMControlModulationForData(data_modulation_);
    const uint64_t physical_deadline_ms =
        connection_policy::computeWideOFDMAckTimeoutMs(
            control_mod, CodeRate::R1_4, /*window_size=*/1,
            connection_policy::kCarrierSenseSackCoalesceMs,
            /*ack_repeat_count=*/1, /*cw_count=*/1);
    const float retry_doppler_hz = connection_policy::retxTroughDopplerHz(
        coherence_doppler_hz_, fading_index_, coherence_score_, coherence_valid_);
    const uint64_t decorrelation_floor_ms = std::min<uint32_t>(
        connection_policy::coherenceTimeMsForDoppler(retry_doppler_hz),
        connection_policy::kRetxTroughDeferAbsCapMs);

    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max({physical_deadline_ms, control_round_trip_ms,
                  decorrelation_floor_ms,
                  static_cast<uint64_t>(DISCONNECT_RETRANSMIT_FLOOR_MS)}),
        0xFFFFFFFFull));
}

uint32_t Connection::disconnectResponderGraceMs() const {
    // Every waveform (a fixed 5 s outside OFDM ended the grace before the initiator's first MC-DPSK
    // retry could arrive).
    // Stay receptive through every retry that can still retain a complete response
    // window under the initiator's hard timeout.  A due retry may be held by CCA/TX
    // activity beyond its nominal +8/+16 s slot without spending retry budget.  The
    // latest legal queue point is therefore just before (hard_timeout - R), not N*R.
    // Size to the larger boundary, then retain one complete control key-down margin.
    const uint64_t retry_ms = disconnectRetryIntervalMs();
    const uint64_t nominal_last_retry_ms =
        static_cast<uint64_t>(disconnectUsefulRetryCount()) * retry_ms;
    const uint64_t hard_timeout_ms = disconnectHardTimeoutMs();
    const uint64_t latest_deferred_retry_ms =
        hard_timeout_ms > retry_ms ? hard_timeout_ms - retry_ms : 0ULL;
    const uint64_t grace_ms =
        std::max(nominal_last_retry_ms, latest_deferred_retry_ms) +
        static_cast<uint64_t>(disconnectControlKeydownMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);
    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(grace_ms, DISCONNECT_GRACE_LEGACY_MS),
        0xFFFFFFFFull));
}

uint32_t Connection::disconnectAckRetransmitMs() const {
    // Every waveform (a fixed 2 s outside OFDM queued the next copy behind a 2.3-4.9 s MC-DPSK ACK).
    // Never queue a proactive copy before the preceding full ACK can clear the
    // audio play-head. Only two proactive copies are sent; after that the
    // responder stays silently receptive for a duplicate DISCONNECT, avoiding an
    // ACK train phase-locked with the initiator's retry.
    const uint64_t repeat_ms =
        static_cast<uint64_t>(disconnectControlKeydownMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);
    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(repeat_ms, DISCONNECT_ACK_RETRANSMIT_FLOOR_MS),
        0xFFFFFFFFull));
}

// The close's hard timeout: the configured one, stretched so the maximum number of retries each
// keeps a complete response window (on MC-DPSK a round trip is 12-15 s; 30 s left one retry).
uint32_t Connection::disconnectHardTimeoutMs() const {
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        return config_.disconnect_timeout_ms;  // the measured wide-OFDM policy (two 8 s retries)
    }
    const uint64_t retry_ms = disconnectRetryIntervalMs();
    const uint64_t needed = static_cast<uint64_t>(DISCONNECT_MAX_RETRIES + 1) * retry_ms +
                            static_cast<uint64_t>(disconnectControlKeydownMs());
    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(config_.disconnect_timeout_ms, needed), 0xFFFFFFFFull));
}

int Connection::disconnectUsefulRetryCount() const {
    const uint64_t retry_ms = disconnectRetryIntervalMs();
    uint64_t remaining_ms = disconnectHardTimeoutMs();
    int useful = 0;
    for (int i = 0; i < DISCONNECT_MAX_RETRIES; ++i) {
        if (remaining_ms <= retry_ms) {
            break;  // timeout wins a tie at the retry boundary
        }
        remaining_ms -= retry_ms;
        if (remaining_ms <= retry_ms) {
            break;  // no complete response window would remain
        }
        ++useful;
    }
    return useful;
}

int Connection::disconnectAckMaxProactiveRepeats() const {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        return DISCONNECT_ACK_MAX_PROACTIVE_REPEATS_CAP;
    }

    // A delayed proactive copy must finish before the peer can begin its next
    // request.  Budget full anchoring on both sides: a retained full-preamble
    // latch can make the first nominally-light ACK a full control waveform.
    const uint64_t retry_ms = disconnectRetryIntervalMs();
    const uint64_t repeat_ms = disconnectAckRetransmitMs();
    const uint64_t full_keydown_ms = disconnectControlKeydownMs();
    const uint64_t coalesce_ms =
        connection_policy::kCarrierSenseSackCoalesceMs;
    int allowed = 0;
    for (int copies = 1;
         copies <= DISCONNECT_ACK_MAX_PROACTIVE_REPEATS_CAP;
         ++copies) {
        const uint64_t latest_safe_finish_ms =
            static_cast<uint64_t>(copies) * repeat_ms +
            2ULL * full_keydown_ms + coalesce_ms;
        if (latest_safe_finish_ms >= retry_ms) {
            break;
        }
        allowed = copies;
    }
    return allowed;
}

// A random extra wait before each PING retry. Two stations that call each other at the same moment
// ran identical retry timers, so on half-duplex radios each PING went out while the other station
// was keyed for its own and neither ever heard the other (TNC: both "No response after 5 PINGs";
// BUG-SIMULTANEOUS-CALL-LOCKSTEP). Two PINGs collide while their offset is under w = one PING on
// the air plus T/R (~1.6 s). With a uniform extra wait over J on each side, a retry collides again
// with p ~ 1 - (1 - w/J)^2: J = 2.8 s gives p ~ 0.8. J = half the
// retry timeout (10 s on the 20 s profile) gives p ~ 0.3, four straight collisions ~1 %, for an
// average extra wait of J/2 per retry. Seeded per station (callsign hash and clock).
uint32_t Connection::pingRetryJitterMs() {
    return retryJitterMs(pingTimeoutMsForCurrentProfile() / 2u);
}

// Uniform 0..span_ms from this station's own generator (seeded from its clock and callsign): two
// stations retrying the same exchange drift apart instead of colliding in lockstep.
uint32_t Connection::retryJitterMs(uint32_t span_ms) {
    if (ping_jitter_rng_state_ == 0) {
        const uint64_t clock = static_cast<uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        ping_jitter_rng_state_ =
            (clock ^ (static_cast<uint64_t>(v2::hashCallsign(local_call_)) << 20)) | 1ULL;
    }
    // xorshift64*
    ping_jitter_rng_state_ ^= ping_jitter_rng_state_ >> 12;
    ping_jitter_rng_state_ ^= ping_jitter_rng_state_ << 25;
    ping_jitter_rng_state_ ^= ping_jitter_rng_state_ >> 27;
    const uint64_t r = ping_jitter_rng_state_ * 2685821657736338717ULL;
    return static_cast<uint32_t>((r >> 32) % (static_cast<uint64_t>(span_ms) + 1u));
}

uint32_t Connection::pingTimeoutMsForCurrentProfile() const {
    // DBPSK MC-DPSK PING/PONG detection has to wait through the same slower
    // training/ref energy check as CONNECT detection. Keeping the
    // standard timer unchanged avoids slowing normal retries while preventing
    // robust DBPSK probe retries from overlapping the following CONNECT.
    const bool robust_dbpsk_probe =
        connect_waveform_ == WaveformMode::MC_DPSK &&
        (config_.forced_modulation == Modulation::DBPSK ||
         config_.mc_dpsk_samples_per_symbol >= 1024);
    return robust_dbpsk_probe ? ROBUST_LOW_PING_TIMEOUT_MS : PING_TIMEOUT_MS;
}

void Connection::enterConnected(bool automatic_rate_allowed) {
    state_ = ConnectionState::CONNECTED;
    connected_time_ms_ = 0;
    turn_request_record_ = {};
    notePeerHeard();  // the handshake frame that got us here; never a previous session's silence
    // Per session: a previous session released half-open left these at >= 240 s, and the next
    // session this station answered was released on its first tick.
    responder_half_open_ms_ = 0;
    responder_quiet_ms_ = 0;
    file_transfer_.beginSession();  // the peer's transfer identities start over
    // The modem needs the session's two addresses to decode compact MC-DPSK DATA frames (their
    // CRC is seeded from them, mcdpsk_frame.hpp) and to rebuild the v2 frame it hands back.
    if (on_session_addresses_) {
        on_session_addresses_(v2::hashCallsign(local_call_), v2::hashCallsign(remote_call_));
    }
    resetAdaptiveDecisionState();
    // Message-object identity is scoped to ONE session, and the two ends do not
    // necessarily observe a teardown together — a peer that missed the DISCONNECT
    // would carry a stale delivered-set into the next session and suppress a real
    // message whose id got recycled. Clearing on session ENTRY closes that: whoever
    // saw the new handshake starts clean regardless of how the last one ended.
    delivered_message_object_ids_.clear();
    next_outbound_message_object_id_ = 1;
    latent_startup_probe_allowed_ = automatic_rate_allowed;
    staged_timeout_batch_.clear();
    arq_tick_in_progress_ = false;
    // The handshake spent (or never needed) its one pick-defer;
    // re-arm for the next handshake. Consulted only pre-CONNECT, so this is safe here.
    // Half-duplex INTERACTIVE (TNC/Winlink-B2F): the RESPONDER speaks first (the SID banner).
    // It does NOT need a pre-confirmed handshake to do so — the initiator proactively yields a
    // TURNOVER ~1.5 s after connect (see tick()), and receiving that TURNOVER is the responder's
    // "first valid frame" → it flips handshake_confirmed_ AND fires the modem-waveform switch
    // (onFrameReceived), both at the correct time, then handleTurnover makes it ISS. So the
    // responder enters as a normal IRS and the turn falls to it naturally.
    interactive_initiator_yield_done_ = false;
    interactive_yield_log_throttle_ms_ = 0;
    turn_.reset(/*local_holds=*/is_initiator_);
    resetDataTurnFairness();
    resetOfdmLadderState();  // per-connection rung, pacing and receiver-authority state
    // Waveform follow is per QSO, and only for a QSO the ladder picked (an operator pin holds the
    // waveform as it holds the rate).
    waveform_follow_allowed_ = automatic_rate_allowed;
    up_crossing_gate_.reset();
    rx_command_.reset();
    follow_fallback_spell_ = false;
    follow_fallback_age_ms_ = 0;
    ms_since_rx_burst_verdict_ = UINT64_MAX;
    rto_rounds_since_peer_ack_ = 0;
    rung_switch_unconfirmed_ = false;
    rung_switch_burst_sent_ = false;
    rx_steady_channel_ = false;
    peer_reports_steady_ = false;
    burst_obs_frame_tcv_.clear();
    recent_group_max_tcv_ = {{-1.0f, -1.0f, -1.0f}};
    recent_group_tcv_count_ = 0;
    escape_silence_hold_logged_ = false;
    probation_.reset();
    up_crossing_held_groups_ = -1;
    rx_follow_crater_streak_ = 0;
    resetFollowOfdmSpell();
    // Doppler-coherence verdict is per-connection: setChannelCoherence holds the last VALID
    // verdict while CONNECTED (BUG-DOPPLER-COHERENCE-MODECHANGE-WIPE), so it must start
    // invalid here or a previous connection's channel class would leak into this one.
    coherence_score_ = 0.0f;
    coherence_doppler_hz_ = 0.0f;
    coherence_valid_ = false;
    // Software-ALC receiver-side state is per-connection.
    rx_level_low_streak_ = 0;
    rx_level_clipped_ = false;
    rx_level_verdict_pending_for_group_ = false;
    tone_ack_alc_group_context_ = false;
    tone_ack_group_has_decoded_data_context_ = false;
    last_applied_mode_change_valid_ = false;  // MC dedup (fix 3) is session-scoped
    data_turn_tx_guard_ms_ = 0;
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = 0;
    file_cancel_rx_drain_ms_ = 0;
    clearFileCancelReassertion();
    file_cancel_confirm_pending_ = false;
    if (turn_.localHolds()) {
        armDataTurnTxGuard(dataTurnConnectGuardMs());
    }

    if (is_initiator_ || handshake_confirmed_) {
        responder_handshake_wait_ms_ = 0;
    } else if (responder_handshake_wait_ms_ == 0) {
        responder_handshake_wait_ms_ = responderHandshakeFailSafeMs();
    }

    arq_.setCallsigns(local_call_, remote_call_);
    deferred_arq_failure_abort_ = false;
    deferred_arq_failure_seq_valid_ = false;
    arq_.reset();
    configureArqForCurrentDataMode();

    LOG_MODEM(INFO, "Connection: Now CONNECTED to %s (mode=%s, data_turn=%s)",
              remote_call_.c_str(), waveformModeToString(negotiated_mode_),
              turn_.localHolds() ? "ISS" : "IRS");
    LOG_MODEM(DEBUG, "Connection: B2F-DBG connect state: is_initiator=%d local_data_turn=%d handshake_confirmed=%d interactive=%d",
              is_initiator_ ? 1 : 0, turn_.localHolds() ? 1 : 0,
              handshake_confirmed_ ? 1 : 0, half_duplex_interactive_ ? 1 : 0);

    if (on_mode_negotiated_) {
        on_mode_negotiated_(negotiated_mode_);
    }

    if (on_connected_) {
        on_connected_();
    }

}

void Connection::enterDisconnected(const std::string& reason) {
    auto failed_message_records = detachOutboundMessageRecords();
    state_ = ConnectionState::DISCONNECTED;
    resetAdaptiveDecisionState();
    latent_bootstrap_rung_ = kRungIdxNone;  // no connect verdict may cross a QSO boundary
    staged_timeout_batch_.clear();
    arq_tick_in_progress_ = false;
    is_initiator_ = false;
    handshake_confirmed_ = false;
    burst_activity_ = BurstActivity{};  // clear the "incoming burst" GUI indicator
    setPhyMaskV1Negotiated(false);
    narrowband_override_ = WaveformMode::AUTO;  // Clear session-scoped narrowband override
    std::string old_remote = remote_call_;
    remote_call_.clear();
    pending_remote_call_.clear();
    outbound_forced_modulation_ = Modulation::AUTO;
    outbound_forced_code_rate_ = CodeRate::AUTO;
    mode_change_pending_ = false;
    desc_switch_full_anchor_pending_ = false;
    rebase_voice_event_seq_ = 0;
    rx_rebase_voice_seq_seen_ = -1;
    rx_authority_cmd_ = 0;
    tx_authority_last_obeyed_ = 0;
    rx_auth_clean_streak_ = 0;
    burst_obs_snr_db_ = -1.0f;
    burst_obs_fading_ = -1.0f;
    burst_obs_coh_valid_ = false;
    last_applied_mode_change_valid_ = false;  // MC dedup (fix 3) is session-scoped
    close_.resetCloser();
    timeout_remaining_ms_ = 0;
    close_.resetAnswering();
    burst_mode_active_ = false;
    burst_tx_buffer_.clear();
    rx_level_low_streak_ = 0;   // software-ALC: per-connection
    rx_level_clipped_ = false;
    rx_level_verdict_pending_for_group_ = false;
    tone_ack_alc_group_context_ = false;
    tone_ack_group_has_decoded_data_context_ = false;
    responder_handshake_wait_ms_ = 0;
    connect_ack_frame_.clear();
    turn_.reset(/*local_holds=*/false);
    resetDataTurnFairness();
    data_turn_tx_guard_ms_ = 0;
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = 0;
    file_cancel_rx_drain_ms_ = 0;
    clearFileCancelReassertion();
    file_cancel_confirm_pending_ = false;
    data_ladder_rung_id_ = LadderRungId::UNKNOWN;
    pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
    arq_callback_defer_refill_ = false;
    deferred_file_refill_ = false;
    deferred_fragment_refill_ = false;
    deferred_arq_failure_abort_ = false;
    deferred_arq_failure_seq_valid_ = false;
    arq_.reset();
    // SelectiveRepeatARQ::reset intentionally preserves negotiated geometry.
    // A session boundary does not: no transfer-scoped geometry may leak into
    // descriptor-less traffic in the next connection attempt.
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
    // Session boundary — nothing in the connect-SNR pool may leak
    // into the next handshake's entry pick.
    connect_snr_pool_.clear();

    // Reset connect waveform to DPSK for next connection attempt
    connect_waveform_ = WaveformMode::MC_DPSK;

    setDisconnectTeardownActive(false);

    LOG_MODEM(INFO, "Connection: Disconnected from %s (%s)",
              old_remote.c_str(), reason.c_str());

    emitFailedMessageRecords(failed_message_records);
    if (!failed_message_records.empty() && on_message_sent_) {
        on_message_sent_(false);
    }
    if (on_disconnected_) {
        on_disconnected_(reason);
    }
}

} // namespace protocol
} // namespace ultra
