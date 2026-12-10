// Connection - session lifecycle: connect/accept/reject/disconnect/abort, handshake
// confirmation, handshake/turn/disconnect timing, enterConnected/enterDisconnected
// Split from connection.cpp (code move only).

#include <chrono>
#include "connection.hpp"
#include "link_control_plan.hpp"
#include "connection_policy.hpp"
#include "waveform_selection.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <cctype>
#include <cstdio>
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
    // This station's own call: a call parked for the operator will not be answered.
    releaseParkedCall("this station places its own call");
    // The call's target has told us no transmit release yet (its CONNECT_ACK will): the last
    // session's peer's does not carry over (A5).
    peer_tx_release_ms_ = 0;
    if (on_peer_tx_release_) on_peer_tx_release_(0);

    LOG_MODEM(INFO, "Connection: Connecting to %s", remote_call_.c_str());

    // Use current connect_waveform_ (can be pre-set via setInitialConnectWaveform)
    // Notify the modem of the waveform to use
    if (on_connect_waveform_changed_) {
        on_connect_waveform_changed_(connect_waveform_);
    }
    // The modem's per-call state starts afresh: the call's CONNECT count (its first CONNECT is the
    // DBPSK form, every retry the M-FSK one), the call's bandwidth, the reverse link's tone reading.
    // A presence probe (PING) did this until 2026-12-10; the CONNECT now opens the call.
    if (on_outbound_call_start_) {
        on_outbound_call_start_();
    }

    state_ = ConnectionState::CONNECTING;
    connect_retry_count_ = 0;
    connect_defer_ms_ = 0;
    first_connect_pending_ = false;
    call_connect_keyed_ = false;
    call_cancel_frame_.clear();  // this call supersedes a cancelled one's DISCONNECT
    outbound_forced_modulation_ = config_.forced_modulation;
    outbound_forced_code_rate_ = config_.forced_code_rate;
    const EnvironmentForcedDataProfile environment_force = forcedDataProfileFromEnvironment();
    if (environment_force.malformed) {
        LOG_MODEM(ERROR,
                  "Connection: malformed ULTRA_FORCE_DATA_MOD/RATE profile; "
                  "ignoring the environment override as one unit");
    }
    if (environment_force.forced()) {
        if (environment_force.modulation != Modulation::AUTO) {
            outbound_forced_modulation_ = environment_force.modulation;
        }
        if (environment_force.code_rate != CodeRate::AUTO) {
            outbound_forced_code_rate_ = environment_force.code_rate;
        }
    }

    // INV-CONNECT-LBT-001: listen before keying the FIRST CONNECT too, as every retry does
    // (BUG-SIMULTANEOUS-PING-LOCKSTEP). A half-duplex station that is transmitting hears nothing:
    // a CONNECT keyed over its frame is lost whole or loses its chirp, and the call waits a retry
    // interval (20-38 s) for the next one. The usual case is a redial straight after a session: the
    // peer, in its close grace, is still keying its proactive DISCONNECT ACK copies
    // (BUG-DISCONNECT-GRACE-DEAF-TO-PING). The CONNECTING tick keys it once the channel reads clear,
    // held at most one retry interval (a channel that never reads quiet is keyed over).
    if (handshakeChannelBusy()) {
        LOG_MODEM(INFO, "Connection: channel busy - the first CONNECT waits for it to clear "
                        "(listen before talk)");
        first_connect_pending_ = true;
        timeout_remaining_ms_ = connection_policy::kCarrierSenseSackCoalesceMs;
        return true;
    }
    sendCallConnect(/*retry=*/false);
    return true;
}

// =============================================================================
// MANUAL CALL ACCEPT (auto_accept off: "Ask before accepting calls", TNC LISTEN ASK)
// =============================================================================

// The name a parked call is shown by: its callsign, else its 24-bit hash. Shown only (the operator's
// prompt, TNC INCOMING, logs; the answer goes by the parked frame's hashes): the callsign off the air in
// the callsign alphabet, anything else escaped (INV-OFFAIR-001).
std::string Connection::callDisplayName(const std::string& src_call, uint32_t src_hash) {
    if (!src_call.empty()) {
        return displaySafeCallsign(src_call);
    }
    char hash_name[16];
    std::snprintf(hash_name, sizeof(hash_name), "0x%06X",
                  static_cast<unsigned>(src_hash & 0xFFFFFFu));
    return hash_name;
}

// How long after receiving a parked CONNECT an answer still reaches its caller. The caller
// (tickConnecting, connection.cpp) keys a CONNECT, arms its retry timer then for
// connectRetryIntervalMs() plus a random 0..interval/2, and keys the next CONNECT when the timer
// runs out. A CONNECT is received at its end, at most one handshake-frame airtime A after the caller
// armed that timer (A = connectControlFrameAirtimeMs: the FAST first CONNECT is half of it, an M-FSK
// retry the same span). An answer keyed s ms after reception is heard whole before the earliest
// retry (no jitter) when
//     A (the CONNECT heard) + s + A (the CONNECT_ACK / CONNECT_NAK) + latencies <= interval,
// latencies being both stations' TX start, the caller's announced transmit release (waited out
// before the answer keys, INV-TX-RELEASE-001) and both decoders' delay - one more A bounds them
// (seconds; the handshake frame is ~5 s wideband, ~9 s at 500 Hz):
//     s <= interval - 3A.
// With interval = 4A + one carrier-sense poll that is A + 30 ms, ~5 s after the CONNECT wideband.
// Later, the caller may already be keying its retry, and a half-duplex station keying would hear
// neither: the answer waits for that retry and goes on its reception, as auto-accept answers.
uint32_t Connection::parkedCallAnswerWindowMs() const {
    const uint64_t interval_ms = connectRetryIntervalMs();
    const uint64_t three_frames_ms = 3ULL * connectControlFrameAirtimeMs();
    return interval_ms > three_frames_ms ? static_cast<uint32_t>(interval_ms - three_frames_ms)
                                         : 0u;
}

// The longest the caller of a parked call stays silent while it still calls (tickConnecting): its
// retry comes interval + up to interval/2 of jitter after the previous one; listen-before-talk holds
// a retry while the channel reads busy, at most one more interval (connect_defer_ms_ < interval,
// polled every kCarrierSenseSackCoalesceMs); and a CONNECT is received at its end, so a retry longer
// than the frame before it (a full frame after the FAST first CONNECT) ends up to one airtime A
// later. Silence past 1.5 x interval + (interval + one poll) + A means the caller gave up (its retry
// budget, a NAK, its operator). One retry lost in a fade is ridden out unless the gaps around it
// both drew long jitter (~1 in 8: 2 x 1.5 x interval exceeds the limit); the next CONNECT then parks
// the call afresh and the operator is asked again.
uint32_t Connection::parkedCallSilenceLimitMs() const {
    const uint64_t interval_ms = connectRetryIntervalMs();
    const uint64_t limit_ms =
        interval_ms + interval_ms / 2u +
        interval_ms + static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs) +
        static_cast<uint64_t>(connectControlFrameAirtimeMs());
    return static_cast<uint32_t>(std::min<uint64_t>(limit_ms, 0xFFFFFFFFull));
}

// An admitted CONNECT with auto_accept off: park it for the operator, or refresh the parked call
// with its caller's retry (and answer that retry on reception when the operator already decided).
void Connection::parkInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call) {
    if (parked_call_ && frame.src_hash != parked_call_->frame.src_hash) {
        // One call at a time: the operator is deciding on the first, and answering a second caller
        // would key over the first one's retries. The second caller keeps retrying.
        LOG_MODEM(INFO,
                  "Connection: CONNECT from %s while the call from %s waits for the operator - "
                  "not answered",
                  callDisplayName(src_call, frame.src_hash).c_str(),
                  callDisplayName(parked_call_->src_call, parked_call_->frame.src_hash).c_str());
        return;
    }
    if (!parked_call_) {
        ParkedCall call;
        call.frame = frame;
        call.src_call = src_call;
        parked_call_ = std::move(call);
        pending_remote_call_ = src_call;
        pending_remote_hash_ = frame.src_hash;
        const std::string name = callDisplayName(src_call, frame.src_hash);
        LOG_MODEM(INFO,
                  "Connection: Incoming call from %s parked for the operator (an answer within "
                  "%u ms of a CONNECT goes at once; the call is dropped after %u ms of silence)",
                  name.c_str(), parkedCallAnswerWindowMs(), parkedCallSilenceLimitMs());
        if (on_incoming_call_) {
            on_incoming_call_(name);
        }
        return;
    }
    // The caller's retry of the parked CONNECT: its freshest frame, received now.
    ParkedCall& call = *parked_call_;
    call.frame = frame;
    if (!src_call.empty()) {
        call.src_call = src_call;
        pending_remote_call_ = src_call;
    }
    call.since_heard_ms = 0;
    if (call.decision == ParkedCall::Decision::PENDING) {
        LOG_MODEM(INFO, "Connection: CONNECT retry from %s - the call still waits for the operator",
                  callDisplayName(call.src_call, call.frame.src_hash).c_str());
        return;
    }
    LOG_MODEM(INFO, "Connection: CONNECT retry from %s - answering the operator's %s now",
              callDisplayName(call.src_call, call.frame.src_hash).c_str(),
              call.decision == ParkedCall::Decision::ACCEPT ? "accept" : "reject");
    answerParkedCallNow(call.decision);
}

bool Connection::acceptCall() {
    if (state_ != ConnectionState::DISCONNECTED || !parked_call_) {
        LOG_MODEM(WARN, "Connection: No parked call to accept");
        return false;
    }
    return decideParkedCall(ParkedCall::Decision::ACCEPT);
}

bool Connection::rejectCall() {
    if (state_ != ConnectionState::DISCONNECTED || !parked_call_) {
        LOG_MODEM(WARN, "Connection: No parked call to reject");
        return false;
    }
    return decideParkedCall(ParkedCall::Decision::REJECT);
}

// The operator's decision on the parked call: at once while its caller still listens for the
// CONNECT it last sent (parkedCallAnswerWindowMs), else on the reception of its next CONNECT.
bool Connection::decideParkedCall(ParkedCall::Decision decision) {
    ParkedCall& call = *parked_call_;
    const bool accept = decision == ParkedCall::Decision::ACCEPT;
    const std::string name = callDisplayName(call.src_call, call.frame.src_hash);
    const uint32_t window_ms = parkedCallAnswerWindowMs();
    if (call.since_heard_ms <= window_ms) {
        LOG_MODEM(INFO,
                  "Connection: %s the call from %s %u ms after its CONNECT (the caller listens "
                  "%u ms): answering now",
                  accept ? "Accepting" : "Rejecting", name.c_str(), call.since_heard_ms, window_ms);
        // The answer must not start inside the caller's transmit release (INV-TX-RELEASE-001):
        // a CONNECT from another station since may have replaced the release noted on reception.
        notePeerTxRelease(call.frame);
        answerParkedCallNow(decision);
        return true;
    }
    call.decision = decision;
    LOG_MODEM(INFO,
              "Connection: %s the call from %s %u ms after its CONNECT - past the caller's %u ms "
              "listening window: answering its next CONNECT on reception",
              accept ? "Accepting" : "Rejecting", name.c_str(), call.since_heard_ms, window_ms);
    return true;
}

// Answer the parked call now: accept through the auto-accept answer path, reject with a CONNECT_NAK
// addressed by the caller's hash (a hash-only caller has no callsign to address). The call is no
// longer parked once answered, and the front end is told after the answer (a session it starts is
// reported first).
void Connection::answerParkedCallNow(ParkedCall::Decision decision) {
    const ParkedCall call = std::move(*parked_call_);
    parked_call_.reset();
    pending_remote_call_.clear();
    pending_remote_hash_ = 0;
    if (decision == ParkedCall::Decision::ACCEPT) {
        answerInboundConnect(call.frame, call.src_call);
    } else {
        auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, call.frame.src_hash);
        Bytes nak_data = nak.serialize();
        LOG_MODEM(INFO, "Connection: Sending CONNECT_NAK to %s (%zu bytes)",
                  callDisplayName(call.src_call, call.frame.src_hash).c_str(), nak_data.size());
        transmitFrame(nak_data);
    }
    if (on_incoming_call_) {
        on_incoming_call_(std::string());
    }
}

// Modem time since the parked CONNECT was received; a caller silent past its longest retry gap
// gave up.
void Connection::tickParkedCall(uint32_t elapsed_ms) {
    if (!parked_call_) {
        return;
    }
    ParkedCall& call = *parked_call_;
    call.since_heard_ms = call.since_heard_ms > UINT32_MAX - elapsed_ms
        ? UINT32_MAX
        : call.since_heard_ms + elapsed_ms;
    const uint32_t limit_ms = parkedCallSilenceLimitMs();
    if (call.since_heard_ms > limit_ms) {
        char why[96];
        std::snprintf(why, sizeof(why), "its caller silent %u ms, past its longest retry gap %u ms",
                      call.since_heard_ms, limit_ms);
        releaseParkedCall(why);
    }
}

// Drop the parked call and tell the front end (an empty name: its prompt goes away).
void Connection::releaseParkedCall(const char* why) {
    if (!parked_call_) {
        return;
    }
    LOG_MODEM(INFO, "Connection: The call from %s no longer waits for the operator (%s)",
              callDisplayName(parked_call_->src_call, parked_call_->frame.src_hash).c_str(), why);
    parked_call_.reset();
    pending_remote_call_.clear();
    pending_remote_hash_ = 0;
    if (on_incoming_call_) {
        on_incoming_call_(std::string());
    }
}

bool Connection::isDisconnectTeardownWireFrame(const Bytes& frame_data) {
    return v2::isDisconnectTeardownFrame(frame_data);
}

bool Connection::isAllowedDisconnectTeardownRx(const Bytes& frame_data) const {
    if (!v2::isDisconnectTeardownFrame(frame_data)) {
        return false;
    }
    if (v2::parseHeader(frame_data).type == v2::FrameType::DISCONNECT) {
        return true;  // duplicate request or crossed close
    }
    return state_ == ConnectionState::DISCONNECTING;  // the close's ACK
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

    // A connect attempt that has not reached CONNECTED is cancelled at once: a host that hangs up
    // or sends DISCONNECT while we are still calling must not leave the retries running and every
    // later CONNECT refused (GitHub #38). The host hears DISCONNECTED now. If a CONNECT of the call
    // reached the transmitter the target may have answered it and hold a session we will never
    // confirm (half-open until its 240 s release): one DISCONNECT goes to it, keyed when the channel
    // clears (INV-CALL-CANCEL-001, BUG-CANCELLED-CALL-LEAVES-TARGET-CONNECTED). No retries, no ACK
    // wait; a target that never answered ignores it (handleDisconnect returns when DISCONNECTED), and
    // a target busy with another station ignores it (INV-SESSION-PEER-001). A CONNECT still held by
    // carrier sense was never on the air: nothing to undo.
    if (state_ == ConnectionState::CONNECTING) {
        Bytes cancel;
        uint32_t answer_wait_ms = 0;
        if (call_connect_keyed_ && !remote_call_.empty()) {
            cancel = v2::ControlFrame::makeDisconnect(local_call_, remote_call_).serialize();
            // The target's answer to the last CONNECT is on the air within 3A of keying it: the
            // CONNECT (A), the CONNECT_ACK frame or tone (at most A), and the latencies (TX start,
            // our announced release, its decode: one more A) - the bound the retry interval is
            // built on (connectRetryIntervalMs, the manual-accept window comment above). Keyed
            // inside it, the DISCONNECT lands on a target that is transmitting its answer and
            // hears nothing; our own carrier sense is still relearning the band after our CONNECT
            // and cannot see the answer start (TncScenarioSessions cancel, 2026-12-10).
            const uint32_t since_keyed = call_connect_armed_ms_ > timeout_remaining_ms_
                                             ? call_connect_armed_ms_ - timeout_remaining_ms_
                                             : 0u;
            const uint32_t answer_window_ms = 3u * connectControlFrameAirtimeMs();
            answer_wait_ms = answer_window_ms > since_keyed ? answer_window_ms - since_keyed : 0u;
        }
        const std::string target = remote_call_;
        enterDisconnected("Cancelled");
        if (!cancel.empty()) {
            call_cancel_frame_ = std::move(cancel);
            call_cancel_wait_ms_ = answer_wait_ms;
            call_cancel_hold_ms_ = 0;
            LOG_MODEM(INFO, "Connection: call to %s cancelled after its CONNECT went out - one "
                            "DISCONNECT to it after its answer window (%u ms) and a clear channel",
                      target.c_str(), answer_wait_ms);
        }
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
        // Host transports are allowed to loop a decoded ACK back synchronously; a
        // queue-first ordering would then see CONNECTED and misroute the sentinel
        // ACK through the DATA ARQ before DISCONNECTING was assigned.
        state_ = ConnectionState::DISCONNECTING;
        timeout_remaining_ms_ = disconnectHardTimeoutMs();
        close_.retry_count = 0;
        close_.retransmit_ms = disconnectRetryIntervalMs();
        // What this station owes the peer for data it has received (an ACK the frontend holds while
        // the peer's burst tail is still on the air) goes out ahead of the DISCONNECT: the teardown
        // edge below discards it (BUG-LOCAL-CLOSE-DROPS-HELD-ACK).
        if (on_local_close_) on_local_close_();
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
// side. After this a CONNECT is accepted immediately (GitHub #38).
void Connection::abort() {
    abortTxNow();
    if (state_ != ConnectionState::DISCONNECTED) {
        LOG_MODEM(INFO, "Connection: Aborted in state %s", connectionStateToString(state_));
        enterDisconnected("Aborted");
    }
}

void Connection::abortTxNow() {
    const bool aborting_disconnect_teardown = disconnect_teardown_active_;
    call_cancel_frame_.clear();  // a hard stop never keys again (INV-CALL-CANCEL-001)
    auto failed_message_records = detachOutboundMessageRecords();

    // Cancel all outbound ARQ activity (data retransmit timers, delayed ACK repeats,
    // delayed SACK, in-flight TX slots) while preserving RX reassembly state.
    // An object whose first fragments already went out is abandoned with the peer holding their
    // prefix. Between two bursts (the first acknowledged, the refill held) nothing is in flight and
    // the abort alone keeps the move epoch: the next payload then continued the dead object at the
    // receiver and was delivered appended to its prefix (BUG-STOP-TX-STITCHES-OBJECTS). A new era
    // makes the peer discard the prefix, as a terminal failure's forced bump does.
    const bool object_prefix_sent = next_fragment_idx_ > 0 && !pending_tx_fragments_.empty();
    arq_.abortPendingTx(/*force_move_epoch_bump=*/object_prefix_sent);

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
    if (file_transfer_.getState() == FileTransferState::SENDING) {
        file_transfer_.cancel();
    }
    failQueuedFile("TX aborted");
    next_queued_operation_order_ = 1;

    // Cancel pending control-path retries/timeouts.
    mode_change_pending_ = false;
    mode_change_timeout_ms_ = 0;
    mode_change_retry_count_ = 0;
    desc_switch_full_anchor_pending_ = false;
    close_.reset();
    timeout_remaining_ms_ = 0;
    connect_retry_count_ = 0;
    connect_defer_ms_ = 0;
    first_connect_pending_ = false;
    // A half-open responder keeps its cached CONNECT_ACK (and its wait): it is replayed only for the
    // peer's own CONNECT retry, never on a timer, so Stop TX has nothing to stop there; cleared, the
    // retry of the session's own peer was NAKed (BUG-STOP-TX-NAKS-OWN-PEER). Every path that leaves
    // the session clears it (enterDisconnected).

    // Stop transient connection attempts immediately.
    if (aborting_disconnect_teardown ||
        state_ == ConnectionState::CONNECTING ||
        state_ == ConnectionState::DISCONNECTING) {
        emitFailedMessageRecords(failed_message_records);
        enterDisconnected("TX aborted");
        return;
    }

    // Connected state remains established; only outbound transfer is aborted.
    if (state_ == ConnectionState::CONNECTED) {
        emitFailedMessageRecords(failed_message_records);
    }

    LOG_MODEM(INFO, "Connection: TX abort applied (state=%s)",
              connectionStateToString(state_));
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

// Carrier sense for the call's CONNECTs: keyed ourselves, the energy query, or a chirp the decoder
// locked within one CONNECT airtime - the peer's CONNECT, whose body may still be on the air. The energy query alone is OFDM-only and reads idle for every handshake frame
// (the peer sits at the noise floor there), so on its own the retries' listen-before-talk
// would never hear the peer (BUG-SIMULTANEOUS-CALL-FADING).
bool Connection::handshakeChannelBusy() const {
    if (tx_active_provider_ && tx_active_provider_()) return true;
    if (channel_busy_query_ && channel_busy_query_()) return true;
    return rx_activity_query_ && rx_activity_query_(connectControlFrameAirtimeMs());
}

uint32_t Connection::connectRetryIntervalMs() const {
    return connection_policy::connectRetryIntervalMs(connectControlFrameAirtimeMs());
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

uint32_t Connection::dataTurnAckGuardMs() const {
    const uint32_t control_airtime_ms = currentControlFrameAirtimeMs();
    const uint64_t guard_ms = static_cast<uint64_t>(control_airtime_ms / 2) +
                              connection_policy::kCarrierSenseSackCoalesceMs;

    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(DATA_TURN_ACK_GUARD_FLOOR_MS, guard_ms),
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

// A sender that is still feeding a file resends an unacknowledged burst within its retransmission
// timeout for the rung (the same INFLIGHT-RTO table both ends build); past that plus one turn's
// holdoff (control guards and a frame's airtime) no DATA means it stopped.
uint32_t Connection::peerStoppedFeedingMs() const {
    const uint64_t rto = std::max<uint64_t>(
        arq_.ackTimeoutForFrameCount(std::max<size_t>(1, arq_.getWindowSize())),
        arq_.ackTimeoutForFrameCount(1));
    return static_cast<uint32_t>(
        std::min<uint64_t>(rto + turnRequestHoldoffAfterDataMs(), UINT32_MAX));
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

// A first-try TURN_REQUEST on the light preamble (wideband OFDM, ModemEngine::chooseTxPreamble) and
// its answer, priced the way that exchange happens rather than as the full-anchor one above: the
// request on the air (lead-in, the 0.21 s light token, tail) and the peer finding it by frame
// structure within two structure windows (wideOFDMStructureWindowMs, ~0.46 s each: a connected
// wideband receiver has no 2.5 s chirp-search window to wait out); the peer waiting out this
// station's transmit release (INV-TX-RELEASE-001: a VOX radio stays keyed after its audio); its
// TURNOVER priced with the full anchor (a reassert or a B2F first-turn TURNOVER carries one), found
// the same way. Never sooner: a retry keyed while the answer is on its way loses it
// (BUG-TURN-REQUEST-RETRANSMIT-RACE). PTT: 3.9 s, against 8.4 s for the full-anchor exchange. TNC
// sweep 19 (ITU Good 5/10, Poor 15, Moderate 15): 95 of 96 answered first requests arrived within
// 2.9 s, and a lost one (two in three at Good 5 dB) waited the full 8.4 s before its robust retry.
uint32_t Connection::lightTurnRequestRetransmitMs() const {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) return turnRequestRetransmitMs();
    const uint64_t find_ms = 2ULL * connection_policy::wideOFDMStructureWindowMs();
    const uint64_t keying_ms = static_cast<uint64_t>(connection_policy::configuredTxLeadInMs()) +
                               static_cast<uint64_t>(connection_policy::configuredTxTailMs());
    const uint64_t request_ms =
        keying_ms + static_cast<uint64_t>(currentControlFrameAirtimeMs()) + find_ms;
    const uint64_t reply_ms = keying_ms + static_cast<uint64_t>(dataTurnControlGuardMs()) + find_ms;
    const uint64_t exchange_ms = request_ms + static_cast<uint64_t>(own_tx_release_ms_) + reply_ms;
    return static_cast<uint32_t>(std::min<uint64_t>(
        std::max<uint64_t>(TURN_REQUEST_RETRANSMIT_FLOOR_MS, exchange_ms), UINT32_MAX));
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
    // frame: coupled to it, a retry comes ~45 s after key-up while the peer's ACK
    // copies are all out within ~8 s.
    const uint64_t control_round_trip_ms =
        2ULL * static_cast<uint64_t>(dataTurnControlGuardMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);

    // Wide OFDM already has a field-proven one-physical-frame timing policy with
    // the required audio/decode margin and an 8 s floor.  Evaluate that policy at
    // the actual control profile (QPSK R1/4, one frame, one CW), rather than
    // at the current DATA modulation/rate/window.  At the production QPSK control
    // geometry this is 8,000 ms: safely above the observed 3.85-5.06 s key-up->ACK
    // decode paths, yet 5.6x shorter than the unrelated 44.75 s DATA-window scalar.
    uint64_t control_decode_floor_ms = control_round_trip_ms;
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        const Modulation control_mod = kWideOFDMControlModulation;
        control_decode_floor_ms = connection_policy::computeWideOFDMAckTimeoutMs(
            control_mod,
            CodeRate::R1_4,
            /*window_size=*/1,
            connection_policy::kCarrierSenseSackCoalesceMs,
            /*cw_count=*/1);
    } else {
        // Narrow OFDM and MC-DPSK retain their separately-derived DATA deadline;
        // the control-frame deadline above is scoped to the measured wide-OFDM transaction.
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
    const uint64_t base = controlKeydownBaseMs();
    const uint64_t lead = callsignNeedsTeardownIdentLead(local_call_) ? base : 0;
    return static_cast<uint32_t>(std::min<uint64_t>(base + lead, 0xFFFFFFFFull));
}

uint32_t Connection::peerDisconnectControlKeydownMs() const {
    const uint64_t base = controlKeydownBaseMs();
    const uint64_t lead = callsignNeedsTeardownIdentLead(remote_call_) ? base : 0;
    return static_cast<uint32_t>(std::min<uint64_t>(base + lead, 0xFFFFFFFFull));
}

uint32_t Connection::controlKeydownBaseMs() const {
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
    // would double-count our request airtime.
    // Every waveform: a retry is not due before the request's answer could have arrived - our
    // DISCONNECT on the air, the peer finding and decoding it, its ACK on the air, us finding that
    // (turnRequestRetransmitMs: two full-anchor control frames and two search windows, the same
    // exchange). A fixed 5 s is too short off OFDM: an MC-DPSK control frame is 2.3-4.9 s on the
    // air, so every retry would key over the peer's ACK (BUG-DISCONNECT-TIMING-NON-OFDM).
    const uint64_t control_round_trip_ms =
        static_cast<uint64_t>(disconnectControlKeydownMs()) +
        static_cast<uint64_t>(peerDisconnectControlKeydownMs()) +
        static_cast<uint64_t>(connection_policy::kCarrierSenseSackCoalesceMs);
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        const uint64_t exchange_ms =
            std::max<uint64_t>(control_round_trip_ms, turnRequestRetransmitMs());
        return static_cast<uint32_t>(std::min<uint64_t>(
            std::max<uint64_t>(exchange_ms, DISCONNECT_RETRANSMIT_FLOOR_MS), 0xFFFFFFFFull));
    }

    const Modulation control_mod = kWideOFDMControlModulation;
    const uint64_t physical_deadline_ms =
        connection_policy::computeWideOFDMAckTimeoutMs(
            control_mod, CodeRate::R1_4, /*window_size=*/1,
            connection_policy::kCarrierSenseSackCoalesceMs, /*cw_count=*/1);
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
    const uint64_t both_keydowns_ms = static_cast<uint64_t>(disconnectControlKeydownMs()) +
                                      static_cast<uint64_t>(peerDisconnectControlKeydownMs());
    const uint64_t coalesce_ms =
        connection_policy::kCarrierSenseSackCoalesceMs;
    int allowed = 0;
    for (int copies = 1;
         copies <= DISCONNECT_ACK_MAX_PROACTIVE_REPEATS_CAP;
         ++copies) {
        const uint64_t latest_safe_finish_ms =
            static_cast<uint64_t>(copies) * repeat_ms +
            both_keydowns_ms + coalesce_ms;
        if (latest_safe_finish_ms >= retry_ms) {
            break;
        }
        allowed = copies;
    }
    return allowed;
}

// Uniform 0..span_ms from this station's own generator (seeded from its clock and callsign): two
// stations retrying the same exchange drift apart instead of colliding in lockstep.
uint32_t Connection::retryJitterMs(uint32_t span_ms) {
    if (retry_jitter_rng_state_ == 0) {
        const uint64_t clock = static_cast<uint64_t>(
            steadyNow().time_since_epoch().count());
        retry_jitter_rng_state_ =
            (clock ^ (static_cast<uint64_t>(v2::hashCallsign(local_call_)) << 20)) | 1ULL;
    }
    // xorshift64*
    retry_jitter_rng_state_ ^= retry_jitter_rng_state_ >> 12;
    retry_jitter_rng_state_ ^= retry_jitter_rng_state_ << 25;
    retry_jitter_rng_state_ ^= retry_jitter_rng_state_ >> 27;
    const uint64_t r = retry_jitter_rng_state_ * 2685821657736338717ULL;
    return static_cast<uint32_t>((r >> 32) % (static_cast<uint64_t>(span_ms) + 1u));
}

void Connection::enterConnected(bool automatic_rate_allowed) {
    state_ = ConnectionState::CONNECTED;
    endConnectAckToneWait();
    connected_time_ms_ = 0;
    // The session's station-ID clock starts at the handshake (the CONNECT named the initiator).
    last_station_id_ms_ = 0;
    prev_station_id_ms_ = 0;
    station_ids_sent_ = 0;
    station_id_lead_unsent_.store(false, std::memory_order_release);
    // The CONNECT named the initiator, the CONNECT_ACK frame the responder; a tone names nobody.
    station_id_first_early_ = connect_ack_sent_as_tone_;
    turn_request_record_ = {};
    notePeerHeard();  // the handshake frame that got us here; never a previous session's silence
    ms_since_peer_data_ = 0;
    // Per session: a previous session released half-open leaves these at >= 240 s, and the next
    // session this station answers would be released on its first tick.
    responder_half_open_ms_ = 0;
    responder_quiet_ms_ = 0;
    connect_ack_replayed_ = false;  // this session's CONNECT_ACK has not been replayed yet
    file_transfer_.beginSession();  // the peer's transfer identities start over
    // The modem needs the session's two addresses to decode compact MC-DPSK DATA frames (their
    // CRC is seeded from them, mcdpsk_frame.hpp) and to rebuild the v2 frame it hands back.
    if (on_session_addresses_) {
        on_session_addresses_(v2::hashCallsign(local_call_), v2::hashCallsign(remote_call_));
    }
    if (on_session_callsigns_) {
        on_session_callsigns_(local_call_, v2::hashCallsign(local_call_), handshake_peer_call_,
                              handshake_peer_hash_);
    }
    handshake_peer_call_.clear();
    handshake_peer_hash_ = 0;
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
    last_applied_mode_change_valid_ = false;  // MODE_CHANGE dedup is session-scoped
    data_turn_tx_guard_ms_ = 0;
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = 0;
    file_cancel_rx_drain_ms_ = 0;
    clearFileCancelReassertion();
    file_cancel_confirm_pending_ = false;
    file_cancel_id_ = 0;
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
    endConnectAckToneWait();
    peer_hears_connect_ack_tone_ = false;
    connect_ack_sent_as_tone_ = false;
    resetAdaptiveDecisionState();
    latent_bootstrap_rung_ = kRungIdxNone;  // no connect verdict may cross a QSO boundary
    staged_timeout_batch_.clear();
    arq_tick_in_progress_ = false;
    is_initiator_ = false;
    handshake_confirmed_ = false;
    call_connect_keyed_ = false;
    burst_activity_ = BurstActivity{};  // clear the "incoming burst" GUI indicator
    setPhyMaskV1Negotiated(false);
    narrowband_override_ = WaveformMode::AUTO;  // Clear session-scoped narrowband override
    std::string old_remote = remote_call_;
    remote_call_.clear();
    releaseParkedCall("session reset");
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
    burst_channel_measured_ = false;
    last_applied_mode_change_valid_ = false;  // MODE_CHANGE dedup is session-scoped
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
    file_cancel_id_ = 0;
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
    failQueuedFile("Disconnected");
    next_queued_operation_order_ = 1;
    queued_payloads_.clear();
    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;
    rx_reassembly_buffer_.clear();
    rx_reassembly_active_ = false;
    rx_reassembly_overflow_ = false;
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
    if (on_disconnected_) {
        on_disconnected_(reason);
    }
}

} // namespace protocol
} // namespace ultra
