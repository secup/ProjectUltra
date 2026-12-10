// Connection frame handlers
// Split from connection.cpp for maintainability

#include "connection.hpp"
#include "connect_ack_tone.hpp"
#include "connection_policy.hpp"
#include "waveform_selection.hpp"  // Shared waveform/rate selection algorithm
#include "ultra/logging.hpp"
#include "sync/sync_ring_buffer.hpp"

#include <algorithm>
#include <cstdint>

namespace ultra {
namespace protocol {

// Recommend data mode based on SNR, fading, and the NEGOTIATED waveform
// Uses shared recommendDataMode() algorithm from waveform_selection.hpp
// IMPORTANT: waveform should be the negotiated/forced waveform, NOT auto-selected
static void recommendDataModeForWaveform(float snr_db, SNRSource snr_source,
                                          float fading_index,
                                          WaveformMode waveform,
                                          Modulation& mod, CodeRate& rate) {
    // Use shared algorithm for modulation and rate selection
    recommendDataMode(snr_db, waveform, mod, rate, fading_index);

    // SNR_sel: the caller passes the #58 basis-CORRECTED selection value here (not the
    // raw measurement) — label it so rig notes don't read it as measured SNR.
    LOG_MODEM(INFO, "recommendDataModeForWaveform: SNR_sel=%.1f (%s), fading=%.2f, waveform=%s -> %s %s",
              snr_db, snrSourceToString(snr_source), fading_index,
              waveformModeToString(waveform), modulationToString(mod), codeRateToString(rate));
}

static bool commonSupportsWaveform(uint8_t local_caps, uint8_t remote_caps, WaveformMode mode) {
    const uint8_t bit = connection_policy::modeToCapabilityBit(mode);
    return bit != 0 && (local_caps & bit) != 0 && (remote_caps & bit) != 0;
}

// =============================================================================
// THE CALL'S CONNECT
// =============================================================================

// INV-CLOSE-GRACE-CALL-001. The grace exists for a peer that missed our DISCONNECT ACK: that peer
// repeats its DISCONNECT. A CONNECT says its sender is idle - the peer has its ACK (or gave up), or a
// third station calls - so nothing the grace waits for can come from it, and a station that kept the
// grace would leave the caller unanswered for its whole length (69-72 s after a 500 Hz session) and
// make it wait out one CONNECT retry interval or more (BUG-DISCONNECT-GRACE-DEAF-TO-PING). The cost,
// only when a third station calls while the peer still lacks every ACK copy: the peer's close ends
// on its own hard timeout, as when all copies fade. A closer (DISCONNECTING without the peer's
// DISCONNECT) keeps waiting: a CONNECT from another station does not tell it the peer heard its
// DISCONNECT. Only a CONNECT addressed to this station counts (its CRC-verified destination hash).
bool Connection::endCloseGraceForCall(uint32_t dst_hash) {
    if (!config_.answer_calls) {
        return false;  // not taking calls: nothing to answer, so nothing to end the grace for
    }
    if (local_call_.empty() || dst_hash != v2::hashCallsign(local_call_)) {
        return false;  // a call to another station
    }
    if (close_.grace) {
        const bool crossed_close = state_ == ConnectionState::DISCONNECTING;
        LOG_MODEM(INFO,
                  "Connection: CONNECT during the %s grace (%ums left) - its sender is idle; "
                  "ending the grace to answer it",
                  crossed_close ? "mutual-close" : "peer-close", close_.grace_ms);
        close_.resetAnswering();
        enterDisconnected(crossed_close ? "Mutual disconnect complete" : "Remote disconnected");
    }
    return state_ == ConnectionState::DISCONNECTED;
}

void Connection::noteInboundCallBandwidth(const Bytes& frame, bool narrowband) {
    if (state_ != ConnectionState::DISCONNECTED && state_ != ConnectionState::CONNECTING) return;
    const auto h = v2::parseHeader(frame);
    if (!h.valid || h.type != v2::FrameType::CONNECT) return;
    if (local_call_.empty() || h.dst_hash != v2::hashCallsign(local_call_)) return;
    const WaveformMode mode = narrowband ? WaveformMode::OFDM_NARROW : WaveformMode::AUTO;
    if (mode != narrowband_override_) {
        LOG_MODEM(INFO, "Connection: %s CONNECT heard - the call goes %s", narrowband ? "Narrowband" : "Wideband",
                  narrowband ? "narrowband" : "wideband");
    }
    narrowband_override_ = mode;
}

void Connection::sendCallConnect(bool retry) {
    // Random back-off on every wait (BUG-SIMULTANEOUS-CONNECT-LOCKSTEP): two stations whose
    // CONNECTs crossed retried on the same fixed interval, each keyed over the other's every time
    // (TNC simultaneous, ITU Good 8 dB: 10 CONNECTs each, 0.6 s apart, never heard). Two stations
    // calling each other at the same moment draw it on the first wait too.
    timeout_remaining_ms_ = connectRetryIntervalMs() + retryJitterMs(connectRetryIntervalMs() / 2u);

    auto connect_frame = v2::ConnectFrame::makeConnect(local_call_, remote_call_,
                                                        config_.mode_capabilities,
                                                        static_cast<uint8_t>(config_.preferred_mode),
                                                        static_cast<uint8_t>(outbound_forced_modulation_),
                                                        static_cast<uint8_t>(outbound_forced_code_rate_));
    connect_frame.tx_release_10ms = txRelease10ms();
    // This station hears a tone CONNECT_ACK when its frontend listens for one.
    if (on_expect_connect_ack_tone_) connect_frame.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
    Bytes connect_data = connect_frame.serialize();

    LOG_MODEM(INFO, "Connection: Sending CONNECT%s via %s (%zu bytes, forced_mod=%d, forced_rate=%d)",
              retry ? " retry" : "", waveformModeToString(connect_waveform_), connect_data.size(),
              static_cast<int>(outbound_forced_modulation_),
              static_cast<int>(outbound_forced_code_rate_));
    transmitFrame(connect_data);
    call_connect_keyed_ = true;
    call_connect_armed_ms_ = timeout_remaining_ms_;
    expectConnectAckTone();
}

void Connection::expectConnectAckTone() {
    if (!on_expect_connect_ack_tone_ || state_ != ConnectionState::CONNECTING) return;
    connect_ack_tone_expected_ = true;
    // The ACK monitor's candidate floor at the widest span (kCostasNoiseRatioFloor): the
    // CONNECT_ACK's own predicate (field validity, ~1.2 bits) is as weak as a full data window's.
    tone_ack_armed_span_.store(SIZE_MAX, std::memory_order_relaxed);
    on_expect_connect_ack_tone_(
        v2::connectAckCrcDomain(v2::hashCallsign(local_call_), v2::hashCallsign(remote_call_)),
        timeout_remaining_ms_, callNarrowband());
}

void Connection::endConnectAckToneWait() {
    if (!connect_ack_tone_expected_) return;
    connect_ack_tone_expected_ = false;
    if (on_expect_connect_ack_tone_) {
        on_expect_connect_ack_tone_(ultra::waveform::tone_burst_ack::kDataAckCrcDomain, 0,
                                    callNarrowband());
    }
}

void Connection::handleConnectAckTone(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload, uint32_t symbol_ms) {
    const auto ack = v2::unpackConnectAckWord(v2::connectAckWordOf(payload));
    if (!ack) return;  // isToneBurstAckCandidatePlausible already refused it
    // The frame this tone replaces, as the responder would have serialized it.
    const v2::ConnectFrame f =
        v2::connectAckFrameOf(*ack, v2::hashCallsign(remote_call_), v2::hashCallsign(local_call_));
    LOG_MODEM(INFO,
              "Connection: CONNECT_ACK from %s heard as a tone burst (%u ms symbols): %s %s %s, "
              "%d cw, SNR %.0f dB",
              remote_call_.c_str(), symbol_ms, waveformModeToString(ack->waveform),
              modulationToString(ack->modulation), codeRateToString(ack->code_rate),
              ack->cw_count, ack->snr_db);
    handleConnectAck(f, remote_call_);
}

bool Connection::keyConnectAckTone() {
    if (!connect_ack_sent_as_tone_ || !on_transmit_connect_ack_tone_) return false;
    return on_transmit_connect_ack_tone_(connect_ack_tone_payload_, connect_ack_tone_domain_,
                                         connectControlFrameAirtimeMs(v2::kConnectFrameCodewords),
                                         connectControlFrameAirtimeMs(1),
                                         connect_ack_tone_narrowband_);
}

void Connection::cancelOutboundConnect() {
    LOG_MODEM(INFO, "[CONNECT] Outbound CONNECT canceled by inbound CONNECT");
    endConnectAckToneWait();
    connect_retry_count_ = 0;
    timeout_remaining_ms_ = 0;
    remote_call_.clear();
    remote_hash_ = 0;
    pending_remote_call_.clear();
    pending_remote_hash_ = 0;
    state_ = ConnectionState::DISCONNECTED;
}

// =============================================================================
// CONNECT FRAME HANDLERS
// =============================================================================

bool Connection::stationIdDue(uint32_t limit_ms) {
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) return false;
    bool lead_unsent = station_id_lead_unsent_.exchange(false, std::memory_order_acq_rel);
    if (id_lead_unsent_read_) lead_unsent = id_lead_unsent_read_(lead_unsent);
    if (lead_unsent && station_ids_sent_ > 0) {
        // Audio that carried the last ID never reached the transmitter: it is due again.
        last_station_id_ms_ = prev_station_id_ms_;
        --station_ids_sent_;
        LOG_MODEM(INFO, "Connection: Station ID went unsent (its ACK was dropped); due again");
    }
    // The first ID of a station unnamed at the connect is due at once - at the interval's places,
    // never as the hard limit's forced one.
    if (station_id_first_early_ && station_ids_sent_ == 0 && limit_ms < stationIdHardLimitMs()) {
        return true;
    }
    return connected_time_ms_ - last_station_id_ms_ >= limit_ms;
}

uint32_t Connection::renderStationIdLead() {
    if (!on_station_id_lead_ || local_call_.empty()) return 0;
    return on_station_id_lead_(v2::ControlFrame::makeIdent(local_call_, remote_call_).serialize());
}

void Connection::renderTeardownIdentLeadIfNeeded(const Bytes& frame_data) {
    // A DISCONNECT / close ACK holds a callsign base of 9 characters at most (call48). A longer base
    // (VP2V/VE2ABC) marks the frame, and every copy of it is keyed behind this station's IDENT: the
    // close still identifies the station in full (INV-CALLSIGN-CODEC-001, INV-STATION-ID-001).
    const auto ctrl = v2::ControlFrame::deserialize(frame_data);
    if (!ctrl || (ctrl->flags & v2::Flags::STATION_ID) == 0 || !v2::isLongCallsignMarker48(ctrl->payload)) {
        return;
    }
    const uint32_t lead_ms = renderStationIdLead();
    if (lead_ms > 0) {
        LOG_MODEM(INFO, "Connection: Station ID %s ahead of the %s (%u ms)", local_call_.c_str(),
                  v2::frameTypeToString(ctrl->type), lead_ms);
    }
}

void Connection::commitStationIdLead(uint32_t lead_ms, const char* where) {
    prev_station_id_ms_ = last_station_id_ms_;
    last_station_id_ms_ = connected_time_ms_;
    ++station_ids_sent_;
    LOG_MODEM(INFO, "Connection: Station ID %s %s (%u ms, %u s into the session)",
              local_call_.c_str(), where, lead_ms, connected_time_ms_ / 1000u);
}

void Connection::withdrawStationIdLead() {
    if (on_station_id_lead_) on_station_id_lead_(Bytes{});
}

void Connection::noteStationId(const v2::ControlFrame& frame) {
    const auto call = v2::stationIdOf(frame);
    if (!call) return;
    LOG_MODEM(INFO, "Connection: Station ID %s (%s)", call->c_str(), v2::frameTypeToString(frame.type));
    if (on_station_id_) on_station_id_(*call);
}

void Connection::notePeerTxRelease(const v2::ConnectFrame& frame) {
    peer_tx_release_ms_ = static_cast<uint32_t>(frame.tx_release_10ms) * 10u;
    LOG_MODEM(INFO, "Connection: peer transmit release %u ms", peer_tx_release_ms_);
    if (on_peer_tx_release_) on_peer_tx_release_(peer_tx_release_ms_);
}

void Connection::handleConnect(const v2::ConnectFrame& frame, const std::string& src_call) {
    // Before anything is answered: the CONNECT_ACK must not start inside the caller's release. Only a
    // CONNECT we may answer sets it - an idle station's caller, or our own peer or target: a third
    // station refused busy must not replace the session peer's (INV-TX-RELEASE-001, A5).
    if (state_ == ConnectionState::DISCONNECTED || isFromSessionPeer(frame, src_call)) {
        notePeerTxRelease(frame);
    }
    // A CONNECT from the very station we are calling is the session we asked for: accept it even
    // when this station takes no unsolicited calls. A TNC turns acceptance off while it places a
    // call, so in a call collision both sides cancelled their own attempt in favour of the other's
    // CONNECT and then neither accepted it (BUG-SIMULTANEOUS-CALL-LOCKSTEP).
    const bool from_station_we_call = isFromStationWeCall(frame, src_call);
    // A station that takes no calls (TNC LISTEN OFF) keys nothing for one: the caller's CONNECTs go
    // unanswered, as an absent station's do (BUG-TNC-ANSWERS-WHILE-NOT-LISTENING; the PING gate
    // until 2026-12-10).
    if (!config_.answer_calls && !from_station_we_call && state_ == ConnectionState::DISCONNECTED) {
        LOG_MODEM(INFO, "Connection: CONNECT from %s while not taking calls - not answered",
                  callDisplayName(src_call, frame.src_hash).c_str());
        return;
    }
    if (!admitInboundConnect(frame, src_call)) {
        return;
    }

    if (config_.auto_accept || from_station_we_call) {
        answerInboundConnect(frame, src_call);
        // A call parked before auto-accept was turned back on: answered now, or superseded by this
        // session.
        if (parked_call_) {
            releaseParkedCall(frame.src_hash == parked_call_->frame.src_hash
                                  ? "answered automatically"
                                  : "this station answered another call");
        }
    } else {
        parkInboundConnect(frame, src_call);
    }
}

void Connection::answerInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call) {
    // BUG-MC-RETRY-SPURIOUS: a genuinely NEW inbound connection is being
    // established (every duplicate/busy/collision case returned above). Clear the
    // MODE_CHANGE dedup tuple so a restarted peer's reused seq can't be mistaken
    // for a duplicate of the previous session. Cleared here, in the one answer path, so it
    // covers the operator's accept of a parked call too.
    last_applied_mode_change_valid_ = false;

    // Get capabilities from ConnectFrame
    uint8_t remote_caps = frame.mode_capabilities;
    WaveformMode remote_pref = static_cast<WaveformMode>(frame.negotiated_mode);

    LOG_MODEM(INFO, "Connection: Incoming call from %s (caps=0x%02X, pref=%s)",
              src_call.c_str(), remote_caps, waveformModeToString(remote_pref));

    remote_capabilities_ = remote_caps;
    remote_preferred_ = remote_pref;
    setPhyMaskV1Negotiated(hasPhyMaskV1Capability(config_.mode_capabilities) &&
                           hasPhyMaskV1Capability(remote_caps));

    answerConnect(frame, src_call, remote_caps, remote_pref);
}

// The CONNECT against this station's state: a call collision settles who answers, a duplicate
// of the CONNECT already answered replays the cached CONNECT_ACK, a busy station NAKs.
bool Connection::isFromSessionPeer(const v2::ConnectFrame& frame, const std::string& src_call) const {
    return (!src_call.empty() && src_call == remote_call_) ||
           (frame.src_hash != 0 && frame.src_hash == v2::hashCallsign(remote_call_)) ||
           (remote_hash_ != 0 && frame.src_hash == remote_hash_);
}

// How late a copy of a CONNECT can still be decoded: the receive ring's span. Audio older than the
// ring is overwritten and never decoded, so a CONNECT heard later than this into a session was keyed
// after the session began.
uint32_t Connection::staleConnectCopyWindowMs() {
    return static_cast<uint32_t>(sync::SyncRingBuffer::kDefaultBufferSamples * 1000u /
                                 connection_policy::kOFDMSampleRate);  // the modem's audio rate
}

bool Connection::isFromStationWeCall(const v2::ConnectFrame& frame, const std::string& src_call) const {
    return state_ == ConnectionState::CONNECTING &&
           ((!src_call.empty() && src_call == remote_call_) ||
            (!remote_call_.empty() && frame.src_hash == v2::hashCallsign(remote_call_)));
}

// Returns true when the CONNECT is a new inbound call to answer.
bool Connection::admitInboundConnect(const v2::ConnectFrame& frame, const std::string& src_call) {
    // While our call is out, only the station we call makes a call collision (INV-CALL-COLLISION-001).
    // Anyone else is refused busy, as in every other non-idle state, and our call goes on: until
    // 2026-12-10 a third caller with the lower callsign silently cancelled our call (A2).
    if (state_ == ConnectionState::CONNECTING && !isFromStationWeCall(frame, src_call)) {
        LOG_MODEM(WARN, "Connection: Rejecting CONNECT from %s (busy calling %s)",
                  callDisplayName(src_call, frame.src_hash).c_str(), remote_call_.c_str());
        auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, frame.src_hash);
        transmitFrame(nak.serialize());
        return false;
    }
    if (state_ == ConnectionState::CONNECTING) {
        if (src_call.empty()) {
            LOG_MODEM(WARN, "Connection: Simultaneous CONNECT without callsign, rejecting");
            auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, frame.src_hash);
            transmitFrame(nak.serialize());
            return false;
        }

        if (local_call_ < src_call) {
            LOG_MODEM(INFO,
                      "Connection: Simultaneous CONNECT, local %s < remote %s, "
                      "keeping our connect attempt",
                      local_call_.c_str(), src_call.c_str());
            return false;
        }

        if (local_call_ > src_call) {
            LOG_MODEM(INFO,
                      "Connection: Simultaneous CONNECT, local %s > remote %s, "
                      "abandoning local and accepting inbound",
                      local_call_.c_str(), src_call.c_str());
            cancelOutboundConnect();
        } else {
            LOG_MODEM(WARN,
                      "Connection: Simultaneous CONNECT with identical callsign %s, rejecting",
                      local_call_.c_str());
            auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, frame.src_hash);
            transmitFrame(nak.serialize());
            return false;
        }
    } else if (state_ == ConnectionState::CONNECTED && (is_initiator_ || handshake_confirmed_) &&
               isFromSessionPeer(frame, src_call) &&
               connected_time_ms_ > staleConnectCopyWindowMs()) {
        // Our peer calls again: it holds no session (its station restarted, or it declared the link
        // lost), so ours is over (INV-PEER-RECALL-001). Past the stale-copy window this CONNECT was
        // keyed after our session began. The host is told, and the call is a new inbound one.
        LOG_MODEM(WARN,
                  "Connection: %s called again %u ms into our session - its session is gone; "
                  "ending ours and taking the call",
                  remote_call_.c_str(), connected_time_ms_);
        enterDisconnected("Peer called again (its session ended)");
        return config_.answer_calls;
    } else if (state_ == ConnectionState::CONNECTED && !is_initiator_) {
        const bool same_peer = isFromSessionPeer(frame, src_call);
        if (same_peer && !connect_ack_frame_.empty()) {
            responder_quiet_ms_ = 0;  // the initiator is still retrying: it lacks the ACK
            // One replay per peer CONNECT transmission. A half-open wideband responder runs two
            // decoders that both read the retry (the MC-DPSK listener and the OFDM primary's
            // half-open fallback), so one reception can be delivered twice, seconds apart; a second
            // replay would key while the initiator, holding the first, starts its first frame. The
            // peer's next retry comes a full CONNECT retry interval after its previous transmission
            // (the same formula on both stations): a copy within half of one of the last replay
            // is the transmission already answered.
            if (connect_ack_replayed_ &&
                connected_time_ms_ - connect_ack_replayed_at_ms_ < connectRetryIntervalMs() / 2u) {
                LOG_MODEM(INFO,
                          "Connection: Duplicate CONNECT from %s %llu ms after the last CONNECT_ACK "
                          "replay: the same transmission (heard twice), not replayed again",
                          remote_call_.c_str(),
                          static_cast<unsigned long long>(connected_time_ms_ -
                                                          connect_ack_replayed_at_ms_));
                return false;
            }
            LOG_MODEM(WARN,
                      "Connection: Duplicate CONNECT from %s while responder ACK unconfirmed; re-sending cached CONNECT_ACK",
                      remote_call_.c_str());
            if (!keyConnectAckTone()) transmitFrame(connect_ack_frame_);
            connect_ack_replayed_ = true;
            connect_ack_replayed_at_ms_ = connected_time_ms_;
            return false;
        }

        LOG_MODEM(WARN, "Connection: Rejecting CONNECT (busy, state=%s)",
                  connectionStateToString(state_));
        auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, frame.src_hash);
        transmitFrame(nak.serialize());
        return false;
    } else if (state_ != ConnectionState::DISCONNECTED) {
        LOG_MODEM(WARN, "Connection: Rejecting CONNECT (busy, state=%s)",
                  connectionStateToString(state_));
        auto nak = v2::ConnectFrame::makeConnectNakByHash(local_call_, frame.src_hash);
        transmitFrame(nak.serialize());
        return false;
    }
    return true;
}

// Answer an accepted CONNECT: negotiate the waveform and pick the entry rung from the
// handshake's readings and the forces, commit them, send the CONNECT_ACK and enter CONNECTED.
void Connection::answerConnect(const v2::ConnectFrame& frame, const std::string& src_call,
                               uint8_t remote_caps, WaveformMode remote_pref) {
    // Store callsign if known, otherwise use placeholder with hash for display
    remote_call_ = src_call.empty() ? "REMOTE" : src_call;
    remote_hash_ = frame.src_hash;  // Store hash for routing
    handshake_peer_call_ = src_call;  // as the CONNECT named it, from its address (on_session_callsigns_)
    handshake_peer_hash_ = frame.src_hash;

    ConnectEntryPick p = readConnectEntryInputs(frame, remote_caps, remote_pref);
    negotiateConnectWaveform(p, remote_caps, remote_pref);

    // We are the responder - we received CONNECT and are sending CONNECT_ACK
    is_initiator_ = false;
    handshake_confirmed_ = false;  // Responder waits for first frame to confirm
    responder_handshake_wait_ms_ = responderHandshakeFailSafeMs();

    pickConnectEntryRung(p);
    commitConnectEntryMode(frame, p);
    peer_hears_connect_ack_tone_ = (frame.flags & v2::Flags::CONNECT_TONE_ACK_OK) != 0;
    sendConnectAck(frame, src_call, p);
    const uint32_t responder_handshake_failsafe_ms = responderHandshakeFailSafeMs();
    LOG_MODEM(INFO,
              "Connection: CONNECT_ACK cached for reactive duplicate-CONNECT replay (no timer)");

    // Preserve an operator-forced modulation/rate exactly. Establish the gate
    // before on_connected can synchronously start payload transmission.
    enterConnected(/*automatic_rate_allowed=*/!p.forced_rung);
    responder_handshake_wait_ms_ = responder_handshake_failsafe_ms;
    // NOTE: Don't call on_handshake_confirmed_ yet - wait for first frame from initiator

    // Notify application of initial data mode. snr_is_wire=false: this is the
    // responder's OWN reading, not the peer's wire value. entry_fading:
    // the GUI connect line shows the fading that drove the pick, matching the
    // pooled snr_db it already shows.
    notifyDataModeChanged(p.snr_db, p.entry_fading, /*snr_is_wire=*/false);
}

// The responder's entry inputs: the handshake's pooled SNR and fading, the selection SNR,
// the CONNECT's and this station's forces, and the adaptive ladder's pick.
Connection::ConnectEntryPick Connection::readConnectEntryInputs(const v2::ConnectFrame& frame,
                                                                uint8_t remote_caps,
                                                                WaveformMode remote_pref) {
    // The measured SNR from the modem (set via setMeasuredSNR):
    // this is the connect-SNR-pool aggregate (clustered dB-mean of this
    // handshake's data-aided readings — CONNECT + retry decodes), else the raw
    // last-write-wins scalar when the pool has no qualifying reading. The same
    // value feeds the selection, the CW pick, the CONNECT_ACK wire byte and the
    // logs below, so all views of the pick stay consistent.
    float snr_db = rateSelectionSnrDb();
    // The entry-pick FADING is pooled exactly like the SNR
    // (single-frame fading at Watterson Good scatters 0.24-0.74 around the
    // 0.65 Good/Moderate boundary — one 0.66 CONNECT reading would mis-class a
    // Good channel Moderate -> QPSK R1/4 entry). With a pool that has no
    // fading-carrying reading this IS fading_index_.
    // The pool can only average what it has: a clean first-try handshake gives
    // N_eff=1, so ALSO shrink the classification input by the standard error
    // (entryClassificationFadingIndex — see the sigma provenance there); raw kept
    // in fading_index_ for logs/wire.
    const float entry_fading_raw = rateSelectionFadingIndex();
    const float entry_fading = connection_policy::entryClassificationFadingIndex(
        entry_fading_raw,
        connect_snr_pool_.effectiveCount(
            connectSnrPoolTcMs(), /*handshake_only=*/true,
            /*max_age_ms=*/UINT64_MAX));
    const SNRSource snr_source = measured_snr_source_;
    const bool rate_selection_snr_valid = measured_snr_valid_;
    // #58: SELECTION uses the basis-corrected value (fade-effective reading vs
    // dial-calibrated floors/anchors, connection_policy::connectSelectionSnrDb);
    // the fade basis (dialEquivalentSnrDb) is applied exactly ONCE, here, downstream
    // of the pool aggregation (the pool population is the SAME one the basis was
    // calibrated on, so it composes unchanged).
    const bool selection_snr_data_aided = rateSelectionSnrDataAided();
    const float selection_snr_db =
        connection_policy::connectSelectionSnrDb(snr_db, entry_fading,
                                                 selection_snr_data_aided,
                                                 physical_channel_mean_db_,
                                                 physical_channel_n_,
                                                 physical_channel_spread_db_);

    const Modulation forced_mod = static_cast<Modulation>(frame.initial_modulation);
    const CodeRate forced_rate = static_cast<CodeRate>(frame.initial_code_rate);
    const EnvironmentForcedDataProfile environment_force =
        forcedDataProfileFromEnvironment();
    if (environment_force.malformed) {
        LOG_MODEM(ERROR,
                  "Connection: malformed ULTRA_FORCE_DATA_MOD/RATE profile on "
                  "responder; ignoring the environment override as one unit");
    }
    const Modulation environment_forced_mod = environment_force.modulation;
    const CodeRate environment_forced_rate = environment_force.code_rate;
    const bool environment_forced_rung = environment_force.forced();
    const bool forced_profile =
        forced_mod != Modulation::AUTO || forced_rate != CodeRate::AUTO ||
        frame.data_frame_cw_count != 0 || environment_forced_rung;
    const bool forced_waveform =
        remote_pref != WaveformMode::AUTO ||
        config_.preferred_mode != WaveformMode::AUTO ||
        narrowband_override_ != WaveformMode::AUTO;
    // Rate/channel decisions use the Doppler-coherence-refined fading index: equals the
    // pooled entry fading until enough OFDM data has pooled (so this CONNECT-time pick,
    // with no prior OFDM data, honors the pool), then the Good/Moderate coherence verdict.
    const float rate_fading = connection_policy::coherenceAdjustedFadingIndex(
        entry_fading, coherence_score_, coherence_valid_);
    // Peak-limited transmitter: OFDM is judged at the SNR it will actually get, the MC-DPSK
    // rungs at the measured one (connection_policy::selectLadderRungPaprCorrected).
    const float papr_offset_db = txPaprOffsetDb();
    const float ofdm_selection_snr_db = selection_snr_db - papr_offset_db;
    const auto selected_rung = rate_selection_snr_valid
        ? connection_policy::selectLadderRungPaprCorrected(selection_snr_db, rate_fading,
                                                           papr_offset_db)
        : connection_policy::ladderRungForId(LadderRungId::ROBUST);
    if (rate_selection_snr_valid && papr_offset_db != 0.0f) {
        const auto uncorrected =
            connection_policy::selectLadderRung(selection_snr_db, rate_fading);
        LOG_MODEM(INFO,
                  "Connection: PAPR correction %.1f dB (peak-limited TX): OFDM judged at "
                  "%.1f dB, measured %.1f dB -> %s%s",
                  papr_offset_db, ofdm_selection_snr_db, selection_snr_db, selected_rung.name,
                  uncorrected.id != selected_rung.id
                      ? (isOFDMMode(uncorrected.waveform) ? " (uncorrected pick would be OFDM)"
                                                          : " (uncorrected pick would be MC-DPSK)")
                      : "");
    }
    const bool ladder_selected =
        rate_selection_snr_valid &&
        !forced_profile && !forced_waveform &&
        commonSupportsWaveform(config_.mode_capabilities, remote_caps,
                               selected_rung.waveform);

    ConnectEntryPick p;
    p.snr_db = snr_db;
    p.entry_fading = entry_fading;
    p.snr_source = snr_source;
    p.selection_snr_db = selection_snr_db;
    p.ofdm_selection_snr_db = ofdm_selection_snr_db;
    p.rate_fading = rate_fading;
    p.forced_mod = forced_mod;
    p.forced_rate = forced_rate;
    p.environment_forced_mod = environment_forced_mod;
    p.environment_forced_rate = environment_forced_rate;
    p.environment_forced_rung = environment_forced_rung;
    p.selected_rung = selected_rung;
    p.ladder_selected = ladder_selected;
    return p;
}

void Connection::negotiateConnectWaveform(const ConnectEntryPick& p, uint8_t remote_caps,
                                          WaveformMode remote_pref) {
    if (p.ladder_selected) {
        negotiated_mode_ = p.selected_rung.waveform;
        LOG_MODEM(INFO,
                  "Connection: Adaptive ladder selected %s (SNR=%.1f sel=%.1f (%s), fading=%.2f %s (raw %.2f))",
                  p.selected_rung.name, p.snr_db, p.selection_snr_db,
                  snrSourceToString(p.snr_source), p.entry_fading,
                  connection_policy::fadingLabel(p.entry_fading), fading_index_);
    } else {
        // Forced presets and explicit waveform preferences use capability
        // negotiation (negotiateMode).
        // The CONNECT's force wins over this station's environment, as for the rung below.
        negotiated_mode_ = negotiateMode(
            remote_caps, remote_pref,
            p.forced_mod != Modulation::AUTO ? p.forced_mod : p.environment_forced_mod);
    }

    LOG_MODEM(INFO, "Connection: Negotiated waveform mode: %s",
              waveformModeToString(negotiated_mode_));
}

// The entry rung: the recommendation for the negotiated waveform, the entry caps, the forces
// (the CONNECT's last), and the latent controller's bootstrap rung.
void Connection::pickConnectEntryRung(ConnectEntryPick& p) {
    // If waveform is AUTO, select based on SNR/fading first
    if (negotiated_mode_ == WaveformMode::AUTO) {
        auto rec = recommendWaveformAndRate(p.selection_snr_db, p.rate_fading);
        negotiated_mode_ = rec.waveform;
        LOG_MODEM(INFO, "Connection: Auto-selected waveform %s based on SNR=%.1f (%s), fading=%.2f",
                  waveformModeToString(negotiated_mode_), p.snr_db,
                  snrSourceToString(p.snr_source), p.entry_fading);
    }

    // Get recommended mode based on SNR, fading AND the negotiated waveform
    // This ensures MC-DPSK uses R1/4, OFDM uses appropriate rate, etc.
    recommendDataModeForWaveform(isOFDMMode(negotiated_mode_) ? p.ofdm_selection_snr_db
                                                              : p.selection_snr_db,
                                 p.snr_source, p.rate_fading, negotiated_mode_, p.rec_mod, p.rec_rate);

    if (p.ladder_selected) {
        p.rung_id = p.selected_rung.id;
        if (p.selected_rung.waveform == WaveformMode::MC_DPSK) {
            p.rec_mod = p.selected_rung.modulation;
            p.rec_rate = p.selected_rung.code_rate;
        }
    }

    // Bootstrap safety: the connect-time reading (the data-aided fade-averaged
    // estimate, #58) can overestimate first OFDM frame quality. Start one step more
    // robust when channel is borderline.
    if (isOFDMMode(negotiated_mode_) && entryRateCapsApply()) {
        CodeRate capped = capInitialOFDMRate(p.ofdm_selection_snr_db, p.rate_fading, p.rec_rate, p.rec_mod);
        if (capped != p.rec_rate) {
            LOG_MODEM(INFO, "Connection: Bootstrap cap %s -> %s for initial OFDM setup (SNR=%.1f (%s), fading=%.2f)",
                      codeRateToString(p.rec_rate), codeRateToString(capped), p.snr_db,
                      snrSourceToString(p.snr_source), p.entry_fading);
            p.rec_rate = capped;
        }
    }

    // ULTRA_MAX_OFDM_RATE responder-side bootstrap cap (experiment knob).
    if (const CodeRate cap = operatorMaxOfdmRate();
        cap != CodeRate::AUTO && p.rec_rate > cap) {
        LOG_MODEM(INFO, "Connection: ULTRA_MAX_OFDM_RATE responder cap %s -> %s",
                  codeRateToString(p.rec_rate), codeRateToString(cap));
        p.rec_rate = cap;
    }

    // Exact environment forces have the same final precedence as the serialized
    // CONNECT fields below.  ULTRA_MAX_OFDM_RATE and the entry safety policies are
    // automatic caps; they cannot rewrite an explicit measurement rung.
    if (p.environment_forced_mod != Modulation::AUTO) {
        p.rec_mod = p.environment_forced_mod;
    }
    if (p.environment_forced_rate != CodeRate::AUTO) {
        p.rec_rate = p.environment_forced_rate;
    }

    // Keep the automatic connect verdict as the latent controller's prior;
    // the conservative first-group rung below is only what goes on air.
    const uint8_t automatic_latent_seed_rung =
        isOFDMMode(negotiated_mode_)
            ? coherentRungIndexFor(p.rec_mod, p.rec_rate)
            : kRungIdxNone;

    // The first group goes at QPSK R1/2: the connect sample is MC-DPSK-domain
    // evidence, not a coherent-OFDM payload measurement (five MPG@20 transfers
    // entering at R3/4 completed 11/25 first-group frames; QPSK R1/2 then ran
    // 24/24 groups clean).
    const auto authority_entry = capRxAuthorityInitialRung(
        p.rec_mod, p.rec_rate, entryRateCapsApply(),
        p.environment_forced_rung);
    if (authority_entry.mod != p.rec_mod || authority_entry.rate != p.rec_rate) {
        LOG_MODEM(INFO,
                  "Connection: RX-AUTHORITY measured-entry probe %s %s -> QPSK R1/2 "
                  "(first coherent group owns the next decision)",
                  modulationToString(p.rec_mod), codeRateToString(p.rec_rate));
        p.rec_mod = authority_entry.mod;
        p.rec_rate = authority_entry.rate;
    }

    // Override with forced values if specified
    if (p.forced_mod != Modulation::AUTO) {
        p.rec_mod = p.forced_mod;
        LOG_MODEM(INFO, "Connection: Using FORCED modulation %s from initiator",
                  modulationToString(p.rec_mod));
    }

    if (p.forced_rate != CodeRate::AUTO) {
        p.rec_rate = p.forced_rate;
        LOG_MODEM(INFO, "Connection: Using FORCED code rate %s from initiator",
                  codeRateToString(p.rec_rate));
    }

    // What the negotiated waveform carries (a differential force runs as QPSK on OFDM): the
    // CONNECT_ACK commits that, not the request (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT).
    if (const Modulation carried = connection_policy::committedModulationFor(negotiated_mode_, p.rec_mod);
        carried != p.rec_mod) {
        LOG_MODEM(WARN, "Connection: %s is not carried on %s; committing %s",
                  modulationToString(p.rec_mod), waveformModeToString(negotiated_mode_),
                  modulationToString(carried));
        p.rec_mod = carried;
    }

    p.forced_rung =
        p.environment_forced_rung ||
        p.forced_mod != Modulation::AUTO || p.forced_rate != CodeRate::AUTO;
    latent_bootstrap_rung_ =
        isOFDMMode(negotiated_mode_)
            ? (p.forced_rung
                   ? coherentRungIndexFor(p.rec_mod, p.rec_rate)
                   : automatic_latent_seed_rung)
            : kRungIdxNone;
}

// Commit the entry pick as this station's data mode: the frame's codeword count and the rung id.
void Connection::commitConnectEntryMode(const v2::ConnectFrame& frame, ConnectEntryPick& p) {
    LOG_MODEM(INFO, "Connection: Initial data mode %s %s (SNR=%.1f dB (%s), forced_mod=%d, forced_rate=%d)",
              modulationToString(p.rec_mod), codeRateToString(p.rec_rate), p.snr_db,
              snrSourceToString(p.snr_source),
              static_cast<int>(p.forced_mod), static_cast<int>(p.forced_rate));

    // Set our local data mode immediately
    data_modulation_ = p.rec_mod;
    data_code_rate_ = p.rec_rate;
    arq_.setCodeRate(data_code_rate_);  // Update ARQ for correct total_cw calculation

    // Pick negotiated CW count. Honor initiator's forced value if it sent
    // one (frame.data_frame_cw_count != 0), else auto-pick from rate.
    // We store the result in data_frame_cw_count_ here BEFORE building
    // the CONNECT_ACK so it reflects the value the initiator will see on
    // the wire.
    int negotiated_cw = (frame.data_frame_cw_count != 0)
        ? v2::sanitizeFixedFrameCodewords(frame.data_frame_cw_count)
        : (p.ladder_selected && p.selected_rung.waveform == WaveformMode::MC_DPSK
            ? p.selected_rung.cw_count
            : connection_policy::recommendCWCountForChannel(
                  p.rec_mod, p.rec_rate, negotiated_mode_, p.entry_fading, p.snr_db));

    if (p.rung_id == LadderRungId::UNKNOWN) {
        if (negotiated_mode_ == WaveformMode::MC_DPSK) {
            p.rung_id = connection_policy::rungForMCDPSKConfig(
                p.rec_mod, config_.mc_dpsk_num_carriers,
                config_.mc_dpsk_samples_per_symbol, negotiated_cw).id;
        } else if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
            p.rung_id = LadderRungId::OFDM_CHIRP;
        } else if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
            p.rung_id = LadderRungId::OFDM_NARROW;
        }
    }

    // ULTRA_FRAME_CW env override (responder bootstrap path).
    if (const char* env = std::getenv("ULTRA_FRAME_CW")) {
        const int v = std::atoi(env);
        if (v >= v2::kMinFixedFrameCodewords && v <= v2::kMaxFixedFrameCodewords) {
            LOG_MODEM(INFO, "Connection: ULTRA_FRAME_CW responder override %d -> %d",
                      negotiated_cw, v);
            negotiated_cw = v;
        }
    }
    applyDataMode(p.rec_mod, p.rec_rate, negotiated_cw, p.rung_id);
}

void Connection::sendConnectAck(const v2::ConnectFrame& frame, const std::string& src_call,
                                const ConnectEntryPick& p) {
    const uint8_t cw_byte = static_cast<uint8_t>(data_frame_cw_count_);

    // Prefer full-callsign CONNECT_ACK when the initiator callsign is known,
    // fallback to hash-only ACK when we only have src_hash.
    // Wire fading byte: entry_fading — the SAME treatment as the SNR byte (the
    // pool aggregate), so
    // the initiator's display shows the value that actually drove this pick.
    Bytes ack_data;
    if (!src_call.empty()) {
        auto ack = v2::ConnectFrame::makeConnectAck(local_call_, src_call,
                                                    static_cast<uint8_t>(negotiated_mode_),
                                                    data_modulation_, data_code_rate_,
                                                    p.snr_db, p.entry_fading,
                                                    cw_byte, p.rung_id);
        if (p.forced_rung) {
            ack.flags |= v2::Flags::CONNECT_FORCED_PROFILE;
        }
        if (phy_mask_v1_negotiated_) {
            v2::setPhyMaskV1Capability(ack);
        }
        ack.tx_release_10ms = txRelease10ms();
        ack_data = ack.serialize();
    } else {
        auto ack = v2::ConnectFrame::makeConnectAckByHash(local_call_, frame.src_hash,
                                                           static_cast<uint8_t>(negotiated_mode_),
                                                           data_modulation_, data_code_rate_,
                                                           p.snr_db, p.entry_fading,
                                                           cw_byte, p.rung_id);
        if (p.forced_rung) {
            ack.flags |= v2::Flags::CONNECT_FORCED_PROFILE;
        }
        if (phy_mask_v1_negotiated_) {
            v2::setPhyMaskV1Capability(ack);
        }
        ack.tx_release_10ms = txRelease10ms();
        ack_data = ack.serialize();
    }
    // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001): the same answer in one tone burst, to an
    // initiator that hears one, when every field fits the word and the tone is the shorter.
    connect_ack_sent_as_tone_ = false;
    if (peer_hears_connect_ack_tone_ && on_transmit_connect_ack_tone_) {
        v2::ConnectAckTone a;
        a.waveform = negotiated_mode_;
        a.modulation = data_modulation_;
        a.code_rate = data_code_rate_;
        a.cw_count = data_frame_cw_count_;
        a.rung = p.rung_id;
        a.forced_profile = p.forced_rung;
        a.phy_mask_v1 = phy_mask_v1_negotiated_;
        a.snr_db = p.snr_db;
        a.fading_index = p.entry_fading;
        a.tx_release_ms = 10u * txRelease10ms();
        const auto back = v2::unpackConnectAckWord(v2::packConnectAckWord(a));
        const bool fits = back && back->waveform == a.waveform && back->modulation == a.modulation &&
                          back->code_rate == a.code_rate && back->cw_count == a.cw_count &&
                          back->rung == a.rung;
        if (fits) {
            connect_ack_tone_payload_ = v2::connectAckTonePayload(v2::packConnectAckWord(a));
            connect_ack_tone_domain_ =
                v2::connectAckCrcDomain(frame.src_hash, v2::hashCallsign(local_call_));
            connect_ack_tone_narrowband_ = narrowband_override_ == WaveformMode::OFDM_NARROW;
            connect_ack_sent_as_tone_ = true;
            if (!keyConnectAckTone()) connect_ack_sent_as_tone_ = false;
        }
    }
    connect_ack_frame_ = ack_data;
    if (connect_ack_sent_as_tone_) {
        LOG_MODEM(INFO, "Connection: Sent CONNECT_ACK as a tone burst (domain 0x%03X, SNR=%.1f dB (%s))",
                  static_cast<unsigned>(connect_ack_tone_domain_), p.snr_db,
                  snrSourceToString(p.snr_source));
        return;
    }
    LOG_MODEM(INFO, "Connection: Sending CONNECT_ACK (%zu bytes, SNR=%.1f dB (%s))",
              ack_data.size(), p.snr_db, snrSourceToString(p.snr_source));
    transmitFrame(ack_data);

    // Cache the ACK for collision-safe reactive replay.  Never key this full
    // 8.3 s control frame on a timer: it overlaps the initiator's CONNECT
    // retry on a half-duplex channel. A decoded duplicate CONNECT is the
    // only proof that the peer's retry body has ended and replay is safe.
    connect_ack_frame_ = ack_data;
}

void Connection::handleConnectAck(const v2::ConnectFrame& frame, const std::string& src_call) {
    if (state_ != ConnectionState::CONNECTING) {
        LOG_MODEM(DEBUG, "Connection: Ignoring CONNECT_ACK (state=%s)",
                  connectionStateToString(state_));
        return;
    }

    // BUG-MC-RETRY-SPURIOUS: new session on the initiator side — clear the
    // MODE_CHANGE dedup tuple (see handleConnect for the responder-side clear).
    last_applied_mode_change_valid_ = false;
    notePeerTxRelease(frame);

    // Get negotiated waveform mode from ConnectFrame
    WaveformMode mode = static_cast<WaveformMode>(frame.negotiated_mode);
    negotiated_mode_ = mode;
    setPhyMaskV1Negotiated(hasPhyMaskV1Capability(config_.mode_capabilities) &&
                           v2::hasPhyMaskV1Capability(frame));

    // Get initial data mode from CONNECT_ACK (eliminates separate MODE_CHANGE)
    Modulation init_mod = static_cast<Modulation>(frame.initial_modulation);
    CodeRate init_rate = static_cast<CodeRate>(frame.initial_code_rate);
    float snr_db = v2::decodeSNR(frame.measured_snr);
    float peer_fading = v2::decodeFadingIndex(frame.mode_capabilities);

    // The responder commits what the negotiated waveform carries (a differential force runs as
    // QPSK on OFDM); compare against the same rule, not the raw request.
    const bool forced_mod_conflict =
        outbound_forced_modulation_ != Modulation::AUTO &&
        init_mod != connection_policy::committedModulationFor(mode, outbound_forced_modulation_);
    const bool forced_rate_conflict =
        outbound_forced_code_rate_ != CodeRate::AUTO &&
        init_rate != outbound_forced_code_rate_;
    if (forced_mod_conflict || forced_rate_conflict) {
        LOG_MODEM(ERROR,
                  "Connection: CONNECT_ACK conflicts with explicit outbound profile "
                  "(requested=%s %s, acknowledged=%s %s); aborting to prevent PHY split",
                  modulationToString(outbound_forced_modulation_),
                  codeRateToString(outbound_forced_code_rate_),
                  modulationToString(init_mod), codeRateToString(init_rate));
        enterDisconnected("CONNECT_ACK forced-profile conflict");
        return;
    }

    // CONNECT_ACK is the responder/rate-authority's committed physical profile.  Never
    // rewrite it locally: the responder already applied its automatic MAX cap before
    // serializing the ACK, while a unilateral initiator cap creates an immediate PHY
    // split (especially when explicit CONNECT force fields intentionally outrank MAX).

    // Negotiated CW count from responder. Falls back to recommendCWCount(rate)
    // if responder advertised 0 (interoperability with un-upgraded peer that
    // hasn't been built since the protocol change — defensive only).
    int negotiated_cw = (frame.data_frame_cw_count != 0)
        ? v2::sanitizeFixedFrameCodewords(frame.data_frame_cw_count)
        : connection_policy::recommendCWCount(init_mod, init_rate, negotiated_mode_);

    // Apply the initial data mode immediately.
    // ULTRA_FRAME_CW env override (initiator CONNECT_ACK path).
    if (const char* env = std::getenv("ULTRA_FRAME_CW")) {
        const int v = std::atoi(env);
        if (v >= v2::kMinFixedFrameCodewords && v <= v2::kMaxFixedFrameCodewords) {
            LOG_MODEM(INFO, "Connection: ULTRA_FRAME_CW initiator override %d -> %d",
                      negotiated_cw, v);
            negotiated_cw = v;
        }
    }
    applyDataMode(init_mod, init_rate, negotiated_cw, frame.ladder_rung_id);

    // Update remote callsign if we got it from the frame
    if (!src_call.empty() && (remote_call_.empty() || remote_call_ == "REMOTE")) {
        remote_call_ = src_call;
    }
    handshake_peer_call_ = src_call;  // as the CONNECT_ACK named it, from its address
    handshake_peer_hash_ = frame.src_hash;

    LOG_MODEM(INFO, "Connection: Connected to %s (waveform=%s, data=%s %s, SNR=%.1f dB (wire_peer), peer_fading=%.2f)",
              remote_call_.c_str(), waveformModeToString(negotiated_mode_),
              modulationToString(data_modulation_), codeRateToString(data_code_rate_), snr_db, peer_fading);

    // We are the initiator - we sent CONNECT and received CONNECT_ACK
    is_initiator_ = true;
    handshake_confirmed_ = true;  // Handshake complete for initiator
    responder_handshake_wait_ms_ = 0;

    const bool outbound_forced_rung =
        outbound_forced_modulation_ != Modulation::AUTO ||
        outbound_forced_code_rate_ != CodeRate::AUTO;
    const bool responder_forced_rung =
        (frame.flags & v2::Flags::CONNECT_FORCED_PROFILE) != 0;
    if (responder_forced_rung && !outbound_forced_rung) {
        LOG_MODEM(INFO,
                  "Connection: responder marked CONNECT_ACK profile operator-forced; "
                  "pinning automatic rate movement for this QSO");
    }
    enterConnected(
        /*automatic_rate_allowed=*/!(outbound_forced_rung || responder_forced_rung));

    // Initiator can switch to negotiated waveform immediately
    if (on_handshake_confirmed_) {
        on_handshake_confirmed_();
    }

    // Notify application of initial data mode (wire: the responder's reading,
    // echoed in CONNECT_ACK)
    notifyDataModeChanged(snr_db, peer_fading, /*snr_is_wire=*/true);
}

void Connection::handleConnectNak(const v2::ConnectFrame& frame, const std::string& src_call) {
    if (state_ != ConnectionState::CONNECTING) {
        return;
    }

    LOG_MODEM(WARN, "Connection: Connection rejected by %s", remote_call_.c_str());
    stats_.connects_failed++;
    enterDisconnected("Connection rejected");
}

// =============================================================================
// DISCONNECT HANDLERS
// =============================================================================

void Connection::handleDisconnect(const v2::ControlFrame& frame, const std::string& src_call) {
    if (state_ == ConnectionState::DISCONNECTED) {
        return;
    }

    const bool crossed_close = state_ == ConnectionState::DISCONNECTING;

    LOG_MODEM(INFO, "Connection: Disconnect from %s", remote_call_.c_str());

    // The close's ACK identifies this station: the session's last word from it (INV-STATION-ID-001).
    auto ack = v2::ControlFrame::makeCloseAck(local_call_, remote_call_);
    close_.ack_frame = ack.serialize();

    if (close_.grace) {
        // Already in grace period from a previous DISCONNECT — reset first so
        // synchronous host callbacks always observe the renewed close lifetime.
        LOG_MODEM(INFO, "Connection: Re-sent disconnect ACK (retransmit detected)");
        close_.grace_ms = disconnectResponderGraceMs();
        close_.ack_retransmit_ms = disconnectAckRetransmitMs();
        close_.ack_epoch_elapsed_ms = 0;
        close_.ack_repeat_count = crossed_close
            ? disconnectAckMaxProactiveRepeats()
            : 0;
        setDisconnectTeardownActive(true);
        close_.ack_mcdpsk = last_rx_frame_mcdpsk_;
        close_.ack_mod = last_rx_frame_mcdpsk_mod_;
        answerOnArrivalWaveform(ControlKind::DisconnectAck, close_.ack_mcdpsk, "DISCONNECT ack", close_.ack_mod);
        transmitFrame(close_.ack_frame);
        return;
    }

    // Enter grace period: stay connected so we can re-send ACK if initiator retransmits
    // A local disconnect() already counted this session.  Receiving the peer's
    // matching close intent while DISCONNECTING is one mutual close, not a second
    // disconnect event.
    if (!crossed_close) {
        stats_.disconnects++;
    }
    close_.grace = true;
    close_.grace_ms = disconnectResponderGraceMs();
    close_.ack_retransmit_ms = disconnectAckRetransmitMs();
    close_.ack_epoch_elapsed_ms = 0;
    close_.ack_repeat_count = crossed_close
        ? disconnectAckMaxProactiveRepeats()
        : 0;
    setDisconnectTeardownActive(true);
    close_.ack_mcdpsk = last_rx_frame_mcdpsk_;
        close_.ack_mod = last_rx_frame_mcdpsk_mod_;
    answerOnArrivalWaveform(ControlKind::DisconnectAck, close_.ack_mcdpsk, "DISCONNECT ack", close_.ack_mod);
    transmitFrame(close_.ack_frame);
    if (!crossed_close && on_peer_closed_) {
        on_peer_closed_();  // BUG-TNC-PEER-DISCONNECTED-LATE: the host learns now, not after the grace
    }
    if (crossed_close) {
        LOG_MODEM(INFO,
                  "Connection: Crossed DISCONNECT received; suppressing local retries "
                  "during mutual-close grace");
    }
    LOG_MODEM(INFO,
              "Connection: Disconnect ACK sent, grace period %ums "
              "(up to %d proactive repeats every %ums; duplicate re-ACK reactive)",
              close_.grace_ms, crossed_close
                  ? 0
                  : disconnectAckMaxProactiveRepeats(),
              close_.ack_retransmit_ms);
}

// =============================================================================
// MODE CHANGE HANDLING
// =============================================================================

void Connection::handleModeChange(const v2::ControlFrame& frame, const std::string& src_call) {
    if (state_ != ConnectionState::CONNECTED) {
        LOG_MODEM(DEBUG, "Connection: Ignoring MODE_CHANGE (not connected)");
        return;
    }

    // Parse MODE_CHANGE payload
    auto info = frame.getModeChangeInfo();

    // BUG-MC-RETRY-SPURIOUS: dedup re-arriving copies of an ALREADY-APPLIED
    // MODE_CHANGE (the sender's diversity copies and its request-time-anchored
    // spurious retries, which arrive in trough exchanges even when copy #1 was ACKed).
    // Re-applying is not idempotent from the operator's seat: it re-notifies the GUI
    // (duplicate [MODE] lines) and re-runs the mode application. The duplicate
    // DOES carry information: the sender may have missed our ACKs. Calibrated
    // response = exactly ONE re-ACK copy per duplicate reception (any staggered
    // repeats from the first reception still drain independently). Dedup keys on the
    // (seq, mod, rate) tuple — see the state block in connection.hpp for the
    // seq-reuse rationale.
    if (last_applied_mode_change_valid_ &&
        frame.seq == last_applied_mode_change_seq_ &&
        info.modulation == last_applied_mode_change_mod_ &&
        info.code_rate == last_applied_mode_change_rate_) {
        auto dup_ack = v2::ControlFrame::makeAck(local_call_, remote_call_, frame.seq);
        transmitFrame(dup_ack.serialize());
        LOG_MODEM(INFO,
                  "Connection: duplicate MODE_CHANGE seq=%u (%s %s) from %s — mode already applied; single re-ACK only",
                  static_cast<unsigned>(frame.seq),
                  modulationToString(info.modulation),
                  codeRateToString(info.code_rate),
                  remote_call_.c_str());
        return;
    }

    const char* reason_str = "unknown";
    switch (info.reason) {
        case v2::ModeChangeReason::CHANNEL_IMPROVED: reason_str = "channel improved"; break;
        case v2::ModeChangeReason::CHANNEL_DEGRADED: reason_str = "channel degraded"; break;
        case v2::ModeChangeReason::USER_REQUEST:     reason_str = "user request"; break;
        case v2::ModeChangeReason::INITIAL_SETUP:    reason_str = "initial setup"; break;
        case v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT:
            reason_str = "startup probe timeout";
            break;
        case v2::ModeChangeReason::STARTUP_PROBE_BEGIN:
            reason_str = "startup probe begin";
            break;
    }

    LOG_MODEM(INFO, "Connection: MODE_CHANGE from %s: %s %s (SNR=%.1f dB (wire_peer), fading=%.2f, reason=%s)",
              remote_call_.c_str(),
              modulationToString(info.modulation),
              codeRateToString(info.code_rate),
              info.snr_db,
              info.fading_index,
              reason_str);

    if (info.reason == v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT) {
        // The sender got no ACK for the one-shot target group.  It is synchronizing
        // back before any retransmission; consume the receiver's standing probe so a
        // later clean base group cannot re-arm the same QSO experiment.
        if (latent_startup_probe_waiting_) {
            failClosedLatentStartupProbeUnknown("peer reported startup-probe timeout");
        } else {
            // The target may have decoded and our success ACK may be what was lost.
            // The sender's timeout verdict still wins: both ends must converge on the
            // base and the same QSO must not recreate the one-shot probe.
            latent_startup_probe_spent_ = true;
            latent_startup_probe_clean_groups_ = 0;
            latent_startup_probe_pending_base_groups_ = 0;
            latent_startup_probe_rollback_pending_ = true;
            latent_startup_probe_failed_ = true;
            const uint8_t current = coherentRungIndexFor(
                data_modulation_, data_code_rate_);
            rx_authority_cmd_ =
                (current != kRungIdxNone && current < kRungIdxQpskR12)
                    ? current
                    : kRungIdxQpskR12;
        }
    }

    // Update local state and refresh the ARQ profile for the new fixed-frame
    // capacity/window/timing. The requester waits for this ACK before sending
    // more DATA in the new mode. The cw_count field in MODE_CHANGE is the
    // requester's chosen value — receiver applies it directly so both peers
    // stay in lockstep on frame geometry.
    applyDataMode(info.modulation, info.code_rate,
                  info.data_frame_cw_count, info.ladder_rung_id);

    // BUG-MC-RETRY-SPURIOUS: record what we just applied so duplicate copies
    // of this exact request short-circuit above (single re-ACK, no re-apply).
    last_applied_mode_change_valid_ = true;
    last_applied_mode_change_seq_ = frame.seq;
    last_applied_mode_change_mod_ = info.modulation;
    last_applied_mode_change_rate_ = info.code_rate;

    // Send ONE immediate ACK for the MODE_CHANGE. Extra copies a fraction of a second
    // later share the same fade (at fD=0.18 Hz, Tc=2.3 s, three copies are lost
    // together) and risk keying over DATA; the requester's CCA-gated retry supplies the
    // time diversity, and a duplicate request earns one fresh ACK.
    auto ack = v2::ControlFrame::makeAck(local_call_, remote_call_, frame.seq);
    const Bytes ack_data = ack.serialize();
    transmitFrame(ack_data);

    // Notify application of mode change (wire: the requester's embedded reading)
    notifyDataModeChanged(info.snr_db, info.fading_index, /*snr_is_wire=*/true);

    runDeferredArqRefill();
}

void Connection::handleTurnover(const v2::ControlFrame& frame, const std::string& src_call) {
    (void)frame;
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }

    noteTurnoverForRequest(last_rx_frame_mcdpsk_);
    // A TURNOVER is the sender's statement that its stream is over: no station yields while it is
    // SENDING a file or has data in flight (maybeYieldDataTurn; the interactive first-turn yield needs
    // an idle file layer; the reasserted and orphaned-turn TURNOVERs come from a station without the
    // turn, and a file only starts with it). Still RECEIVING here means the peer abandoned the
    // transfer and its FILE_CANCEL was lost (BUG-FILE-LOST-CANCEL-RECEIVER-STUCK).
    if (file_transfer_.getState() == FileTransferState::RECEIVING) {
        LOG_MODEM(WARN, "Connection: RX TURNOVER from %s while receiving a file: the peer ended it "
                  "(its FILE_CANCEL lost); abandoning the receive",
                  src_call.empty() ? remote_call_.c_str() : src_call.c_str());
        file_transfer_.abandonReceive();
    }
    turn_.acquire();
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = 0;
    resetDataTurnFairness();
    // The TURNOVER decoded only once its last sample arrived, and the peer sends nothing after
    // it (one TURNOVER, no repeat): it now waits for our first DATA. What is left of its key-down
    // is the TX tail; our own TX lead-in then covers its T/R recovery (5-30 ms on a real rig).
    // Holding a whole full-anchored control frame (~1.4 s on wideband OFDM) instead loses the
    // first DATA of a turn no less often (TNC Good 15 dB, 20 paired seeds: 4/40 vs 5/40, fading
    // on a single QPSK R2/3 frame) and makes every clean turn 1.4 s longer.
    armDataTurnTxGuard(static_cast<uint32_t>(connection_policy::kDefaultTxTailMs));

    LOG_MODEM(INFO, "Connection: RX TURNOVER from %s; local station is now ISS",
              src_call.empty() ? remote_call_.c_str() : src_call.c_str());

    // We just took the DATA turn. Our first transmission must carry a full
    // chirp+LTS anchor so the peer (which has only tracked the previous sender's
    // timing) can re-acquire us — without it the half-duplex B2F exchange stalls
    // on endless "burst marker timing retry" (BUG-TNC-B2F-001). Set the encoder's
    // one-shot full-preamble BEFORE draining any queued payload below.
    if (on_data_turn_acquired_) {
        on_data_turn_acquired_();
    }

    runDeferredArqRefill();
    sendNextQueuedPayloadIfReady();
}

void Connection::handleTurnRequest(const v2::ControlFrame& frame, const std::string& src_call) {
    (void)frame;
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }

    if (!turn_.localHolds()) {
        if (turn_.yieldedWaitingForPeerData()) {
            auto turnover = v2::ControlFrame::makeTurnover(local_call_, remote_call_);
            LOG_MODEM(INFO,
                      "Connection: RX TURN_REQUEST from %s while waiting for peer DATA; reasserting TURNOVER",
                      src_call.empty() ? remote_call_.c_str() : src_call.c_str());
            answerOnArrivalWaveform(ControlKind::Turnover, last_rx_frame_mcdpsk_, "TURNOVER (reasserted)", last_rx_frame_mcdpsk_mod_);
            if (on_light_control_once_) on_light_control_once_();
            transmitFrame(turnover.serialize());
            turn_.setRequestPending(false);
            turn_request_retransmit_ms_ = 0;
            turn_request_holdoff_ms_ = turnRequestHoldoffAfterDataMs();
            armDataTurnTxGuard(dataTurnControlGuardMs());
            return;
        }
        // Neither station holds the turn: only a station without it sends TURN_REQUEST, and we do
        // not have it either. That happens when a TURNOVER is lost - the yielding side believes
        // the peer took the turn, the peer never heard it - and both would wait for the other
        // forever (BUG-ORPHANED-DATA-TURN).
        // Grant it. If we want the turn too, the initiator keeps its claim and the responder
        // grants, so the two can never both take it.
        const bool we_want_turn = hasLocalDataWaitingForTurn();
        if (we_want_turn && is_initiator_) {
            LOG_MODEM(INFO,
                      "Connection: RX TURN_REQUEST from %s with the turn orphaned; both want it, "
                      "the initiator keeps its request",
                      src_call.empty() ? remote_call_.c_str() : src_call.c_str());
            return;
        }
        auto turnover = v2::ControlFrame::makeTurnover(local_call_, remote_call_);
        LOG_MODEM(INFO,
                  "Connection: RX TURN_REQUEST from %s with the turn orphaned; granting it (TURNOVER)",
                  src_call.empty() ? remote_call_.c_str() : src_call.c_str());
        answerOnArrivalWaveform(ControlKind::Turnover, last_rx_frame_mcdpsk_, "TURNOVER (orphaned turn)", last_rx_frame_mcdpsk_mod_);
        if (on_light_control_once_) on_light_control_once_();
        transmitFrame(turnover.serialize());
        turn_.setYieldedWaiting(true);
        yielded_turn_wait_ms_ = 0;
        turn_.setRequestPending(false);
        turn_request_retransmit_ms_ = 0;
        turn_request_holdoff_ms_ = turnRequestHoldoffAfterDataMs();
        armDataTurnTxGuard(dataTurnControlGuardMs());
        return;
    }

    turn_.setPeerRequested(true);
    peer_turn_request_mcdpsk_ = last_rx_frame_mcdpsk_;
    peer_turn_request_mod_ = last_rx_frame_mcdpsk_mod_;
    LOG_MODEM(INFO, "Connection: RX TURN_REQUEST from %s",
              src_call.empty() ? remote_call_.c_str() : src_call.c_str());
    maybeYieldDataTurn();
}

void Connection::handleFileCancel(const v2::ControlFrame& frame, const std::string& src_call) {
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }

    // A FILE_CANCEL acts on the transfer in flight that it names (its id; 0 from an older peer names
    // whatever is in flight) - never on our not-yet-started queued file, which the peer knows nothing
    // of. One naming another transfer is a confirmation of an earlier cancel: the next file, already
    // started or still queued, is left alone (BUG-FILE-CANCEL-NAMES-NO-TRANSFER).
    const uint8_t named = frame.fileCancelTransferId();
    const bool in_flight = file_transfer_.isBusy();
    const uint8_t active = file_transfer_.activeTransferId();
    LOG_MODEM(INFO, "Connection: RX FILE_CANCEL from %s (transfer %u; in flight: %u)",
              src_call.empty() ? remote_call_.c_str() : src_call.c_str(),
              static_cast<unsigned>(named), static_cast<unsigned>(active));

    const bool names_in_flight = in_flight && (named == 0 || active == 0 || named == active);
    if (!names_in_flight) {
        if (file_cancel_reassert_ms_ > 0 && (named == 0 || named == file_cancel_id_)) {
            LOG_MODEM(INFO, "Connection: RX FILE_CANCEL confirmation; cancel reassertion cleared");
            clearFileCancelReassertion();
            file_cancel_rx_drain_ms_ = 0;
            file_cancel_confirm_pending_ = false;
        } else {
            LOG_MODEM(INFO, "Connection: RX FILE_CANCEL of no transfer in flight; ignoring");
        }
        return;
    }

    const bool was_local_iss = turn_.localHolds();
    file_cancel_id_ = named != 0 ? named : active;  // our confirmation names it
    file_transfer_.cancel("Transfer cancelled");
    clearFileTransferArqState();
    file_cancel_rx_drain_ms_ = FILE_CANCEL_RX_DRAIN_MS;
    armDataTurnTxGuard(fileCancelTxGuardMs());
    file_cancel_confirm_pending_ = true;
    turn_.setYieldPending(false);
    resetDataTurnFairness();

    if (was_local_iss) {
        // A FILE_CANCEL aborts the file transfer, not the DATA turn. If the peer
        // cancelled while receiving our file, we keep ISS ownership so locally
        // queued operator payloads can go out immediately after the abort.
        turn_.setPeerRequested(false);
        turn_.setRequestPending(false);
        turn_request_retransmit_ms_ = 0;
        turn_request_holdoff_ms_ = 0;
    } else {
        turn_.setRequestPending(false);
        turn_request_retransmit_ms_ = 0;
        sendTurnRequestIfNeeded();
    }

    sendNextQueuedPayloadIfReady();
}

void Connection::requestModeChange(Modulation new_mod, CodeRate new_rate,
                                    float measured_snr, uint8_t reason) {
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        LOG_MODEM(WARN,
                  "Connection: Cannot request mode change (link is not data-ready)");
        return;
    }

    // Don't send new MODE_CHANGE if one is already pending
    if (mode_change_pending_) {
        LOG_MODEM(DEBUG, "Connection: MODE_CHANGE already pending, ignoring request");
        return;
    }

    // When the wire value is the stale sentinel, say SO and say what the geometry was
    // actually decided on. Without this the log reads `SNR=-10.0` and gives no hint that
    // the decision used something else.
    if (connection_policy::isStaleSnrSentinel(measured_snr)) {
        LOG_MODEM(INFO,
                  "Connection: Requesting MODE_CHANGE to %s %s (wire SNR=unknown/stale; decided on %.1f dB (%s))",
                  modulationToString(new_mod), codeRateToString(new_rate),
                  decisionSnrDb(), snrSourceToString(measured_snr_source_));
    } else {
        LOG_MODEM(INFO, "Connection: Requesting MODE_CHANGE to %s %s (SNR=%.1f dB (%s))",
                  modulationToString(new_mod), codeRateToString(new_rate), measured_snr,
                  snrSourceToString(measured_snr_source_));
    }

    // Store pending mode change parameters for retry
    pending_modulation_ = new_mod;
    pending_code_rate_ = new_rate;
    pending_snr_db_ = measured_snr;
    // Freshness-gated like the SNR byte (ungated, peer_fading can sit frozen on the
    // wire for 300+ s); stale -> -1 -> wire "unknown" -> receiver's n/a render.
    pending_fading_index_ = wireFadingIndex();
    pending_reason_ = reason;
    // A rung the receiver commanded keeps that provenance until the ACK applies it
    // (BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP: the commit runs outside the command's scope).
    pending_mode_change_receiver_commanded_ = receiver_commanded_geometry_change_;
    mode_change_pending_ = true;
    mode_change_retry_count_ = 0;
    mode_change_timeout_ms_ = modeChangeRetryMs();
    mode_change_busy_holding_ = false;
    mode_change_busy_hold_ms_ = 0;
    pending_ladder_rung_id_ = currentLadderRungId();

    // CW count for the new rung: uses the Doppler-coherence-REFINED fading index
    // (BUG-DOPPLER-COHERENCE-MODECHANGE-WIPE follow-through: this is the mid-stream
    // negotiate site, where the coherence verdict CAN be valid — equals the raw
    // fading_index until it is).
    // measured_snr is the WIRE value and may be the stale sentinel (-10.0 = "no
    // measurement"). It is correct to REPORT that, but a CW recommendation made from
    // it would read a healthy link as catastrophic and pick the most conservative
    // geometry. Decide on the last real measurement instead; the wire byte is
    // unaffected (pending_snr_db_ above still carries the honest "unknown").
    pending_cw_count_ = static_cast<uint8_t>(connection_policy::recommendCWCountForChannel(
        new_mod, new_rate, negotiated_mode_,
        connection_policy::coherenceAdjustedFadingIndex(
            fading_index_, coherence_score_, coherence_valid_),
        decisionSnrDb()));

    mode_change_seq_++;
    auto frame = v2::ControlFrame::makeModeChange(local_call_, remote_call_,
                                                   mode_change_seq_, new_mod, new_rate,
                                                   measured_snr, fading_index_, reason,
                                                   pending_cw_count_,
                                                   pending_ladder_rung_id_);
    transmitFrame(frame.serialize());

    // NOTE: Don't update local mode until ACK is received
    // This prevents mode mismatch if the remote doesn't receive our MODE_CHANGE
}

// =============================================================================
// DATA PAYLOAD HANDLING
// =============================================================================

void Connection::handleDataPayload(const Bytes& payload, bool more_data,
                                   v2::FrameType frame_type, uint8_t flags) {
    if (payload.empty()) {
        return;
    }

    // EPOCH_REBASE also appears at ordinary same-epoch window boundaries, so the
    // bit alone is not an application-object reset. A changed epoch is: every fragment of an
    // object carries the epoch it started in (a re-grid resumes it under the new one with
    // OBJECT_RESUME), so a frame of another era proves the sender abandoned the object. ARQ
    // discards its slots at that adoption; application reassembly must follow. Not only on the
    // era's rebase frame: in the unanchored interregnum (the rebase frame lost) the ARQ salvages
    // the era's FILE frames without it, and the file's FINAL chunk then completed the dead object
    // (BUG-SALVAGE-COMPLETES-STALE-OBJECT). A below-window salvage is an OLD frame (an earlier
    // era's, already delivered): it proves nothing about the object being reassembled now.
    const uint8_t frame_epoch = v2::epochFromFlags(flags);
    if (rx_reassembly_active_ && frame_epoch != rx_reassembly_epoch_ &&
        !arq_.lastRxWasBelowWindowSalvage()) {
        LOG_MODEM(WARN,
                  "Connection: Dropping %zu-byte stale RX fragment prefix at move-epoch change %u -> %u",
                  rx_reassembly_buffer_.size(),
                  static_cast<unsigned>(rx_reassembly_epoch_),
                  static_cast<unsigned>(frame_epoch));
        // Keep an identified object's prefix for its OBJECT_RESUME (BUG-OBJECT-REGRID-RESTARTS):
        // the sender resumes from what it saw retired in order, which this prefix covers.
        if (rx_reassembly_buffer_.size() >= kMessageObjectPrefixBytes &&
            (rx_reassembly_buffer_[0] == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) ||
             rx_reassembly_buffer_[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT))) {
            rx_resume_stash_ = std::move(rx_reassembly_buffer_);
        }
        rx_reassembly_buffer_.clear();
        rx_reassembly_active_ = false;
        rx_reassembly_overflow_ = false;
        rx_reassembly_binary_ = false;
    }
    // The first frame of a resumed object: rebuild its wire bytes from the kept prefix and go on
    // as if the object had never been interrupted.
    if (!rx_reassembly_active_ && payload.size() >= kObjectResumeHeaderBytes &&
        payload[0] == static_cast<uint8_t>(PayloadType::OBJECT_RESUME)) {
        const uint8_t type = payload[1];
        const uint8_t object_id = payload[2];
        const uint32_t off = (static_cast<uint32_t>(payload[3]) << 16) |
                             (static_cast<uint32_t>(payload[4]) << 8) |
                             static_cast<uint32_t>(payload[5]);
        const bool object_type =
            type == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) ||
            type == static_cast<uint8_t>(PayloadType::BINARY_OBJECT);
        Bytes rebuilt;
        if (!object_type) {
            LOG_MODEM(WARN, "Connection: OBJECT_RESUME of unknown object type 0x%02X; discarding",
                      static_cast<unsigned>(type));
            rebuilt = {kUnresumableObjectMarker};
        } else if (rx_resume_stash_.size() >= off && off >= kMessageObjectPrefixBytes &&
            rx_resume_stash_[0] == type && rx_resume_stash_[1] == object_id) {
            rebuilt.assign(rx_resume_stash_.begin(), rx_resume_stash_.begin() + off);
            LOG_MODEM(INFO, "Connection: Resuming object id=%u at byte %u (held %zu)",
                      static_cast<unsigned>(object_id), off, rx_resume_stash_.size());
        } else if (messageObjectAlreadyDelivered(object_id)) {
            rebuilt = {type, object_id};  // dropped as a duplicate when it completes
        } else {
            // The sender resumes only from fragments this end retired in order, so this is a
            // broken contract, not a channel event: never present a gapped object as content.
            LOG_MODEM(ERROR,
                      "Connection: OBJECT_RESUME id=%u at byte %u without its prefix (held %zu, "
                      "id %u); discarding the object",
                      static_cast<unsigned>(object_id), off, rx_resume_stash_.size(),
                      rx_resume_stash_.size() >= 2 ? static_cast<unsigned>(rx_resume_stash_[1]) : 0u);
            rebuilt = {kUnresumableObjectMarker};
        }
        rx_resume_stash_.clear();
        rebuilt.insert(rebuilt.end(), payload.begin() + kObjectResumeHeaderBytes, payload.end());
        handleDataPayload(rebuilt, more_data, frame_type,
                          static_cast<uint8_t>(flags & ~v2::Flags::EPOCH_REBASE));
        return;
    }
    turn_.setPeerDataSinceConnect(true);
    turn_.setYieldedWaiting(false);
    turn_request_holdoff_ms_ = turnRequestHoldoffAfterDataMs();
    ms_since_peer_data_ = 0;

    const bool binary_payload =
        frame_type == v2::FrameType::DATA_START ||
        frame_type == v2::FrameType::DATA_CONT ||
        frame_type == v2::FrameType::DATA_END;

    // Only a frame that can start a payload is the file layer's: inside a message's reassembly a
    // fragment's first byte is content, and one that reads 0x01-0x03 would be taken as a FILE_*
    // frame and cut out of the object (BUG-FRAGMENT-ROUTED-AS-FILE: ~1 % of binary fragments).
    // That holds while a file is being received too (until 2026-12-10 the guard stood down then, and
    // a message sent after a file whose FILE_CANCEL was lost lost its 0x01/0x02 fragments to the
    // stale receive - and a 0x01 one opened a phantom receive; BUG-MESSAGE-FRAGMENT-EATEN-BY-STALE-FILE).
    const bool mid_object = rx_reassembly_active_;
    const bool in_order = !arq_.lastRxWasBelowWindowSalvage();
    if (!binary_payload && !mid_object && file_transfer_.processPayload(payload, more_data, in_order)) {
        LOG_MODEM(DEBUG, "Connection: Processed file transfer payload (%zu bytes)",
                  payload.size());
        return;
    }
    // The sender runs one operation at a time: a message or binary object starts only once its file
    // is no longer SENDING and every frame of it was acknowledged (hasLocalOutboundDataTurn), and no
    // file starts while an object's fragments are pending. So an in-order payload the file layer does
    // not own, arriving while a file is being received, is the sender's statement that the file is
    // over - abandoned, its FILE_CANCEL lost: reported cancelled, its late frames dropped
    // (INV-FILE-START-ORDER-001, as an in-order FILE_START of another transfer).
    if (in_order && file_transfer_.getState() == FileTransferState::RECEIVING) {
        LOG_MODEM(INFO, "Connection: in-order %s while receiving a file: the sender abandoned the file",
                  mid_object ? "object fragment" : "payload");
        file_transfer_.abandonReceive();
    }

    if (more_data) {
        if (rx_reassembly_active_ &&
            rx_reassembly_binary_ != binary_payload) {
            LOG_MODEM(WARN,
                      "Connection: RX fragment kind changed mid-object; discarding %zu stale bytes",
                      rx_reassembly_buffer_.size());
            rx_reassembly_buffer_.clear();
            rx_reassembly_active_ = false;
            rx_reassembly_overflow_ = false;
        }
        if (!rx_reassembly_active_) {
            rx_reassembly_active_ = true;
            rx_reassembly_binary_ = binary_payload;
            rx_reassembly_epoch_ = frame_epoch;
        }
        // Fragment with MORE_FRAG - accumulate, up to the largest object a sender makes.
        // The sum is tested before the append: an object past the bound is never held.
        if (rx_reassembly_overflow_) return;
        if (rx_reassembly_buffer_.size() + payload.size() > kMaxObjectWireBytes) {
            LOG_MODEM(WARN,
                      "Connection: RX object past %zu bytes (no sender makes one); discarding it, "
                      "its remaining fragments dropped",
                      kMaxObjectWireBytes);
            rx_reassembly_buffer_.clear();
            rx_reassembly_buffer_.shrink_to_fit();
            rx_reassembly_overflow_ = true;
            return;
        }
        rx_reassembly_buffer_.insert(rx_reassembly_buffer_.end(), payload.begin(), payload.end());
        LOG_MODEM(DEBUG, "Connection: Accumulated fragment (%zu bytes, buffer now %zu bytes)",
                  payload.size(), rx_reassembly_buffer_.size());
        return;
    }

    // The payload stream is complete here (FINAL / single frame). Clear the "incoming
    // burst" GUI indicator — files clear via setFileReceivedCallback, but a MESSAGE or
    // binary payload completes on THIS path, so without this the flash keeps pulsing
    // "received group X/Y" after the message is delivered (the resend of a faded final
    // fragment arrives on the per-frame path, which never re-sets the indicator).
    burst_activity_ = BurstActivity{};

    // Final or single frame
    // ...and never delivered: a final fragment that would take the object past the bound ends it.
    if (rx_reassembly_active_ &&
        (rx_reassembly_overflow_ ||
         rx_reassembly_buffer_.size() + payload.size() > kMaxObjectWireBytes)) {
        LOG_MODEM(WARN, "Connection: final fragment of an oversized RX object; discarded");
        rx_reassembly_buffer_.clear();
        rx_reassembly_active_ = false;
        rx_reassembly_overflow_ = false;
        rx_reassembly_binary_ = false;
        rx_reassembly_epoch_ = 0;
        return;
    }
    Bytes complete_payload;
    if (rx_reassembly_active_ && rx_reassembly_binary_ != binary_payload) {
        LOG_MODEM(WARN,
                  "Connection: RX final kind does not match buffered fragments; discarding %zu stale bytes",
                  rx_reassembly_buffer_.size());
        rx_reassembly_buffer_.clear();
        rx_reassembly_active_ = false;
        rx_reassembly_overflow_ = false;
    }
    if (!rx_reassembly_buffer_.empty()) {
        // Last fragment - stitch into a fresh buffer to avoid aliasing/overflow false positives.
        complete_payload.reserve(rx_reassembly_buffer_.size() + payload.size());
        complete_payload.insert(complete_payload.end(),
                                rx_reassembly_buffer_.begin(),
                                rx_reassembly_buffer_.end());
        complete_payload.insert(complete_payload.end(), payload.begin(), payload.end());
        rx_reassembly_buffer_.clear();
        rx_reassembly_active_ = false;
        rx_reassembly_overflow_ = false;
        LOG_MODEM(INFO, "Connection: Reassembled %zu-byte %s from fragments",
                  complete_payload.size(), binary_payload ? "binary payload" : "message");
    } else {
        // Single-frame message (backwards compatible)
        rx_reassembly_active_ = false;
        rx_reassembly_overflow_ = false;
        complete_payload = payload;
    }
    rx_reassembly_binary_ = false;
    rx_reassembly_epoch_ = 0;

    if (binary_payload) {
        // A binary object: strip its identity and drop a duplicate a re-grid resent
        // (BUG-BINARY-LOST-ON-GEOMETRY-CHANGE). A bare block from an older sender is delivered
        // as it came.
        size_t binary_start = 0;
        if (complete_payload.size() >= kMessageObjectPrefixBytes &&
            complete_payload[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT)) {
            const uint8_t object_id = complete_payload[1];
            if (messageObjectAlreadyDelivered(object_id)) {
                LOG_MODEM(INFO,
                          "Connection: Dropping duplicate binary object id=%u (%zu bytes) — already delivered",
                          static_cast<unsigned>(object_id),
                          complete_payload.size() - kMessageObjectPrefixBytes);
                return;
            }
            noteMessageObjectDelivered(object_id);
            binary_start = kMessageObjectPrefixBytes;
        }
        if (on_data_received_) {
            on_data_received_(Bytes(complete_payload.begin() +
                                        static_cast<std::ptrdiff_t>(binary_start),
                                    complete_payload.end()),
                              false);
        }
        return;
    }

    // Strip the message-object type prefix.
    size_t start = 0;
    if (!complete_payload.empty()) {
        if (complete_payload[0] ==
                static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) &&
            complete_payload.size() >= kMessageObjectPrefixBytes) {
            const uint8_t object_id = complete_payload[1];
            start = kMessageObjectPrefixBytes;
            // Idempotent-resend contract (BUG-MESSAGE-LOST-ON-FORCED-DEMOTE). The
            // SENDER cannot tell "never received" from "received, ACK still in
            // flight" — the classic ARQ ambiguity — so it is allowed to re-send an
            // object it re-gridded onto a new geometry. The RECEIVER can tell, and
            // suppresses the copy here, before any application callback. Dropping a
            // duplicate is silent on purpose: nothing was lost.
            if (messageObjectAlreadyDelivered(object_id)) {
                LOG_MODEM(INFO,
                          "Connection: Dropping duplicate message object id=%u (%zu bytes) — already delivered",
                          static_cast<unsigned>(object_id),
                          complete_payload.size() - kMessageObjectPrefixBytes);
                return;
            }
            noteMessageObjectDelivered(object_id);
        } else if (complete_payload[0] ==
                       static_cast<uint8_t>(PayloadType::BINARY_OBJECT) &&
                   complete_payload.size() >= kMessageObjectPrefixBytes) {
            // A binary object in DATA frames: its bytes go to the
            // data consumer only, never to the text-message callback.
            const uint8_t object_id = complete_payload[1];
            if (messageObjectAlreadyDelivered(object_id)) {
                LOG_MODEM(INFO,
                          "Connection: Dropping duplicate binary object id=%u (%zu bytes) — already delivered",
                          static_cast<unsigned>(object_id),
                          complete_payload.size() - kMessageObjectPrefixBytes);
                return;
            }
            noteMessageObjectDelivered(object_id);
            if (on_data_received_) {
                on_data_received_(Bytes(complete_payload.begin() +
                                            static_cast<std::ptrdiff_t>(kMessageObjectPrefixBytes),
                                        complete_payload.end()),
                                  false);
            }
            return;
        } else if (complete_payload[0] ==
                   static_cast<uint8_t>(PayloadType::TEXT_MESSAGE)) {
            // Legacy bare text object: no identity, so no duplicate suppression.
            start = 1;
        } else {
            // Every text object we emit is TEXT_MESSAGE_OBJECT, so an unknown
            // discriminator means this is not a whole object: a stale fragment
            // prefix that survived a move-epoch change and got stitched to a fresh
            // one, or a FILE payload the file controller declined. Handing those
            // bytes to the operator as a message would present corruption as
            // content. Drop it loudly instead.
            LOG_MODEM(WARN,
                      "Connection: Discarding %zu-byte payload with unknown message discriminator 0x%02X",
                      complete_payload.size(),
                      static_cast<unsigned>(complete_payload[0]));
            return;
        }
    }

    // Application bytes only — consumers never see the transport prefix.
    Bytes application_payload(
        complete_payload.begin() + static_cast<std::ptrdiff_t>(
            std::min(start, complete_payload.size())),
        complete_payload.end());

    std::string text(application_payload.begin(), application_payload.end());

    if (!text.empty() && on_message_received_) {
        on_message_received_(text);
    }

    if (on_data_received_) {
        on_data_received_(application_payload, false);
    }
}

// =============================================================================
// WAVEFORM MODE NEGOTIATION
// =============================================================================

WaveformMode Connection::negotiateMode(uint8_t remote_caps, WaveformMode remote_pref,
                                       Modulation forced_mod) {
    uint8_t common = config_.mode_capabilities & remote_caps;
    // A forced data modulation names its waveform family where no waveform preference stands: a
    // coherent constellation is OFDM, DPSK / 16-FSK is MC-DPSK. Until 2026-12-06 the waveform came
    // from the SNR alone and the force was applied after it, so a QPSK force on a weak link ran
    // "MC-DPSK QPSK" (BUG-FORCE-DATA-MOD-QPSK-MCDPSK).
    if (forced_mod != Modulation::AUTO && remote_pref == WaveformMode::AUTO &&
        narrowband_override_ == WaveformMode::AUTO && config_.preferred_mode == WaveformMode::AUTO) {
        const WaveformMode family =
            isMcDpskModulation(forced_mod) ? WaveformMode::MC_DPSK : WaveformMode::OFDM_CHIRP;
        if ((common & connection_policy::modeToCapabilityBit(family)) != 0) {
            LOG_MODEM(INFO, "Connection: Forced %s selects waveform %s",
                      modulationToString(forced_mod), waveformModeToString(family));
            return family;
        }
    }
    const bool rate_selection_snr_valid = measured_snr_valid_;
    // #58: selection compares against dial-calibrated thresholds — use the
    // basis-corrected value (fade-effective reading + fading penalty). The input is the
    // pool aggregate (same accessor as handleConnect's entry pick, so the forced
    // negotiation path can't disagree with the ladder path within one handshake), and
    // the fading input is pooled the same way (rateSelectionFadingIndex).
    const float entry_fading_raw = rateSelectionFadingIndex();
    // Entry classification shrinkage — same rationale as handleConnect (see the
    // helper's provenance comment).
    const float entry_fading = connection_policy::entryClassificationFadingIndex(
        entry_fading_raw,
        connect_snr_pool_.effectiveCount(
            connectSnrPoolTcMs(), /*handshake_only=*/true,
            /*max_age_ms=*/UINT64_MAX));
    float snr = rate_selection_snr_valid
        ? connection_policy::connectSelectionSnrDb(rateSelectionSnrDb(), entry_fading,
                                                   rateSelectionSnrDataAided(),
                                                   physical_channel_mean_db_,
                                                   physical_channel_n_,
                                                   physical_channel_spread_db_)
        : 0.0f;
    WaveformMode selected = connection_policy::selectNegotiatedMode(
        config_.mode_capabilities,
        remote_caps,
        remote_pref,
        narrowband_override_,
        config_.preferred_mode,
        snr,
        entry_fading);

    if (common == 0) {
        LOG_MODEM(WARN, "Connection: No common waveform modes! Falling back to OFDM");
        return selected;
    }

    // If remote has explicit preference, honor it if we support it
    if (remote_pref != WaveformMode::AUTO) {
        uint8_t pref_bit = connection_policy::modeToCapabilityBit(remote_pref);
        if ((common & pref_bit) && selected == remote_pref) {
            LOG_MODEM(INFO, "Connection: Using remote preferred mode: %s",
                      waveformModeToString(remote_pref));
            return selected;
        }
    }

    // If narrowband chirp was detected this session, override for this connection
    if (narrowband_override_ != WaveformMode::AUTO) {
        uint8_t pref_bit = connection_policy::modeToCapabilityBit(narrowband_override_);
        if ((common & pref_bit) && selected == narrowband_override_) {
            LOG_MODEM(INFO, "Connection: Using narrowband override: %s",
                      waveformModeToString(narrowband_override_));
            return selected;
        }
    }

    // If we have explicit preference, use it if remote supports it
    if (config_.preferred_mode != WaveformMode::AUTO) {
        uint8_t pref_bit = connection_policy::modeToCapabilityBit(config_.preferred_mode);
        if ((common & pref_bit) && selected == config_.preferred_mode) {
            LOG_MODEM(INFO, "Connection: Using local preferred mode: %s",
                      waveformModeToString(config_.preferred_mode));
            return selected;
        }
    }

    // AUTO mode: Use shared algorithm from waveform_selection.hpp
    // This ensures negotiateMode and recommendDataModeWithFading use same logic
    LOG_MODEM(INFO, "Connection: AUTO mode selection, SNR_sel=%.1f dB (%s), fading_index=%.2f (%s)",
              snr, snrSourceToString(measured_snr_source_), entry_fading,
              connection_policy::fadingLabel(entry_fading));

    auto rec = recommendWaveformAndRate(
        snr, connection_policy::coherenceAdjustedFadingIndex(entry_fading, coherence_score_,
                                                             coherence_valid_));

    // Check if selected mode is supported by both sides
    if (selected == rec.waveform &&
        (common & connection_policy::modeToCapabilityBit(selected))) {
        LOG_MODEM(INFO, "Connection: Selected %s (SNR_sel=%.1f (%s), fading=%.2f %s)",
                  waveformModeToString(selected),
                  snr,
                  snrSourceToString(measured_snr_source_),
                  entry_fading,
                  connection_policy::fadingLabel(entry_fading));
        return selected;
    }

    // Fallback if selected mode is not supported by both peers.
    // Production priority excludes reserved OTFS/MFSK values.
    return selected;
}

} // namespace protocol
} // namespace ultra
