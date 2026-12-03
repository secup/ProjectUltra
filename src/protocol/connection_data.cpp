// Connection - data transfer: messages, payload queue, data-turn fairness, files,
// tone-burst ACK handoff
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

namespace {
constexpr size_t kOFDMFileBlockPayloadLimit = 2300;

bool shouldUseSingleOFDMFileBlock(float fading_index, float snr_db, CodeRate rate) {
    const auto* descriptor = ofdmCodeRateDescriptor(rate);
    const auto* single_block_floor = ofdmCodeRateDescriptor(CodeRate::R2_3);
    return connection_policy::isNearAwgnOFDM(fading_index, snr_db) &&
           descriptor != nullptr && single_block_floor != nullptr &&
           descriptor->code_rate >= single_block_floor->code_rate;
}

}

// =============================================================================
// DATA TRANSFER
// =============================================================================

bool Connection::sendMessage(const std::string& text) {
    if (text.empty()) {
        LOG_MODEM(WARN, "Connection: Refusing empty operator message");
        return false;
    }
    Bytes data(text.begin(), text.end());
    return sendPayload(data, false);
}

bool Connection::sendBinary(const Bytes& data) {
    return sendPayload(data, true);
}

uint64_t Connection::createOutboundMessageRecord(const Bytes& data, bool binary) {
    if (data.empty()) {
        return 0;
    }

    OutboundMessageTxRecord record;
    record.binary = binary;
    record.token = next_outbound_message_token_++;
    if (next_outbound_message_token_ == 0) {
        next_outbound_message_token_ = 1;
    }
    record.object_id = allocateMessageObjectId();
    // Rank at ADMISSION, not at queue-push: a re-gridded object has to rejoin the
    // cross-class FIFO where it was accepted, ahead of work admitted after it.
    record.enqueue_order = allocateQueuedOperationOrder();
    record.text.assign(data.begin(), data.end());
    record.remote_call = remote_call_;
    outbound_message_tx_records_.push_back(std::move(record));
    return outbound_message_tx_records_.back().token;
}

uint8_t Connection::allocateMessageObjectId() {
    const uint8_t id = next_outbound_message_object_id_++;
    if (next_outbound_message_object_id_ == 0) {
        next_outbound_message_object_id_ = 1;  // 0 is reserved for "no identity"
    }
    return id;
}

Bytes Connection::outboundMessageWireBytes(uint64_t token) const {
    if (token == 0) {
        return {};
    }
    for (const auto& record : outbound_message_tx_records_) {
        if (record.token != token) {
            continue;
        }
        Bytes wire;
        wire.reserve(kMessageObjectPrefixBytes + record.text.size());
        wire.push_back(static_cast<uint8_t>(record.binary ? PayloadType::BINARY_OBJECT
                                                          : PayloadType::TEXT_MESSAGE_OBJECT));
        wire.push_back(record.object_id);
        wire.insert(wire.end(), record.text.begin(), record.text.end());
        return wire;
    }
    return {};
}

Bytes Connection::outboundMessageAttemptWireBytes(uint64_t token, size_t capacity) {
    Bytes wire = outboundMessageWireBytes(token);
    for (auto& record : outbound_message_tx_records_) {
        if (record.token != token) {
            continue;
        }
        const uint32_t off = record.confirmed_wire_bytes;
        // A resume pays its 6-byte header to skip `off` bytes: only when it skips more than it
        // costs, and when the first frame carries some content after the header.
        if (wire.size() < kMessageObjectPrefixBytes || off <= kObjectResumeHeaderBytes ||
            off >= wire.size() || off > kObjectResumeMaxOffset ||
            capacity <= kObjectResumeHeaderBytes) {
            record.attempt_offset = 0;
            return wire;
        }
        Bytes resume;
        resume.reserve(kObjectResumeHeaderBytes + wire.size() - off);
        resume.push_back(static_cast<uint8_t>(PayloadType::OBJECT_RESUME));
        resume.push_back(wire[0]);
        resume.push_back(wire[1]);
        resume.push_back(static_cast<uint8_t>(off >> 16));
        resume.push_back(static_cast<uint8_t>(off >> 8));
        resume.push_back(static_cast<uint8_t>(off));
        resume.insert(resume.end(), wire.begin() + off, wire.end());
        record.attempt_offset = off;
        LOG_MODEM(INFO,
                  "Connection: Resuming object id=%u from byte %u of %zu (peer holds the prefix)",
                  static_cast<unsigned>(record.object_id), off, wire.size());
        return resume;
    }
    return wire;
}

uint64_t Connection::outboundMessageEnqueueOrder(uint64_t token) const {
    for (const auto& record : outbound_message_tx_records_) {
        if (record.token == token) {
            return record.enqueue_order;
        }
    }
    return 0;
}

bool Connection::messageObjectAlreadyDelivered(uint8_t object_id) const {
    return std::find(delivered_message_object_ids_.begin(),
                     delivered_message_object_ids_.end(),
                     object_id) != delivered_message_object_ids_.end();
}

void Connection::noteMessageObjectDelivered(uint8_t object_id) {
    delivered_message_object_ids_.push_back(object_id);
    while (delivered_message_object_ids_.size() > kDeliveredMessageObjectIdHistory) {
        delivered_message_object_ids_.pop_front();
    }
}

void Connection::setOutboundMessageExpectedFragments(uint64_t token, size_t fragments) {
    if (token == 0) {
        return;
    }
    for (auto& record : outbound_message_tx_records_) {
        if (record.token == token) {
            record.expected_fragments = fragments;
            return;
        }
    }
}

void Connection::dropOutboundMessageRecord(uint64_t token) {
    if (token == 0) {
        return;
    }
    outbound_message_tx_records_.erase(
        std::remove_if(outbound_message_tx_records_.begin(),
                       outbound_message_tx_records_.end(),
                       [token](const OutboundMessageTxRecord& record) {
                           return record.token == token;
                       }),
        outbound_message_tx_records_.end());
}

void Connection::failOutboundMessageRecord(uint64_t token) {
    if (token == 0) {
        return;
    }
    std::optional<OutboundMessageTxRecord> failed;
    for (auto it = outbound_message_tx_records_.begin();
         it != outbound_message_tx_records_.end(); ++it) {
        if (it->token != token) {
            continue;
        }
        it->terminal_reported = true;
        failed = *it;
        outbound_message_tx_records_.erase(it);
        break;
    }
    if (failed) {
        emitMessageTxStatus(*failed, MessageTxStatus::FAILED);
    }
}

std::vector<Connection::OutboundMessageTxRecord>
Connection::detachOutboundMessageRecords() {
    std::vector<OutboundMessageTxRecord> records;
    records.reserve(outbound_message_tx_records_.size());
    for (auto& record : outbound_message_tx_records_) {
        if (!record.terminal_reported) {
            record.terminal_reported = true;
            records.push_back(record);
        }
    }
    clearOutboundMessageTracking();
    return records;
}

void Connection::emitFailedMessageRecords(
    const std::vector<OutboundMessageTxRecord>& records) {
    MessageTxStatusDeferralGuard status_guard(*this);
    for (const auto& record : records) {
        emitMessageTxStatus(record, MessageTxStatus::FAILED);
    }
}

void Connection::clearOutboundMessageTracking() {
    outbound_message_tx_records_.clear();
    pending_tx_fragment_message_tokens_.clear();
    arq_submit_message_token_ = 0;
}

uint64_t Connection::allocateQueuedOperationOrder() {
    const uint64_t order = next_queued_operation_order_++;
    if (next_queued_operation_order_ == 0) {
        next_queued_operation_order_ = 1;
    }
    return order;
}

bool Connection::sendArqPayloadFrame(const Bytes& chunk,
                                     v2::FrameType frame_type,
                                     uint8_t flags,
                                     bool fixed_frame,
                                     uint64_t message_token) {
    arq_submit_message_token_ = message_token;
    const bool sent = fixed_frame
        ? arq_.sendFixedDataWithTypeAndFlags(chunk, frame_type, flags)
        : arq_.sendDataWithTypeAndFlags(chunk, frame_type, flags);
    arq_submit_message_token_ = 0;
    return sent;
}

void Connection::emitMessageTxStatus(const OutboundMessageTxRecord& record,
                                     MessageTxStatus status) {
    if (!on_message_tx_status_) {
        return;
    }

    MessageTxStatusEvent event;
    event.status = status;
    event.first_seq = record.first_seq;
    event.last_seq = record.last_seq;
    event.sequence_valid = record.first_seq_valid;
    event.remote_call = record.remote_call;
    event.text = record.text;
    event.binary = record.binary;
    if (record.first_seq_valid) {
        const auto now = std::chrono::steady_clock::now();
        event.elapsed_ms = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                now - record.submitted_at).count());
    }
    pending_message_tx_status_events_.push_back(std::move(event));
    drainMessageTxStatusEvents();
}

void Connection::drainMessageTxStatusEvents() {
    if (message_tx_status_deferral_depth_ != 0 ||
        message_tx_status_dispatch_active_ || !on_message_tx_status_) {
        return;
    }

    // A callback may synchronously submit/reset/abort. Those operations append
    // to this same FIFO and the active dispatcher consumes them only after the
    // current callback returns, preserving SUBMITTED-before-terminal ordering.
    message_tx_status_dispatch_active_ = true;
    while (!pending_message_tx_status_events_.empty()) {
        MessageTxStatusEvent event =
            std::move(pending_message_tx_status_events_.front());
        pending_message_tx_status_events_.pop_front();
        auto callback = on_message_tx_status_;
        if (callback) {
            callback(event);
        }
    }
    message_tx_status_dispatch_active_ = false;
}

void Connection::handleArqFrameSubmitted(uint16_t seq) {
    const uint64_t token = arq_submit_message_token_;
    if (token == 0) {
        return;
    }

    std::optional<OutboundMessageTxRecord> submitted_record;
    for (auto& record : outbound_message_tx_records_) {
        if (record.token != token || record.terminal_reported) {
            continue;
        }
        if (!record.first_seq_valid) {
            record.first_seq = seq;
            record.first_seq_valid = true;
            // Stamp only the FIRST wire submission. A geometry re-grid clears
            // first_seq_valid to re-cut the object, and restarting the clock there
            // would under-report how long the operator actually waited.
            if (!record.submitted_reported) {
                record.submitted_at = std::chrono::steady_clock::now();
            }
        }
        record.last_seq = seq;
        record.assigned_fragments++;
        if (!record.submitted_reported) {
            record.submitted_reported = true;
            submitted_record = record;
        }
        if (record.expected_fragments != 0 &&
            record.assigned_fragments >= record.expected_fragments) {
            LOG_MODEM(INFO,
                      "Connection: Message TX #%u spans seq=%u..%u (%zu frame%s, %zu bytes)",
                      record.first_seq,
                      record.first_seq,
                      record.last_seq,
                      record.assigned_fragments,
                      record.assigned_fragments == 1 ? "" : "s",
                      record.text.size());
        }
        break;
    }
    // Never enter application code with an iterator/reference into the live deque.
    // A status callback may synchronously send, reset, or disconnect.
    if (submitted_record) {
        emitMessageTxStatus(*submitted_record, MessageTxStatus::SUBMITTED);
    }
}

void Connection::handleArqTxBaseAdvanced(uint16_t base_seq) {
    if (deferred_arq_failure_abort_) {
        // advanceTXWindow() may cross SACKed suffix slots after the base frame has
        // terminal-failed. They are not a successful logical completion; the deferred
        // drain will fail the active record(s) after the ARQ call stack unwinds.
        return;
    }
    // Every retiring ack re-checks the deferred completion — the gate
    // (ARQ idle) opens exactly when the last outstanding frame retires.
    file_transfer_.maybeCompleteSend();
    std::vector<OutboundMessageTxRecord> delivered_records;
    for (auto it = outbound_message_tx_records_.begin();
         it != outbound_message_tx_records_.end();) {
        const bool delivered =
            !it->terminal_reported && it->first_seq_valid &&
            it->assigned_fragments >= it->expected_fragments &&
            seqBefore(it->last_seq, base_seq);
        if (!delivered) {
            ++it;
            continue;
        }
        it->terminal_reported = true;
        delivered_records.push_back(*it);
        it = outbound_message_tx_records_.erase(it);
    }

    // Publish only after every delivered record has been detached. Reentrant sends
    // append fresh records without invalidating an outer iterator or being erased as
    // part of the just-completed batch.
    for (const auto& record : delivered_records) {
        emitMessageTxStatus(record, MessageTxStatus::DELIVERED);
    }
}

void Connection::handleArqFrameFailed(uint16_t seq) {
    // The callback runs inside SelectiveRepeatARQ::retransmitFrame(), before that
    // method retires the failed slot and decrements its counters. Never mutate the
    // ARQ window here; request one post-unwind logical-transfer abort instead.
    if (!deferred_arq_failure_abort_) {
        deferred_arq_failure_seq_ = seq;
        deferred_arq_failure_seq_valid_ = true;
    }
    deferred_arq_failure_abort_ = true;
}

bool Connection::sendPayload(const Bytes& data, bool binary_payload) {
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        LOG_MODEM(WARN, "Connection: Cannot send, link is not data-ready");
        return false;
    }
    if (data.empty()) {
        LOG_MODEM(WARN, "Connection: Refusing empty %s payload",
                  binary_payload ? "binary" : "text");
        return false;
    }

    // Text and binary payloads alike carry an object identity, so a geometry change can re-grid
    // either and the peer drops the duplicate (BUG-BINARY-LOST-ON-GEOMETRY-CHANGE).
    const uint64_t message_token = createOutboundMessageRecord(data, binary_payload);
    // Text objects go on the wire behind an identity prefix so the peer can suppress
    // a duplicate resend. Binary payloads carry the same identity
    // (PayloadType::BINARY_OBJECT): no layer above retries a dropped block.
    const Bytes wire = outboundMessageWireBytes(message_token);
    if (wire.empty()) {
        dropOutboundMessageRecord(message_token);
        LOG_MODEM(ERROR, "Connection: Failed to serialize outbound message object");
        return false;
    }
    LOG_MODEM(DEBUG, "Connection: B2F-DBG sendPayload %zuB queue=%d (local_turn=%d is_init=%d hs_conf=%d yield_pend=%d peer_req=%d guard=%u)",
              data.size(), shouldQueuePayloadForLinkTurn() ? 1 : 0,
              turn_.localHolds() ? 1 : 0, is_initiator_ ? 1 : 0, handshake_confirmed_ ? 1 : 0,
              turn_.yieldPending() ? 1 : 0, turn_.peerRequested() ? 1 : 0, data_turn_tx_guard_ms_);
    if (shouldQueuePayloadForLinkTurn()) {
        if (queued_payloads_.size() >= kMaxQueuedPayloads) {
            dropOutboundMessageRecord(message_token);
            LOG_MODEM(WARN,
                      "Connection: Queued payload limit reached; refusing newest payload");
            return false;
        }
        queued_payloads_.push_back(QueuedPayload{
            wire, binary_payload, message_token,
            outboundMessageEnqueueOrder(message_token)});
        LOG_MODEM(INFO,
                  "Connection: Queued %zu byte %s until local ISS DATA turn (depth=%zu, local_turn=%d, peer_request=%d)",
                  data.size(), binary_payload ? "binary payload" : "message",
                  queued_payloads_.size(), turn_.localHolds() ? 1 : 0,
                  turn_.peerRequested() ? 1 : 0);
        sendTurnRequestIfNeeded();
        return true;
    }

    const bool started = startPayloadNow(wire, binary_payload, message_token);
    if (!started) {
        dropOutboundMessageRecord(message_token);
    }
    return started;
}

bool Connection::hasLocalOutboundDataTurn() const {
    return deferred_arq_failure_abort_ ||
           file_transfer_.getState() == FileTransferState::SENDING ||
           mode_change_pending_ ||
           !pending_tx_fragments_.empty() ||
           arq_.getTxInFlightBytes() > 0;
}

bool Connection::hasGeometryBoundDataOperation() const {
    // File chunks are rebuilt at a clean ARQ-window boundary, so a file may move
    // between groups. A message/binary operation is different: its complete flat
    // fragment vector was cut using one capacity and must own that geometry until
    // the whole logical object retires. Otherwise a clean first group could demote
    // before the remaining chunks and silently resize their wire representation.
    const bool file_window_busy =
        file_transfer_.getState() == FileTransferState::SENDING &&
        (file_transfer_.hasPendingChunks() || arq_.getTxInFlightBytes() > 0);
    const bool nonfile_operation_busy =
        file_transfer_.getState() != FileTransferState::SENDING &&
        (!pending_tx_fragments_.empty() || arq_.getTxInFlightBytes() > 0 ||
         std::any_of(outbound_message_tx_records_.begin(),
                     outbound_message_tx_records_.end(),
                     [](const OutboundMessageTxRecord& record) {
                         return record.first_seq_valid && !record.terminal_reported;
                     }));
    return file_window_busy || nonfile_operation_busy;
}

bool Connection::hasLocalInFlightDataTurn() const {
    return mode_change_pending_ ||
           !pending_tx_fragments_.empty() ||
           arq_.getTxInFlightBytes() > 0 ||
           (file_transfer_.getState() == FileTransferState::SENDING &&
            file_transfer_.hasPendingChunks());
}

bool Connection::hasLocalDataWaitingForTurn() const {
    const bool file_waiting =
        file_transfer_.getState() == FileTransferState::SENDING &&
        (file_transfer_.hasMoreChunks() || file_transfer_.hasPendingChunks());

    const bool fragments_waiting =
        !pending_tx_fragments_.empty() &&
        (next_fragment_idx_ < pending_tx_fragments_.size() ||
         acked_fragment_count_ < pending_tx_fragments_.size());

    return queued_file_path_.has_value() ||
           !queued_payloads_.empty() ||
           file_waiting ||
           fragments_waiting ||
           mode_change_pending_;
}

bool Connection::dataTurnFairBudgetMet() const {
    return data_turn_payload_bytes_sent_ >= DATA_TURN_FAIR_BURST_BYTES ||
           (data_turn_contended_ms_ >= DATA_TURN_FAIR_BURST_MS &&
            data_turn_payload_bytes_sent_ >= DATA_TURN_FAIR_MIN_BYTES_FOR_TIME_YIELD);
}

bool Connection::shouldPauseLocalDataForPeerRequest() const {
    if (state_ != ConnectionState::CONNECTED ||
        !turn_.localHolds() ||
        !turn_.peerRequested() ||
        file_cancel_confirm_pending_ ||
        file_transfer_.getState() == FileTransferState::SENDING ||
        !dataTurnFairBudgetMet()) {
        return false;
    }

    // Do not split an already-started fragmented operator payload. An active
    // file transfer owns the DATA turn until completion or cancel, so file
    // chunks are intentionally not paused for chat turn requests.
    return pending_tx_fragments_.empty();
}

bool Connection::shouldQueuePayloadForLinkTurn() const {
    if (state_ != ConnectionState::CONNECTED) {
        return false;
    }

    // HF ARQ is a half-duplex link. Only the current ISS may originate DATA.
    // Operator payloads from the IRS are queued and announced through a
    // turn-request ACK/control frame; they do not race the peer on the channel.
    const bool responder_handshake_turn =
        !is_initiator_ && !handshake_confirmed_;

    return responder_handshake_turn ||
           turn_.yieldPending() ||
           !turn_.localHolds() ||
           turn_.peerRequested() ||
           file_cancel_confirm_pending_ ||
           data_turn_tx_guard_ms_ > 0 ||
           queued_file_path_.has_value() ||
           !queued_payloads_.empty() ||
           hasLocalOutboundDataTurn();
}

bool Connection::shouldRequestDataTurnOnAck() const {
    return state_ == ConnectionState::CONNECTED &&
           !turn_.localHolds() &&
           !file_transfer_.isBusy() &&
           !file_cancel_confirm_pending_ &&
           hasLocalDataWaitingForTurn() &&
           (is_initiator_ || handshake_confirmed_);
}

bool Connection::noteTurnRequestOnAckIfNeeded() {
    if (!shouldRequestDataTurnOnAck()) {
        return false;
    }

    // A TURN_REQUEST bit riding on an ACK is already an on-air request. The
    // first standalone retransmission must wait long enough for the peer to
    // receive that ACK, finish any ACK-diversity guard, and send TURNOVER back
    // across the half-duplex channel. Otherwise both sides can transmit control
    // bursts into each other at the ownership change.
    turn_.setRequestPending(true);
    turn_request_retransmit_ms_ = std::max(
        turn_request_retransmit_ms_,
        turnRequestAckEmbeddedRetransmitMs());
    return true;
}

void Connection::resetDataTurnFairness() {
    data_turn_payload_bytes_sent_ = 0;
    data_turn_contended_ms_ = 0;
}

void Connection::noteDataTurnPayloadStarted(size_t payload_bytes) {
    if (turn_.localHolds()) {
        data_turn_payload_bytes_sent_ += payload_bytes;
    }

    // The one-shot interactive TURNOVER is only bootstrap choreography for an
    // initiator that has sent no DATA (the B2F responder speaks first).  Once the
    // initiator has actually started DATA, firing that bootstrap rule at the next
    // momentary empty-window boundary can split one continuous host stream: the TNC
    // may still have the next accumulated block outside Connection's queue.  Leave
    // the turn with the active sender; a responder with real outbound data retains
    // the normal TURN_REQUEST/fair-budget path.
    if (half_duplex_interactive_ && is_initiator_) {
        interactive_initiator_yield_done_ = true;
    }
}

// The peer runs an MC-DPSK listener beside its OFDM decoder (dual-listen follow on both ends: the same
// setting on both stations), so a control frame on MC-DPSK reaches it 10+ dB below OFDM.
// Not dualListenActive(): a close has already made the follow inactive here, the peer still listens.
// The constellation the peer's MC-DPSK decoder demodulates at. A dual-listen listener runs the
// robust profile (ROBUST_MID); but right after this end crossed up and before the peer showed it
// followed (the crossing's probation), the peer's MC-DPSK decoder is still its PRIMARY, at the
// rung the session left - and a primary sizes its window for that rung, so a 16-FSK control frame
// sent to a DQPSK primary is cut short and lost.
Modulation Connection::robustControlModulation() const {
    return peerMcDpskDecoderModulation(linkFacts());  // link_control_plan.hpp
}

// Delivered useful bytes/s the EVM window predicts for rung r: the selector's counterfactual success,
// capped like every other credited probability, on the same geometry the latent controller prices.
float Connection::evmPredictedGoodput(const LatentRateController::RungGeometryTable& geometry,
                                      uint8_t rung) const {
    if (rung >= kRungIdxCount || !geometry[rung].valid()) return 0.0f;
    const float p =
        std::min(evm_selector_.successProb(rung), LatentRateController::kCapProb);
    return geometry[rung].useful_bytes_per_frame *
           static_cast<float>(geometry[rung].frames_per_cycle) * p / geometry[rung].cycle_s;
}

bool Connection::peerDecodesRobustControl() const {
    const uint8_t mc_bit = connection_policy::modeToCapabilityBit(WaveformMode::MC_DPSK);
    return waveform_follow_dual_listen_ && waveform_follow_enabled_ && waveform_follow_allowed_ &&
           (config_.mode_capabilities & mc_bit) != 0;
}

// BUG-REPLY-ON-WRONG-WAVEFORM: an OFDM session's control frame that arrived on MC-DPSK (the peer's
// robust retry, or a peer already on MC-DPSK) is answered on MC-DPSK. A control frame from the other
// waveform does not move the session (a late repeat must not), so a reply on the session's OFDM would
// go to a peer just shown unable to get OFDM through: a missed TURNOVER stalls the turn for minutes,
// a missed DISCONNECT ack leaves the closer retrying.
void Connection::answerOnArrivalWaveform(ControlKind kind, bool arrived_mcdpsk, const char* what,
                                         Modulation arrived_mod) {
    ControlEvent e;
    e.kind = kind;
    e.answering_mcdpsk = arrived_mcdpsk;
    e.answering_mod = arrived_mod;
    const ControlTxPlan plan = planControlTx(linkFacts(), e);
    if (!plan.robust_once || !on_robust_control_once_) return;
    LOG_MODEM(INFO, "Connection: %s on MC-DPSK %s (%s)", what, modulationToString(plan.robust_mod),
              plan.rule);
    on_robust_control_once_(plan.robust_mod);
}

// The facts the link-control plan reads (link_control_plan.hpp), from this connection's state.
LinkFacts Connection::linkFacts() const {
    LinkFacts f;
    f.session = negotiated_mode_;
    f.session_mod = data_modulation_;
    f.peer_decodes_robust = peerDecodesRobustControl();
    f.up_unconfirmed_tx = probation_.sender();
    f.up_return_mod = probation_.returnMod();
    return f;
}

void Connection::sendTurnRequestIfNeeded(bool retry) {
    if (state_ != ConnectionState::CONNECTED ||
        turn_.localHolds() ||
        file_transfer_.isBusy() ||
        file_cancel_confirm_pending_ ||
        turn_.yieldedWaitingForPeerData() ||
        !hasLocalDataWaitingForTurn() ||
        turn_.requestPending() ||
        turn_request_holdoff_ms_ > 0 ||
        // An unconfirmed responder keeps quiet while the initiator may still be retrying its
        // CONNECT (its ACK lost): one retry interval without a duplicate proves it is not. A
        // responder with data must not wait for the initiator's first frame forever - if that frame
        // is the initiator's TURNOVER and it is lost, both sides would wait until the 240 s
        // half-open release.
        (!is_initiator_ && !handshake_confirmed_ &&
         responder_quiet_ms_ < connectRetryIntervalMs() + dataTurnControlGuardMs())) {
        return;
    }

    auto request = v2::ControlFrame::makeTurnRequest(local_call_, remote_call_);
    LOG_MODEM(INFO, "Connection: TX TURN_REQUEST (queued=%zu, backlog=%zu bytes)",
              queued_payloads_.size(), getTxBacklogBytes());
    // A retry into a silent OFDM link rides MC-DPSK (BUG-TURN-CONTROL-LOST-AT-OFDM-FLOOR): at the
    // OFDM entry floor (AWGN 3 dB) the single OFDM control codeword sits at its own edge and every
    // request went unheard for minutes. Only when the peer has been silent for a whole retry
    // interval: a peer holding the turn on a working link is sending, and we hear it - a robust
    // frame then would pull its dual-listen receiver down to MC-DPSK in the middle of a good
    // transfer. Silence is either a link OFDM no longer carries or an idle peer; both lose nothing.
    ControlEvent req;
    req.kind = retry ? ControlKind::TurnRequestRetry : ControlKind::TurnRequest;
    req.peer_silent_ms = ms_since_peer_heard_;
    req.retry_interval_ms = turnRequestRetransmitMs();
    if (!retry) turn_request_record_.decay();
    req.ofdm_answered = turn_request_record_.ofdm_answered;
    req.ofdm_lost = turn_request_record_.ofdm_lost;
    req.ofdm_round_trip_ms = turn_request_record_.ofdm_round_trip_ms;
    req.robust_round_trip_ms = turn_request_record_.robust_round_trip_ms;
    bool robust = false;
    bool robust_once = false;
    Modulation robust_once_mod = Modulation::AUTO;
    if (const ControlTxPlan plan = planControlTx(linkFacts(), req);
        plan.robust_once && on_robust_control_once_) {
        if (retry) {
            LOG_MODEM(INFO, "Connection: TURN_REQUEST retry on the robust waveform (MC-DPSK): peer "
                            "silent %u ms", ms_since_peer_heard_);
        } else {
            LOG_MODEM(INFO, "Connection: TURN_REQUEST robust (%s, %s): first-try answered %.1f / "
                            "lost %.1f, round trip %u ms vs robust %u ms",
                      plan.rule, modulationToString(plan.robust_mod), req.ofdm_answered,
                      req.ofdm_lost, req.ofdm_round_trip_ms, req.robust_round_trip_ms);
        }
        on_robust_control_once_(plan.robust_mod);
        robust = true;
        robust_once = true;
        robust_once_mod = plan.robust_mod;
    } else if (plan.step_down_to != Modulation::AUTO) {
        LOG_MODEM(INFO, "Connection: MC-DPSK TURN_REQUEST retry steps down %s -> %s (peer silent %u ms)",
                  modulationToString(data_modulation_), modulationToString(plan.step_down_to),
                  ms_since_peer_heard_);
        data_modulation_ = plan.step_down_to;
        notifyDataModeChanged(measured_snr_db_, wireFadingIndex(), /*snr_is_wire=*/false);
        robust = true;  // the record's robust attempt: its round trip prices R9
    }
    if (!retry && !robust && on_light_control_once_) on_light_control_once_();
    transmitFrame(request.serialize());
    noteTurnRequestSent(robust);
    turn_.setRequestPending(true);
    turn_request_retransmit_ms_ = turnRequestRetransmitMs();
    // A request on the robust waveform is answered on it (R1): the next retry waits for that
    // round trip, not the session's OFDM one - an 8.4 s retry keyed over every 4.9 s MC-DPSK
    // TURNOVER and the turn never changed (TNC bulk_then_short, ITU Good 15 dB, seed 10293).
    if (robust_once) {
        turn_request_retransmit_ms_ =
            std::max(turn_request_retransmit_ms_, robustControlRoundTripMs(robust_once_mod));
    }
}

void Connection::noteTurnRequestSent(bool robust) {
    auto& r = turn_request_record_;
    if (robust) {
        r.robust_outstanding = true;
        r.robust_sent_at_ms = connected_time_ms_;
    } else {
        r.ofdm_outstanding = true;
        r.ofdm_sent_at_ms = connected_time_ms_;
    }
}

void Connection::noteTurnRequestRetryDue() {
    auto& r = turn_request_record_;
    if (r.ofdm_outstanding) r.ofdm_lost += 1.0f;
    r.ofdm_outstanding = false;  // a robust attempt stays outstanding: its answer is slower
}

void Connection::noteTurnoverForRequest(bool arrived_mcdpsk) {
    auto& r = turn_request_record_;
    // A reply rides its request's waveform (R1), so the arrival waveform names the attempt answered.
    // In an MC-DPSK session every reply arrives on MC-DPSK: the attempt still outstanding is the
    // one answered (a retry clears the earlier one, noteTurnRequestRetryDue).
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        arrived_mcdpsk = r.robust_outstanding;
    }
    if (arrived_mcdpsk && r.robust_outstanding) {
        r.robust_round_trip_ms =
            static_cast<uint32_t>(std::min<uint64_t>(connected_time_ms_ - r.robust_sent_at_ms,
                                                     UINT32_MAX));
    } else if (!arrived_mcdpsk && r.ofdm_outstanding) {
        r.ofdm_answered += 1.0f;
        r.ofdm_round_trip_ms =
            static_cast<uint32_t>(std::min<uint64_t>(connected_time_ms_ - r.ofdm_sent_at_ms,
                                                     UINT32_MAX));
    }
    r.ofdm_outstanding = false;
    r.robust_outstanding = false;
}

void Connection::armDataTurnTxGuard(uint32_t guard_ms) {
    data_turn_tx_guard_ms_ = std::max(data_turn_tx_guard_ms_, guard_ms);
}

bool Connection::maybeYieldDataTurn() {
    if (state_ != ConnectionState::CONNECTED ||
        !turn_.localHolds() ||
        !turn_.peerRequested() ||
        file_transfer_.getState() == FileTransferState::SENDING ||
        hasLocalInFlightDataTurn()) {
        return false;
    }

    const bool only_unstarted_file_waiting =
        queued_file_path_.has_value() &&
        queued_payloads_.empty() &&
        file_transfer_.getState() != FileTransferState::SENDING &&
        pending_tx_fragments_.empty() &&
        arq_.getTxInFlightBytes() == 0 &&
        !mode_change_pending_;

    if (!turn_.yieldPending() &&
        data_turn_payload_bytes_sent_ > 0 &&
        hasLocalDataWaitingForTurn() &&
        !only_unstarted_file_waiting &&
        !dataTurnFairBudgetMet()) {
        return false;
    }

    if (data_turn_tx_guard_ms_ > 0) {
        turn_.setYieldPending(true);
        return false;
    }

    auto turnover = v2::ControlFrame::makeTurnover(local_call_, remote_call_);
    answerOnArrivalWaveform(ControlKind::Turnover, peer_turn_request_mcdpsk_, "TURNOVER", peer_turn_request_mod_);
    LOG_MODEM(INFO,
              "Connection: TX TURNOVER to %s (peer requested DATA turn, turn_bytes=%llu, contended_ms=%u, backlog=%zu)",
              remote_call_.c_str(),
              static_cast<unsigned long long>(data_turn_payload_bytes_sent_),
              data_turn_contended_ms_, getTxBacklogBytes());
    if (on_light_control_once_) on_light_control_once_();
    transmitFrame(turnover.serialize());
    turn_.yieldToPeer();
    turn_request_retransmit_ms_ = 0;
    turn_request_holdoff_ms_ = turnRequestHoldoffAfterDataMs();
    resetDataTurnFairness();
    armDataTurnTxGuard(dataTurnControlGuardMs());
    return true;
}

bool Connection::startPayloadNow(const Bytes& data, bool binary_payload, uint64_t message_token) {
    MessageTxStatusDeferralGuard status_guard(*this);
    if (state_ != ConnectionState::CONNECTED) {
        LOG_MODEM(WARN, "Connection: Cannot send, not connected");
        return false;
    }

    bool is_ofdm = isOFDMMode(negotiated_mode_);
    const bool bounded_variable_mc_dpsk = usesBoundedVariableMCDPSKFrames();
    const size_t capacity = currentDataPayloadCapacity();
    auto markPayloadStarted = [this, &data](bool started) {
        if (started) {
            noteDataTurnPayloadStarted(data.size());
        }
        return started;
    };

    // A single-frame payload is one physical turn: its egress carries the turn-end marker.
    struct SingleFrameSubmitScope {
        bool& flag;
        explicit SingleFrameSubmitScope(bool& f) : flag(f) { flag = true; }
        ~SingleFrameSubmitScope() { flag = false; }
    };

    // Text and binary objects share one framing: plain DATA frames (MORE_FRAG/FINAL), so a binary
    // block rides the session's compact frame like a message. Its BINARY_OBJECT prefix, not a
    // DATA_START/CONT/END frame type, tells the receiver it is binary. DATA_START/CONT/END frames
    // keep the v2 layout (37 bytes a frame against 56 compact on a 3-codeword MC-DPSK rung) and on
    // OFDM would be truncated to the compact capacity (BUG-BINARY-FRAGMENT-OVERSIZE).
    if (!is_ofdm && !bounded_variable_mc_dpsk) {
        SingleFrameSubmitScope single_frame(single_frame_payload_submit_);
        setOutboundMessageExpectedFragments(message_token, 1);
        return markPayloadStarted(
            sendArqPayloadFrame(data, v2::FrameType::DATA, v2::Flags::NONE,
                                false, message_token));
    }

    if (capacity == 0) {
        LOG_MODEM(ERROR, "Connection: Data frame payload capacity is zero for current mode");
        return false;
    }

    if (data.size() <= capacity) {
        SingleFrameSubmitScope single_frame(single_frame_payload_submit_);
        setOutboundMessageExpectedFragments(message_token, 1);
        return markPayloadStarted(
            sendArqPayloadFrame(data, v2::FrameType::DATA, v2::Flags::FINAL,
                                is_ofdm, message_token));
    }

    // Fragment the message into chunks that fit in one frame each
    LOG_MODEM(INFO, "Connection: Fragmenting %zu byte %s into %zu-byte chunks",
              data.size(), binary_payload ? "binary payload" : "message", capacity);

    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;

    for (size_t offset = 0; offset < data.size(); offset += capacity) {
        size_t chunk_size = std::min(capacity, data.size() - offset);
        pending_tx_fragments_.emplace_back(data.begin() + offset, data.begin() + offset + chunk_size);
        const bool last = (offset + chunk_size >= data.size());
        pending_tx_fragment_flags_.push_back(
            last ? v2::Flags::FINAL : v2::Flags::MORE_FRAG);
        pending_tx_fragment_message_tokens_.push_back(message_token);
    }
    setOutboundMessageExpectedFragments(message_token, pending_tx_fragments_.size());

    LOG_MODEM(INFO, "Connection: Split into %zu fragments", pending_tx_fragments_.size());

    if (sendNextFragment() == 0) {
        pending_tx_fragments_.clear();
        pending_tx_fragment_flags_.clear();
        pending_tx_fragment_message_tokens_.clear();
        acked_fragment_count_ = 0;
        return false;
    }
    return true;
}

void Connection::transmitFileCancelControl(const char* reason) {
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }

    auto cancel = v2::ControlFrame::makeFileCancel(local_call_, remote_call_);
    LOG_MODEM(INFO, "Connection: TX FILE_CANCEL to %s%s",
              remote_call_.c_str(), reason ? reason : "");
    transmitFrame(cancel.serialize());
}

void Connection::armFileCancelReassertion() {
    file_cancel_reassert_ms_ = FILE_CANCEL_REASSERT_WINDOW_MS;
    file_cancel_reassert_cooldown_ms_ = 0;
}

void Connection::clearFileCancelReassertion() {
    file_cancel_reassert_ms_ = 0;
    file_cancel_reassert_cooldown_ms_ = 0;
}

void Connection::maybeReassertFileCancelForStaleData() {
    if (file_cancel_reassert_ms_ == 0 ||
        file_cancel_reassert_cooldown_ms_ > 0 ||
        state_ != ConnectionState::CONNECTED) {
        return;
    }

    transmitFileCancelControl(" (reassert stale DATA)");
    file_cancel_reassert_cooldown_ms_ = FILE_CANCEL_REASSERT_COOLDOWN_MS;
}

bool Connection::tryStartQueuedFileIfReady() {
    if (!queued_file_path_) {
        return false;
    }
    if (state_ != ConnectionState::CONNECTED) {
        return false;
    }
    if (!queued_payloads_.empty() &&
        queued_payloads_.front().enqueue_order < queued_file_order_) {
        return false;
    }
    if (!turn_.localHolds()) {
        sendTurnRequestIfNeeded();
        return false;
    }
    if (file_cancel_confirm_pending_) {
        return false;
    }
    if (turn_.peerRequested() || turn_.yieldPending()) {
        maybeYieldDataTurn();
        return false;
    }
    if (data_turn_tx_guard_ms_ > 0 ||
        hasLocalOutboundDataTurn() ||
        !pending_tx_fragments_.empty() ||
        !arq_.isReadyToSend()) {
        return false;
    }

    const std::string path = *queued_file_path_;
    queued_file_path_.reset();
    queued_file_order_ = 0;
    LOG_MODEM(INFO, "Connection: Starting queued file transfer on local ISS DATA turn: %s",
              path.c_str());
    if (!startFileTransferNow(path)) {
        // sendFile() already returned true when this request entered the queue.
        // Geometry can legitimately change while waiting for the DATA turn, so a
        // later FILE_START-capacity rejection must be an explicit terminal result,
        // not a silently discarded accepted request. The queue was cleared before
        // start to keep a re-entrant callback free to submit the next file.
        const std::string error = "Queued file transfer failed to start";
        LOG_MODEM(ERROR, "Connection: %s: %s", error.c_str(), path.c_str());
        if (on_file_sent_) {
            on_file_sent_(false, error);
        }
        return false;
    }
    return true;
}

void Connection::sendNextQueuedPayloadIfReady() {
    const bool file_is_next =
        queued_file_path_ &&
        (queued_payloads_.empty() ||
         queued_file_order_ < queued_payloads_.front().enqueue_order);
    if (file_is_next) {
        tryStartQueuedFileIfReady();
        return;
    }
    if (queued_payloads_.empty()) {
        return;
    }
    if (state_ != ConnectionState::CONNECTED) {
        return;
    }
    if (!is_initiator_ && !handshake_confirmed_) {
        return;
    }
    if (!turn_.localHolds()) {
        sendTurnRequestIfNeeded();
        return;
    }
    if (file_cancel_confirm_pending_) {
        return;
    }
    if (data_turn_tx_guard_ms_ > 0) {
        return;
    }
    if (turn_.yieldPending()) {
        maybeYieldDataTurn();
        return;
    }
    if (shouldPauseLocalDataForPeerRequest()) {
        maybeYieldDataTurn();
        return;
    }
    if (hasLocalOutboundDataTurn() || !arq_.isReadyToSend()) {
        return;
    }

    QueuedPayload payload = std::move(queued_payloads_.front());
    queued_payloads_.pop_front();
    LOG_MODEM(INFO,
              "Connection: Sending deferred half-duplex payload (%zu bytes, remaining=%zu)",
              payload.data.size(), queued_payloads_.size());
    if (!startPayloadNow(payload.data, payload.binary_payload,
                         payload.message_token)) {
        LOG_MODEM(ERROR,
                  "Connection: Accepted queued %s failed to start; reporting terminal failure",
                  payload.binary_payload ? "binary payload" : "message");
        failOutboundMessageRecord(payload.message_token);
        if (on_message_sent_) {
            on_message_sent_(false);
        }
    }
}

bool Connection::sendMessages(const std::vector<std::string>& texts) {
    MessageTxStatusDeferralGuard status_guard(*this);
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        LOG_MODEM(WARN, "Connection: Cannot send, link is not data-ready");
        return false;
    }
    if (texts.empty() ||
        std::any_of(texts.begin(), texts.end(),
                    [](const std::string& text) { return text.empty(); })) {
        LOG_MODEM(WARN,
                  "Connection: Refusing empty message or empty message batch");
        return false;
    }
    if (shouldQueuePayloadForLinkTurn()) {
        if (texts.size() > kMaxQueuedPayloads - queued_payloads_.size()) {
            LOG_MODEM(WARN,
                      "Connection: Queued payload limit reached; refusing %zu-message batch",
                      texts.size());
            return false;
        }
        for (const auto& text : texts) {
            Bytes data(text.begin(), text.end());
            const uint64_t message_token = createOutboundMessageRecord(data);
            queued_payloads_.push_back(QueuedPayload{
                outboundMessageWireBytes(message_token), false, message_token,
                outboundMessageEnqueueOrder(message_token)});
        }
        LOG_MODEM(INFO,
                  "Connection: Queued %zu-message batch until local ISS DATA turn (depth=%zu)",
                  texts.size(), queued_payloads_.size());
        sendTurnRequestIfNeeded();
        return !texts.empty();
    }

    bool is_ofdm = isOFDMMode(negotiated_mode_);
    const bool bounded_variable_mc_dpsk = usesBoundedVariableMCDPSKFrames();
    size_t capacity = (is_ofdm || bounded_variable_mc_dpsk) ? currentDataPayloadCapacity() : SIZE_MAX;
    if (capacity == 0) {
        LOG_MODEM(ERROR,
                  "Connection: Cannot send message batch with zero payload capacity");
        return false;
    }

    // Pre-fragment all messages into a flat list of frame payloads with flags
    pending_tx_fragments_.clear();
    pending_tx_fragment_flags_.clear();
    pending_tx_fragment_message_tokens_.clear();
    next_fragment_idx_ = 0;
    acked_fragment_count_ = 0;

    for (const auto& text : texts) {
        Bytes text_bytes(text.begin(), text.end());
        const uint64_t message_token = createOutboundMessageRecord(text_bytes);
        const Bytes data = outboundMessageWireBytes(message_token);
        size_t frames_for_message = 0;

        if (data.size() <= capacity) {
            // Single frame — no MORE_FRAG
            pending_tx_fragments_.push_back(data);
            pending_tx_fragment_flags_.push_back(v2::Flags::NONE);
            pending_tx_fragment_message_tokens_.push_back(message_token);
            frames_for_message = 1;
        } else {
            // Fragment this message
            for (size_t offset = 0; offset < data.size(); offset += capacity) {
                size_t chunk_size = std::min(capacity, data.size() - offset);
                Bytes chunk(data.begin() + offset, data.begin() + offset + chunk_size);
                bool is_last = (offset + chunk_size >= data.size());
                pending_tx_fragments_.push_back(chunk);
                pending_tx_fragment_flags_.push_back(
                    is_last ? v2::Flags::NONE : v2::Flags::MORE_FRAG);
                pending_tx_fragment_message_tokens_.push_back(message_token);
                frames_for_message++;
            }
        }
        setOutboundMessageExpectedFragments(message_token, frames_for_message);
    }

    if (!pending_tx_fragment_flags_.empty()) {
        pending_tx_fragment_flags_.back() |= v2::Flags::FINAL;
    }

    LOG_MODEM(INFO, "Connection: Batch queued %zu messages as %zu frames",
              texts.size(), pending_tx_fragments_.size());

    // Send first window-worth via sendNextFragment() (handles burst buffering)
    if (sendNextFragment() == 0) {
        for (const uint64_t token : pending_tx_fragment_message_tokens_) {
            dropOutboundMessageRecord(token);
        }
        pending_tx_fragments_.clear();
        pending_tx_fragment_flags_.clear();
        pending_tx_fragment_message_tokens_.clear();
        return false;
    }
    return true;
}

bool Connection::isReadyToSend() const {
    return state_ == ConnectionState::CONNECTED && !disconnect_teardown_active_ &&
           arq_.isReadyToSend() &&
           turn_.localHolds() && !turn_.peerRequested() &&
           !file_cancel_confirm_pending_ &&
           data_turn_tx_guard_ms_ == 0 && !file_transfer_.isBusy() &&
           !queued_file_path_.has_value() && queued_payloads_.empty();
}

size_t Connection::getTxBacklogBytes() const {
    // Message traffic in wire bytes: unacknowledged ARQ slots, fragments not yet sent, payloads
    // not yet started. Zero exactly when nothing is left to deliver.
    size_t wire = arq_.getTxInFlightBytes();

    if (next_fragment_idx_ < pending_tx_fragments_.size()) {
        for (size_t i = next_fragment_idx_; i < pending_tx_fragments_.size(); ++i) {
            wire += pending_tx_fragments_[i].size();
        }
    }

    for (const auto& payload : queued_payloads_) {
        wire += payload.data.size();
    }

    // The caller counts ITS bytes (BUG-TNC-BUFFER-WIRE-BYTES: a 1-byte TNC write reported BUFFER
    // 2-3, the object prefix and markers included). Every message and block has a record holding
    // the caller's bytes until it is delivered or failed: report no more than that. The wire count
    // still falls as frames are acknowledged and reaches 0 with the last one; while it is non-zero
    // and a record is open, the report is non-zero, so BUFFER 0 still means delivered.
    size_t host = 0;
    for (const auto& record : outbound_message_tx_records_) {
        if (!record.terminal_reported) host += record.text.size();
    }
    size_t bytes = (host > 0) ? std::min(wire, host) : wire;

    if (queued_file_path_) {
        std::error_code ec;
        const auto size = std::filesystem::file_size(*queued_file_path_, ec);
        bytes += ec ? 1 : static_cast<size_t>(size);
    }

    if (file_transfer_.getState() == FileTransferState::SENDING) {
        bytes += file_transfer_.remainingTxBytes();
    }

    return bytes;
}

// =============================================================================
// FILE TRANSFER
// =============================================================================

bool Connection::sendFile(const std::string& filepath) {
    LOG_MODEM(WARN, "Connection::sendFile() called path=%s state=%d",
              filepath.c_str(), static_cast<int>(state_));
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        LOG_MODEM(WARN, "Connection: Cannot send file, link is not data-ready");
        return false;
    }

    if (file_transfer_.isBusy() || queued_file_path_) {
        LOG_MODEM(WARN, "Connection: File transfer already in progress");
        return false;
    }

    // Validate before either the immediate-start or queued-acceptance branch.
    // A true return means the caller owns a live request and may wait for its
    // completion callback; accepting an impossible FILE_START into the ISS queue
    // would otherwise lose it later when the turn finally becomes available.
    const bool bounded_file_frames =
        isOFDMMode(negotiated_mode_) || usesBoundedVariableMCDPSKFrames();
    if (bounded_file_frames) {
        const size_t capacity = currentDataPayloadCapacity();
        if (capacity < FileTransferController::MIN_FILE_START_PAYLOAD) {
            LOG_MODEM(ERROR,
                      "Connection: File payload capacity %zu is too small for FILE_START (minimum %zu); request not accepted",
                      capacity, FileTransferController::MIN_FILE_START_PAYLOAD);
            return false;
        }
    }

    // Non-interactive burst files retain their sender-driven ISS bypass, but only
    // at a genuinely empty logical-operation boundary. The ARQ completion callback
    // is state-dispatched, so allowing a file to enter SENDING over message/binary
    // slots makes those older ACKs pop the file ledger (BUG-FILE-ACK-IDENTITY).
    const bool noninteractive_burst_bypass =
        isOFDMMode(negotiated_mode_) && !half_duplex_interactive_;
    const bool logical_operation_active =
        hasLocalOutboundDataTurn() || !pending_tx_fragments_.empty() ||
        !queued_payloads_.empty() || !outbound_message_tx_records_.empty() ||
        !arq_.isReadyToSend();
    const bool owns_clear_data_turn =
        turn_.localHolds() && !turn_.peerRequested() &&
        !file_cancel_confirm_pending_ && data_turn_tx_guard_ms_ == 0 &&
        !turn_.yieldPending();
    if (noninteractive_burst_bypass && owns_clear_data_turn &&
        !logical_operation_active) {
        return startFileTransferNow(filepath);
    }

    if (!turn_.localHolds() ||
        turn_.peerRequested() ||
        file_cancel_confirm_pending_ ||
        data_turn_tx_guard_ms_ > 0 ||
        hasLocalOutboundDataTurn() ||
        !pending_tx_fragments_.empty() ||
        !queued_payloads_.empty() ||
        !arq_.isReadyToSend()) {
        queued_file_path_ = filepath;
        queued_file_order_ = allocateQueuedOperationOrder();
        LOG_MODEM(INFO,
                  "Connection: Queued file transfer until local ISS DATA turn is clear (path=%s, local_turn=%d, peer_request=%d, guard_ms=%u)",
                  filepath.c_str(), turn_.localHolds() ? 1 : 0,
                  turn_.peerRequested() ? 1 : 0, data_turn_tx_guard_ms_);
        sendTurnRequestIfNeeded();
        maybeYieldDataTurn();
        return true;
    }

    return startFileTransferNow(filepath);
}

bool Connection::startFileTransferNow(const std::string& filepath) {
    if (!arq_.isReadyToSend()) {
        LOG_MODEM(INFO, "Connection: ARQ busy, cannot start file transfer");
        return false;
    }

    // Set chunk size to match frame capacity for bounded frame geometries.
    bool is_ofdm = isOFDMMode(negotiated_mode_);
    const bool bounded_variable_mc_dpsk = usesBoundedVariableMCDPSKFrames();
    if (is_ofdm || bounded_variable_mc_dpsk) {
        size_t capacity = currentDataPayloadCapacity();
        if (capacity < FileTransferController::MIN_FILE_START_PAYLOAD) {
            LOG_MODEM(ERROR,
                      "Connection: File payload capacity %zu is too small for FILE_START (minimum %zu)",
                      capacity, FileTransferController::MIN_FILE_START_PAYLOAD);
            return false;
        }
        file_transfer_.setMaxChunkPayload(capacity);
        LOG_MODEM(INFO, "Connection: File chunk payload limited to %zu bytes (%s %s, cw=%d)",
                  capacity,
                  is_ofdm ? "OFDM fixed-frame" : "MC-DPSK variable-frame",
                  codeRateToString(data_code_rate_),
                  data_frame_cw_count_);
    }

    LOG_MODEM(INFO, "Connection: Starting file transfer: %s", filepath.c_str());

    if (!file_transfer_.startSend(filepath)) {
        LOG_MODEM(ERROR, "Connection: Failed to start file transfer");
        return false;
    }

    // [LADDER] per-transfer telemetry (time-in-rung + move count, logged at completion).
    ladderTelemetryStart();

    // The unified arq_ path is the only OFDM file transport — it bursts via
    // sendNextFileChunk() -> flushBurstBuffer() over ONE 16-bit seq space, one
    // tone-burst ack, one retransmit window.
    // Selection-flavored consumer: the connect-SNR pool aggregate (not the
    // single-snapshot scalar) so one trough reading can't flip the block strategy
    // for the whole transfer.
    if (is_ofdm &&
        shouldUseSingleOFDMFileBlock(
            fading_index_, rateSelectionSnrDb(), data_code_rate_)) {
        Bytes block = file_transfer_.getSingleBlockPayload(kOFDMFileBlockPayloadLimit);
        if (!block.empty()) {
            LOG_MODEM(INFO, "Connection: Sending file as single OFDM block (%zu bytes payload)",
                      block.size());
            if (!arq_.sendVariableDataWithFlags(block, v2::Flags::FINAL)) {
                file_transfer_.onSendFailed();
                return false;
            }
            noteDataTurnPayloadStarted(block.size());
            return true;
        }
    } else if (is_ofdm) {
        LOG_MODEM(INFO, "Connection: Using interleaved OFDM chunks for file (SNR=%.1f (%s), fading=%.2f, rate=%s)",
                  measured_snr_db_, snrSourceToString(measured_snr_source_),
                  fading_index_, codeRateToString(data_code_rate_));
    }

    sendNextFileChunk();
    return true;
}

void Connection::setReceiveDirectory(const std::string& dir) {
    file_transfer_.setReceiveDirectory(dir);
}

void Connection::clearFileTransferArqState() {
    deferred_file_refill_ = false;
    burst_mode_active_ = false;
    burst_tx_buffer_.clear();
    arq_.reset();
    soft_combine_harq_.clear();
    mode_change_pending_ = false;
    mode_change_timeout_ms_ = 0;
    mode_change_retry_count_ = 0;
    pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
    desc_switch_full_anchor_pending_ = false;
}

void Connection::cancelFileTransfer() {
    const bool had_active_transfer = file_transfer_.isBusy();
    const bool was_local_iss = turn_.localHolds();
    if (state_ == ConnectionState::CONNECTED && had_active_transfer) {
        transmitFileCancelControl(" (local cancel)");
        armFileCancelReassertion();
    }

    queued_file_path_.reset();
    queued_file_order_ = 0;
    if (had_active_transfer) {
        file_transfer_.cancel("Transfer cancelled");
        clearFileTransferArqState();
        file_cancel_rx_drain_ms_ = FILE_CANCEL_RX_DRAIN_MS;
        armDataTurnTxGuard(fileCancelTxGuardMs());
        file_cancel_confirm_pending_ = false;
    }

    if (state_ == ConnectionState::CONNECTED) {
        turn_.setYieldPending(false);
        resetDataTurnFairness();
        if (!was_local_iss) {
            turn_.setRequestPending(false);
            turn_request_retransmit_ms_ = 0;
            sendTurnRequestIfNeeded();
        }
        maybeYieldDataTurn();
        sendNextQueuedPayloadIfReady();
    }
}

bool Connection::isFileTransferInProgress() const {
    return file_transfer_.isBusy() || queued_file_path_.has_value();
}

FileTransferProgress Connection::getFileProgress() const {
    FileTransferProgress p = file_transfer_.getProgress();
    // UNIFIED PATH: out-of-order frames are buffered inside the ARQ rx window and not yet
    // handed to file_transfer_ (which assembles in order). Add them to received_bytes so
    // the GUI's "received" count + progress bar advance on ANY frame, not just contiguous
    // ones — matching the old offset-assembler feedback (received_bytes >= transferred).
    // Estimate by frame count × the data-chunk payload size (uniform except the tail).
    if (p.is_sending == false && p.total_bytes > 0) {
        const size_t buffered_frames = arq_.bufferedRxFrameCount();
        if (buffered_frames > 0) {
            const size_t cap = currentDataPayloadCapacity();
            const size_t chunk_bytes =
                (cap > FileTransferController::FILE_DATA_OVERHEAD)
                    ? cap - FileTransferController::FILE_DATA_OVERHEAD
                    : 0;
            const uint32_t buffered_bytes =
                static_cast<uint32_t>(buffered_frames * chunk_bytes);
            p.received_bytes = std::min(p.total_bytes,
                                        p.transferred_bytes + buffered_bytes);
        }
    }
    return p;
}

void Connection::sendNextFileChunk() {
    if (disconnect_teardown_active_ ||
        file_transfer_.getState() != FileTransferState::SENDING) {
        return;
    }

    bool is_ofdm = isOFDMMode(negotiated_mode_);

    const bool is_mc_dpsk = negotiated_mode_ == WaveformMode::MC_DPSK;

    // Enable burst buffering for OFDM and MC-DPSK data-window mode.
    if ((is_ofdm || is_mc_dpsk) && on_transmit_burst_) {
        burst_mode_active_ = true;
        burst_tx_buffer_.clear();
    }

    // Bound ONE burst (key-down) to the half-duplex airtime ceiling: cap the frames
    // submitted this turn to burstAirtimeBudgetFrames(window) so a single transmission
    // can't run too long (PA duty, ack latency, and — the bug this fixes — a burst
    // outliving its own tone-burst ack window). DERIVED per rung (mod/rate/cw/fading),
    // not a fixed count. OFDM only (the airtime model is OFDM); MC-DPSK keeps its own
    // timing-derived window.
    const bool repair_turn =
        is_ofdm && burst_mode_active_ &&
        arq_.getTxInFlightBytes() > 0;
    const size_t burst_frame_cap = prepareUnifiedBurstWindow(repair_turn);

    // STOP-AND-WAIT, keep-the-pipe-full: this burst = [in-flight holes] + [new chunks],
    // filled to the budget, as ONE group. First RESEND the frames the receiver is still
    // missing (holes), then top up with new chunks. A partial burst's surviving frames
    // were SACKed, so the holes are few — they ride the next group instead of going out
    // as a lonely 1-frame resend, and the rest of the key-down carries new data. (OFDM
    // only; the resend buffers into the open burst via transmitFrame.)
    size_t retransmitted_frames = 0;
    const bool repair_holes_on_ack = is_ofdm;
    if (repair_holes_on_ack && burst_mode_active_) {
        retransmitted_frames = arq_.retransmitInFlightUnacked(burst_frame_cap);
        if (deferred_arq_failure_abort_) {
            // retransmitInFlightUnacked can reach max_retries synchronously. Do not
            // top up or flush a physical group after the logical transfer has failed;
            // runDeferredArqRefill drains the ARQ window once this call unwinds.
            burst_mode_active_ = false;
            burst_tx_buffer_.clear();
            return;
        }
    }

    // Fill the remainder of the budget with new chunks. The budget counts the whole
    // group, so burst_tx_buffer_.size() (holes already buffered) is the running total.
    while (arq_.isReadyToSend() && file_transfer_.hasMoreChunks()) {
        const size_t in_burst =
            burst_mode_active_ ? burst_tx_buffer_.size() : 0;
        if (in_burst >= burst_frame_cap) {
            break;
        }
        Bytes chunk = file_transfer_.getNextChunk();
        if (chunk.empty()) {
            break;
        }

        // MORE_FRAG indicates more data remaining in file (not burst). FINAL
        // marks the actual stream tail for the short SACK timer.
        const bool has_more = file_transfer_.hasMoreChunks();
        uint8_t flags = has_more ? v2::Flags::MORE_FRAG : v2::Flags::FINAL;
        bool sent = false;
        if (is_ofdm) {
            sent = arq_.sendFixedDataWithFlags(chunk, flags);
        } else {
            sent = arq_.sendDataWithFlags(chunk, flags);
        }
        if (sent) {
            noteDataTurnPayloadStarted(chunk.size());
        }
    }

    // Flush burst buffer
    if ((is_ofdm || is_mc_dpsk) && on_transmit_burst_) {
        burst_mode_active_ = false;
        flushBurstBuffer(retransmitted_frames > 0);
    }
}

// §15 step 4d-ii: receiver-side tone-burst ACK handoff. Mirrors the OFDM
// GROUP_ACK arrival path at connection.cpp:2516, but takes a ToneBurstAckDetection
// (already decoded by the StreamingDecoder's monitor — no frame parse needed).
//
// Quality mapping for the rate controller:
//   - ACK  -> quality 1.0 (clean decode; the receiver couldn't have CRC-verified
//             a tone-burst payload otherwise). The 3-bit rate_hint field in the
//             payload is NOT consumed yet — that's a future refinement; for v1
//             the ACK/NACK semantic is all we use.
//   - NACK -> quality 0.0 (receiver couldn't decode -> step rate down).
//
// group_seq is 6 bits on the wire (mod 64). For files with <= 64 groups (~1 MB
// at QPSK R3/4) this matches the in-flight group exactly. Beyond that, the
// caller must extend the wire format; not gated for v1.
bool Connection::isToneBurstAckCandidatePlausible(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const {
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        return false;
    }
    if (isCrossingLaunchAckCopy(payload)) {
        return false;  // not an answer to the burst on air: keep listening for the one that is
    }
    // The same for a copy of the ACK that launched a latent startup probe: while the one probe
    // group is airborne every flagged command is that launch ACK's diversity (target outcomes are
    // unflagged). Rejected here, the monitor keeps listening for the probe's own verdict; consumed
    // in onToneBurstAck (still there as a backstop) the monitor had already disarmed on it
    // (BUG-STARTUP-PROBE-COPY-DISARMS-MONITOR).
    if (tx_latent_startup_probe_active_ && tx_latent_startup_probe_airborne_) {
        const uint8_t authority_word = static_cast<uint8_t>((payload.rate_hint & 0x7) |
                                                            ((payload.rung_cmd & 0x3) << 3));
        if ((authority_word & kRungAuthorityStartupProbeFlag) != 0) {
            return false;
        }
    }

    // The reserved WAITING-REBASE voice is intentionally outside the sender's
    // ordinary SACK support. It is the one legitimate NACK-typed tone accepted by
    // onToneBurstAck(), and must remain audible while the ARQ grid is unanchored.
    if (payload.type == ultra::waveform::tone_burst_ack::AckType::Nack &&
        payload.rung_cmd ==
            ultra::waveform::tone_burst_ack::kRungCmdReserved &&
        payload.frame_mask == 0 && payload.rate_hint == 0 &&
        payload.drive_advisory ==
            ultra::waveform::tone_burst_ack::kDriveAdvisoryHold) {
        return true;
    }
    if (payload.type != ultra::waveform::tone_burst_ack::AckType::Ack) {
        return false;
    }
    return arq_.isToneBurstAckPlausible(
        payload.group_seq, payload.frame_mask, payload.move_epoch);
}

// The receiver's side of the ACK/resend race (BUG-RTO-SHORTER-THAN-PEER-ACK). The frontend keys the
// tone ACK at a length its own SNR picks (0.4-6.8 s); the sender resends the group when its
// retransmission timeout expires, timed from the burst's key-up, and on a half-duplex radio it then
// hears none of an ACK still on the air (AWGN 3 dB: 6.8 s ACKs against an 8.35 s deadline from a
// 2.4 s frame - every ACK met the resend). Both ends build the same timeout table for the rung, so
// this end knows the slot the sender left: the timeout for the group's frame count, minus the burst's
// airtime and the decode/turnaround margin the timeout formula budgets. The ACK's 34 symbols must
// fit in it; the frontend caps its staircase pick to the longest rung that does.
void Connection::publishToneAckAirtimeCap() {
    namespace tba = ultra::waveform::tone_burst_ack;
    // The burst this ACK answers: its group size when one arrived since the previous ACK, else the
    // DATA frames delivered since then (a resend that came frame by frame, never through a group -
    // else the cap stays at the last 8-frame burst and its long ACKs meet the one-frame resend),
    // else one frame (the shortest deadline the sender can be on).
    const bool group_sized = tone_ack_group_sized_ && tone_ack_burst_frames_ > 0;
    const size_t frames = group_sized ? tone_ack_burst_frames_
                                      : std::max<size_t>(1, tone_ack_frames_since_ack_);
    tone_ack_group_sized_ = false;
    tone_ack_frames_since_ack_ = 0;
    uint32_t burst_ms = 0;
    uint32_t frame_ms = 0;
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        burst_ms = connection_policy::wideOFDMBurstAirtimeMs(data_modulation_, data_code_rate_,
                                                              frames, data_frame_cw_count_);
        frame_ms = burst_ms / static_cast<uint32_t>(frames);
    } else if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        frame_ms = connection_policy::mcDpskFrameTiming(data_modulation_,
                                                        config_.mc_dpsk_num_carriers,
                                                        config_.mc_dpsk_samples_per_symbol,
                                                        data_frame_cw_count_).data_ms;
        burst_ms = frame_ms * static_cast<uint32_t>(frames);
    } else if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        frame_ms = connection_policy::narrowOFDMFrameTiming(data_modulation_, data_code_rate_,
                                                            data_frame_cw_count_).data_ms;
        burst_ms = frame_ms * static_cast<uint32_t>(frames);
    } else {
        tone_ack_max_symbol_ms_.store(UINT32_MAX, std::memory_order_release);
        tone_ack_peer_rto_ms_.store(0, std::memory_order_release);
        return;
    }
    // The deadline the sender commits for such a round: the unified-burst physical timeout on wide
    // OFDM (what finalizeUnifiedBurstWindow arms), the ARQ's per-count table elsewhere.
    const uint64_t rto = (negotiated_mode_ == WaveformMode::OFDM_CHIRP)
                             ? unifiedBurstAckTimeoutMs(frames)
                             : arq_.ackTimeoutForFrameCount(frames);
    const uint64_t margin = 700u + std::max<uint32_t>(700u, frame_ms / 2u);  // as the timeout budgets
    const uint64_t used = static_cast<uint64_t>(burst_ms) + margin;
    const uint64_t slot = rto > used ? rto - used : 0;
    const uint32_t cap = static_cast<uint32_t>(slot / tba::kTotalSymbols);
    tone_ack_max_symbol_ms_.store(cap, std::memory_order_release);
    // Only a wideband OFDM group stamps its start on the sample clock (noteGroupStartAbs): for a
    // frame-by-frame resend or a light-LTS singleton the frontend's anchor is an older group's, and
    // on another waveform another waveform's, so no measured re-check there.
    tone_ack_peer_rto_ms_.store(
        negotiated_mode_ == WaveformMode::OFDM_CHIRP && group_sized
            ? static_cast<uint32_t>(std::min<uint64_t>(rto, UINT32_MAX))
            : 0u,
        std::memory_order_release);
}

bool Connection::onToneBurstAck(
    const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& detection) {
    MessageTxStatusDeferralGuard status_guard(*this);
    notePeerHeard();
    if (disconnect_teardown_active_) {
        return false;
    }
    // TXLAT (ULTRA_TXLAT_DIAG): timestamp the two boundaries that bracket a half-duplex
    // turnaround on the SENDER's own clock, so the interval can be decomposed without
    // mixing clocks across stations (measured: encode+ARQ is 62-89 ms, and airtime
    // is 81-84% of wall clock; see docs/CHANGELOG.md).
    // WARN level so it survives the default log level; env-gated so it costs nothing off.
    if (std::getenv("ULTRA_TXLAT_DIAG")) {
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        LOG_MODEM(WARN, "TXLAT ack_heard us=%lld", static_cast<long long>(now_us));
    }

    if (state_ != ConnectionState::CONNECTED) return false;

    // WAITING-REBASE voice (BUG-UNANCHORED-SILENCE-ESCAPE, design §5.3): rung_cmd==3 is NOT an ack — it is the unanchored peer's
    // only utterance ("I am alive, forward data is arriving, but the era-base frame
    // keeps dying — resend it"). Consume it FIRST and consume it WHOLE: its mask is
    // meaningless (must not reach the ARQ as a SACK) and it must not feed the rate
    // controller a 0 (the voice is proof the forward link WORKS — treating it as
    // demote evidence would re-manufacture the exact collapse it exists to prevent).
    if (detection.payload.type ==
            ultra::waveform::tone_burst_ack::AckType::Nack &&
        detection.payload.rung_cmd ==
            ultra::waveform::tone_burst_ack::kRungCmdReserved &&
        detection.payload.frame_mask == 0 &&
        detection.payload.rate_hint == 0 &&
        detection.payload.drive_advisory ==
            ultra::waveform::tone_burst_ack::kDriveAdvisoryHold) {
        const int seen = static_cast<int>(detection.payload.group_seq);
        // Reset the collapse evidence every voice copy: silence-while-unanchored is
        // by design, not a forward crater (the E1/D1/D3 manufactured demotes).
        zero_progress_rounds_ = 0;
        if (seen != rx_rebase_voice_seq_seen_) {
            rx_rebase_voice_seq_seen_ = seen;
            LOG_MODEM(WARN,
                      "Connection: WAITING-REBASE voice from peer (seq=%d) — "
                      "re-sending era base standalone; zero-progress evidence reset",
                      seen);
            arq_.expireBaseSlotTimerForRebase();
        }
        return true;  // consumed whole — no ARQ sack, no controller feed, no advisory
    }

    // FOREIGN-SEMANTICS gate (BUG-TONEACK-FABRICATION): nothing on
    // the unified path emits a Nack-TYPED tone burst — a crater'd group still acks as
    // an Ack-typed no-progress SACK (sendSack: base = rx_base-1, holes in the mask),
    // and the only real Nack producer is the WAITING-REBASE voice, whose group_seq is
    // a BURST-GROUP ordinal in a DIFFERENT sequence space (consumed above when
    // always). A Nack-typed detection reaching this point is foreign
    // or corrupt (e.g. a stale-audio re-decode at the wrong symbol_ms rung that
    // flukes Costas+Hamming+CRC-12) — its fields must NEVER be indexed into the ARQ
    // window, the rate controller, or the drive advisory. Consume it whole; worst
    // case is one lost real ack, which the RTO covers.
    if (detection.payload.type == ultra::waveform::tone_burst_ack::AckType::Nack) {
        LOG_MODEM(WARN,
                  "Connection: Nack-typed tone-burst detection dropped whole "
                  "(group_seq=%u mask=0x%X) — foreign or corrupt",
                  detection.payload.group_seq,
                  detection.payload.frame_mask);
        return true;
    }

    // The flagged ACK which LAUNCHED a startup probe may be re-detected while the
    // resulting target group is already on air/waiting for its own verdict.  It is
    // ARQ-support-valid as a base-1/no-progress copy, so letting it reach the generic
    // tone-SACK path can schedule another file refill and put a second R2/3 group on
    // air before the first probe reaches RTO.  Once the one physical probe is airborne,
    // every flagged command is necessarily launch-ACK diversity, not a target outcome
    // (target success/rollback ACKs are deliberately unflagged). Consume it whole.
    if (tx_latent_startup_probe_active_ &&
        tx_latent_startup_probe_airborne_) {
        const uint8_t authority_word = static_cast<uint8_t>(
            (detection.payload.rate_hint & 0x7) |
            ((detection.payload.rung_cmd & 0x3) << 3));
        if ((authority_word & kRungAuthorityStartupProbeFlag) != 0) {
            LOG_MODEM(INFO,
                      "Connection: duplicate LATENT startup launch ACK consumed while "
                      "one-shot target group awaits verdict");
            return true;
        }
    }

    // TRANSPORT MERGE (step 1): when interactive tone-burst acks are enabled and we have
    // interactive SR-ARQ frames in flight (no active burst owns this ack), route it to
    // the ARQ window. The ARQ reconstructs the seq and drives its normal ack path.
    //
    // COALESCE THE REFILL: a cumulative ack of N frames fires on_send_complete_ N times,
    // each of which would otherwise call sendNextFileChunk() immediately — fragmenting
    // the next window into N tiny bursts (the "3+1+1+1" / shorter-burst chains observed).
    // Bracket the ack with the SAME arq_callback_defer_refill_ guard processArqFrame uses
    // so all N completions defer to ONE runDeferredArqRefill() → ONE budget-sized burst.
    if (arq_.getTxInFlightBytes() > 0) {
        const bool outermost = !arq_callback_defer_refill_;
        if (outermost) arq_callback_defer_refill_ = true;
        // §RETX-PACING §1.1: re-arm the progress sentinel FIRST so the reading below is
        // exactly what THIS ack produced — a leftover value from any non-round ack path
        // (e.g. a control-frame SACK through processArqFrame) must not leak into round
        // accounting when this ack gets dedup/stale-dropped inside handleAckFrame.
        arq_.consumeAckProgress();
        // MOVE-EPOCH: hand the payload's era echo (bits 40-41) to the ARQ, which
        // folds it into the synthetic SACK and gates retirement on it (no-op OFF).
        const bool accepted = arq_.onToneBurstAck(
            detection.payload.group_seq, detection.payload.frame_mask,
            detection.payload.move_epoch);
        if (!accepted) {
            // ARQ rejected an impossible/stale-era payload. Treat it exactly like ACK
            // loss: it must not steer the rate, ALC, retry pacing, or file refill. A
            // same-era identical keepalive is accepted by ARQ and still reaches the
            // file-tail pre-RTO escape below.
            if (outermost) arq_callback_defer_refill_ = false;
            return false;
        }
        // RX-AUTHORITY: the receiver commands the rung outright — the ACK's
        // [rate_hint|rung_cmd] bits are its ABSOLUTE canonical rung index; the sender has
        // no rate driver of its own (one decision-maker, where the channel is measured).
        // Ack-SILENCE safety rails (stuck-frame escape, waveform-follow cross-down, RTO
        // machinery) stay live — no command crosses a blackout.
        if (negotiated_mode_ == WaveformMode::MC_DPSK) {
            // MC-DPSK rate change: the five bits are the receiver's constellation command.
            maybeObeyMcDpskRungCommand(
                static_cast<uint8_t>((detection.payload.rate_hint & 0x7) |
                                     ((detection.payload.rung_cmd & 0x3) << 3)),
                detection.payload.group_seq);
            if (negotiated_mode_ == WaveformMode::OFDM_CHIRP && probation_.active() &&
                !probation_.receiver()) {
                // This ACK launched an up-crossing: its repeats must not open a second group.
                probation_.markLaunchAck(detection.payload.group_seq,
                                         detection.payload.frame_mask);
            }
        } else {
            const uint8_t cmd_word = static_cast<uint8_t>(
                (detection.payload.rate_hint & 0x7) |
                ((detection.payload.rung_cmd & 0x3) << 3));
            if (negotiated_mode_ == WaveformMode::OFDM_CHIRP && probation_.active() &&
                !probation_.receiver() && arq_.lastAckProgressFrames() > 0) {
                endCrossingProbe(/*held=*/true);  // OFDM data got through after an up-crossing
            }
            if (maybeObeyCrossingCommand(cmd_word, "receiver command")) {
                // Down-crossing (an MC-DPSK rung in an OFDM session): the ladder's own
                // authority command does not apply to the waveform this ACK just left.
            } else if (acceptAuthorityCommandRevision(
                    cmd_word, detection.payload.group_seq,
                    detection.payload.frame_mask, detection.payload.move_epoch)) {
                // The receiver updates its clean-group streak before pricing this
                // command.  Sender round accounting runs later in this callback so
                // refill remains coalesced, but target-burst economics must include
                // the same just-accepted clean round.  Otherwise the selector can
                // price the escalated N=8 geometry while this guard sees stale N=5.
                const bool accepted_clean_round =
                    arq_.lastAckProgressFrames() > 0 &&
                    arq_.getTxInFlightBytes() == 0;
                maybeObeyAuthorityCommand(cmd_word, accepted_clean_round);
            }
        }
        // Software-ALC sender side (BUG-QAM16-RIG-LEVEL-BUDGET): the receiver's
        // drive advisory rides bits [30..31] of this ACK. Hand a non-hold advisory
        // to the host (the host owns tx_drive), which applies at most ONE step per
        // ACKed group (dedup by group_seq), clamped to [configured baseline, 0.85].
        // Advisory 3 (reserved) is treated as hold. ACK loss is stateless-safe:
        // the advisory simply doesn't arrive and the next group's ACK re-derives it.
        {
            const uint8_t advisory = detection.payload.drive_advisory;
            // The receiver's steadiness verdict for this direction (kDriveAdvisorySteadyHold).
            peer_reports_steady_ =
                advisory == ultra::waveform::tone_burst_ack::kDriveAdvisorySteadyHold;
            if (connection_policy::softwareAlcEnabled() && on_drive_advisory_ &&
                (advisory == ultra::waveform::tone_burst_ack::kDriveAdvisoryUp ||
                 advisory == ultra::waveform::tone_burst_ack::kDriveAdvisoryDown)) {
                on_drive_advisory_(advisory, detection.payload.group_seq);
            }
        }
        if (outermost) {
            arq_callback_defer_refill_ = false;
            // §RETX-PACING §1.1 round boundary: every tone-burst ack ends a resend round.
            // Read the ARQ's identity-agnostic progress (base advance + new SACK bits;
            // −1 = the ack was dedup/stale-dropped ⇒ NOT a round) exactly once. Progress
            // resets the streak + releases any hold; a zero-progress round counts toward
            // the collapse escape and (knob-gated) arms the trough deferral BEFORE the
            // refill below, so the refill latches instead of re-blasting into the trough.
            const int round_progress = arq_.lastAckProgressFrames();
            arq_.consumeAckProgress();
            noteArqRoundOutcome(round_progress, "toneburst-ack");
            // STOP-AND-WAIT: every tone-burst ack is a TURN boundary — it's now our turn
            // to send the next burst (resend remaining holes + new frames). Trigger the
            // refill even when the cumulative base did NOT advance: a SACK with a hole at
            // base (e.g. "I have 4,5, missing 3") doesn't fire on_send_complete_, but it's
            // still our turn to re-send the hole. sendNextFileChunk() coalesces
            // [holes]+[new] into one budget burst; an empty turn (nothing to send) no-ops.
            // FILE is deliberately different from fragmented messages here.  A receiver
            // keepalive re-emits the same cumulative SACK after a repair/ACK was lost, so
            // ARQ correctly reports -1 even though the waveform is a fresh physical turn.
            // Refill files on *any* detected tone ACK to preserve that pre-RTO stall
            // escape.  The physical tone monitor consumes at most one detection per arm;
            // the wire format has no round nonce with which Connection could distinguish
            // a fresh identical keepalive from a delayed copy by payload alone.
            if (file_transfer_.getState() == FileTransferState::SENDING) {
                deferred_file_refill_ = true;
            }
            // Fragmented messages use the same stop-and-wait tone-SACK turns as files.
            // A FINAL message frame can expose a base hole after every original
            // fragment has already been submitted; no completion callback fires for
            // that hole, so explicitly schedule the [holes]+[new] refill here. A
            // duplicate/stale ACK reports -1 and must not launch the same repair twice.
            if (round_progress >= 0 && isOFDMMode(negotiated_mode_) &&
                !pending_tx_fragments_.empty() &&
                arq_.getTxInFlightBytes() > 0) {
                deferred_fragment_refill_ = true;
            }
            runDeferredArqRefill();
        }
        return true;
    }

    // Ack arrived with no in-flight ARQ bytes (nothing to advance) → nothing to do.
    return false;
}

} // namespace protocol
} // namespace ultra
