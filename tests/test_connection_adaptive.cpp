// Connection mode-change / handshake / ARQ-config regression tests. These exercise
// connection plumbing (the synchronized requestModeChange() MODE_CHANGE handshake,
// ARQ config, rate commands), not the rate-selection ladder itself.
#include "env_compat.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"
#include "helpers/temp_dir.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <system_error>

using namespace ultra;
using namespace ultra::protocol;

namespace {

int tests_run = 0;
int tests_failed = 0;

#define CHECK(cond, msg) \
    do { \
        ++tests_run; \
        if (!(cond)) { \
            ++tests_failed; \
            std::cout << "FAIL: " << msg << "\n"; \
            return; \
        } \
    } while (0)

std::string createFile(const std::filesystem::path& dir, size_t bytes) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) return {};

    const auto path = dir / "payload.bin";
    std::ofstream out(path, std::ios::binary);
    if (!out) return {};
    for (size_t i = 0; i < bytes; ++i) {
        out.put(static_cast<char>((i * 17 + 3) & 0xFF));
    }
    return path.string();
}

struct TempPayloadFile {
    ultra::test::TempDir dir;
    std::string path;

    TempPayloadFile(const std::string& prefix, size_t bytes)
        : dir(prefix) {
        if (dir.valid()) {
            path = createFile(dir.path(), bytes);
        }
    }
};

// A logical message's terminal outcome as the host sees it through the live status hook
// (setMessageTxStatusCallback, the GUI's and the TNC's): true = DELIVERED, false = FAILED.
// SUBMITTED is not an outcome.
void recordTerminalOutcome(const Connection::MessageTxStatusEvent& event,
                           std::vector<bool>& outcomes) {
    if (event.status == Connection::MessageTxStatus::DELIVERED) {
        outcomes.push_back(true);
    } else if (event.status == Connection::MessageTxStatus::FAILED) {
        outcomes.push_back(false);
    }
}

} // namespace

namespace ultra {
namespace protocol {

struct ConnectionAdaptiveTestAccess {
    static void makeLocalIss(Connection& c) {
        c.turn_.setLocalHolds(true);
        c.turn_.setPeerRequested(false);
        c.turn_.setRequestPending(false);
        c.turn_.setPeerDataSinceConnect(false);
        c.turn_.setYieldPending(false);
        c.data_turn_payload_bytes_sent_ = 0;
        c.data_turn_contended_ms_ = 0;
        c.data_turn_tx_guard_ms_ = 0;
        c.turn_request_retransmit_ms_ = 0;
        c.turn_request_holdoff_ms_ = 0;
    }

    // The peer holds the DATA turn: this end only receives - a data receiver's real state (the
    // anchored-burst backstop applies only there; BUG-SENDER-BACKSTOP-STEALS-ACK).
    static void makePeerIss(Connection& c) { c.turn_.setLocalHolds(false); }
    static void makeUnconfirmedResponder(Connection& c) {
        c.is_initiator_ = false;
        c.handshake_confirmed_ = false;
        c.turn_.setLocalHolds(false);
        c.responder_half_open_ms_ = 0;
        c.responder_quiet_ms_ = 0;
        c.call_.answered(Bytes(35, 0x01), std::nullopt, 0, false);
    }
    static uint32_t connectRetryIntervalMs(const Connection& c) { return c.connectRetryIntervalMs(); }
    static uint32_t connectControlAirtimeMs(const Connection& c) { return c.connectControlFrameAirtimeMs(); }
    // The next CONNECT is 1 ms away (the call's own clock run forward).
    static void makeRetryDueNow(Connection& c) { c.tick(c.call_.msToNextConnect() - 1); }
    static int connectRetryCount(const Connection& c) { return c.call_.retries(); }
    static uint32_t publishToneAckCap(Connection& c, size_t frames) {
        c.last_rx_group_frames_ = frames;
        c.tone_ack_burst_frames_ = frames;
        c.tone_ack_group_sized_ = true;
        c.publishToneAckAirtimeCap();
        return c.toneAckMaxSymbolMs();
    }

    static void makeConnectedOFDM(Connection& c,
                                  CodeRate rate,
                                  float snr = 15.0f,
                                  float fading = 0.05f,
                                  Modulation modulation = Modulation::QPSK) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::OFDM_CHIRP;
        c.data_modulation_ = modulation;
        c.data_code_rate_ = rate;
        c.measured_snr_db_ = snr;
        c.fading_index_ = fading;
        makeLocalIss(c);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }

    // INV-STATION-ID-001: this station's CONNECT_ACK went as a tone (it named itself to nobody).
    static void setStationIdFirstEarly(Connection& c, bool early) { c.station_id_first_early_ = early; }

    // A flat retransmission timeout for every in-flight count (the sender's INFLIGHT-RTO table).
    static void setFlatAckTimeout(Connection& c, uint32_t timeout_ms) {
        c.arq_.setAckTimeout(timeout_ms);
        uint32_t table[selective_repeat_arq_policy::kMaxWindow + 1] = {};
        for (auto& t : table) t = timeout_ms;
        c.arq_.setAckTimeoutTable(table, selective_repeat_arq_policy::kMaxWindow + 1);
    }

    static void makeConnectedNarrowOFDM(Connection& c) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::OFDM_NARROW;
        c.data_modulation_ = Modulation::QPSK;
        c.data_code_rate_ = CodeRate::R1_4;
        c.data_frame_cw_count_ = v2::kDefaultFixedFrameCodewords;
        c.config_.fixed_frame_codewords = v2::kDefaultFixedFrameCodewords;
        c.measured_snr_db_ = 8.0f;
        c.fading_index_ = 0.30f;
        makeLocalIss(c);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }

    static void makeConnectedMCDPSK(Connection& c) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::MC_DPSK;
        c.data_modulation_ = Modulation::DBPSK;
        c.data_code_rate_ = CodeRate::R1_4;
        c.data_frame_cw_count_ = v2::kDefaultFixedFrameCodewords;
        c.config_.fixed_frame_codewords = v2::kDefaultFixedFrameCodewords;
        c.config_.mc_dpsk_num_carriers = 8;
        c.config_.mc_dpsk_samples_per_symbol = 1024;
        c.measured_snr_db_ = 5.0f;
        c.fading_index_ = 0.30f;
        makeLocalIss(c);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }

    static void makeResponderWithCachedConnectAck(
        Connection& c, WaveformMode mode = WaveformMode::OFDM_CHIRP) {
        c.local_call_ = "K2DEF";
        c.remote_call_ = "W1ABC";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = false;
        c.handshake_confirmed_ = false;
        c.negotiated_mode_ = mode;
        // What the session commits (QPSK on OFDM, DQPSK on MC-DPSK).
        c.data_modulation_ = connection_policy::committedModulationFor(mode, Modulation::DQPSK);
        c.data_code_rate_ = CodeRate::R1_4;
        c.call_.answered(Bytes{0x55, 0x4C, static_cast<uint8_t>(v2::FrameType::CONNECT_ACK)},
                         std::nullopt, 0, false);
    }

    static void makeConnectedInitiator(Connection& c, WaveformMode mode) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = mode;
        // What the session commits (QPSK on OFDM, DQPSK on MC-DPSK).
        c.data_modulation_ = connection_policy::committedModulationFor(mode, Modulation::DQPSK);
        c.data_code_rate_ = CodeRate::R1_4;
        makeLocalIss(c);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
    }

    static void makeConnectedEndpoint(Connection& c,
                                      const std::string& local,
                                      const std::string& remote,
                                      bool initiator) {
        c.local_call_ = local;
        c.remote_call_ = remote;
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = initiator;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::OFDM_CHIRP;
        c.data_modulation_ = Modulation::QPSK;
        c.data_code_rate_ = CodeRate::R2_3;
        c.measured_snr_db_ = 20.0f;
        c.fading_index_ = 0.30f;
        c.turn_.setLocalHolds(initiator);
        c.turn_.setPeerRequested(false);
        c.turn_.setRequestPending(false);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }

    static void enterConnected(Connection& c) {
        c.enterConnected();
    }

    static void enterConnected(Connection& c, bool automatic_rate_allowed) {
        c.enterConnected(automatic_rate_allowed);
    }

    static void makeConnectingWithOutboundForce(Connection& c,
                                                Modulation mod,
                                                CodeRate rate) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTING;
        // Our call, its forces on, its first CONNECT held (a busy channel): nothing is keyed.
        c.call_.placeCall({"K2DEF", mod, rate});
    }

    static void handleConnectAck(Connection& c, const v2::ConnectFrame& frame) {
        c.handleConnectAck(frame, "K2DEF");
    }

    static void noteDataTurnPayloadStarted(Connection& c, size_t payload_bytes) {
        c.noteDataTurnPayloadStarted(payload_bytes);
    }

    static bool interactiveInitiatorYieldDone(const Connection& c) {
        return c.interactive_initiator_yield_done_;
    }

    static void transmitFrame(Connection& c, const Bytes& frame) {
        c.transmitFrame(frame);
    }

    static void transmitFrameBatch(Connection& c, const std::vector<Bytes>& frames) {
        c.transmitFrameBatch(frames);
    }

    static uint32_t connectRetryInterval(Connection& c) {
        return c.connectRetryIntervalMs();
    }

    static uint32_t modeChangeRetryMs(Connection& c) {
        return c.modeChangeRetryMs();
    }

    static uint32_t disconnectRetryIntervalMs(const Connection& c) {
        return c.disconnectRetryIntervalMs();
    }

    static uint32_t disconnectResponderGraceMs(const Connection& c) {
        return c.disconnectResponderGraceMs();
    }

    static uint32_t disconnectAckRetransmitMs(const Connection& c) {
        return c.disconnectAckRetransmitMs();
    }

    static uint32_t disconnectControlKeydownMs(const Connection& c) {
        return c.disconnectControlKeydownMs();
    }

    static int disconnectUsefulRetryCount(const Connection& c) {
        return c.disconnectUsefulRetryCount();
    }

    static bool disconnectPending(const Connection& c) {
        return c.close_.grace;
    }

    static uint32_t disconnectPendingMs(const Connection& c) {
        return c.close_.grace_ms;
    }

    static int disconnectAckRepeatCount(const Connection& c) {
        return c.close_.ack_repeat_count;
    }

    static int disconnectAckMaxProactiveRepeats(const Connection& c) {
        return c.disconnectAckMaxProactiveRepeats();
    }

    static int disconnectRetryCount(const Connection& c) {
        return c.close_.retry_count;
    }

    static uint32_t disconnectTimeoutRemainingMs(const Connection& c) {
        return c.timeout_remaining_ms_;
    }

    static int modeChangeMaxRetries() {
        return Connection::MODE_CHANGE_MAX_RETRIES;
    }

    static int modeChangeRetryCount(const Connection& c) {
        return c.mode_change_retry_count_;
    }

    static void setCoherenceDoppler(Connection& c, float doppler_hz) {
        c.coherence_doppler_hz_ = doppler_hz;
        c.coherence_valid_ = true;
    }

    static bool handshakeConfirmed(const Connection& c) {
        return c.handshake_confirmed_;
    }

    static void setResponderHandshakeWait(Connection& c, uint32_t ms) {
        c.responder_handshake_wait_ms_ = ms;
    }

    static bool connectAckCached(const Connection& c) {
        return c.call_.hasAckCopy();
    }

    static void startFile(Connection& c, const std::string& path) {
        CHECK(c.file_transfer_.startSend(path), "startSend should succeed");
    }
    static void pumpFile(Connection& c) { c.sendNextFileChunk(); }
    static uint32_t filePendingChunks(const Connection& c) {
        return c.file_transfer_.pendingChunkCount();
    }
    static size_t fileRemainingBytes(const Connection& c) {
        return c.file_transfer_.remainingTxBytes();
    }

    static void fillArqWindow(Connection& c, size_t in_flight_frames) {
        for (size_t i = 0; i < in_flight_frames; ++i) {
            CHECK(c.arq_.sendFixedDataWithFlags(
                      Bytes(16, static_cast<uint8_t>(0x42 + i)), v2::Flags::MORE_FRAG),
                  "seed DATA frame should enter ARQ window");
        }
    }

    static void createRetransmissionPressure(Connection& c, size_t in_flight_frames) {
        c.arq_.setAckTimeout(100);
        fillArqWindow(c, in_flight_frames);
        advanceRetransmissionPressure(c);
    }

    static void advanceRetransmissionPressure(Connection& c) {
        c.arq_.tick(150);
    }

    static void createRetransmissionPressure(Connection& c) {
        createRetransmissionPressure(c, 1);
    }

    static bool modeChangePending(const Connection& c) {
        return c.mode_change_pending_;
    }

    static CodeRate pendingRate(const Connection& c) {
        return c.pending_code_rate_;
    }

    static Modulation pendingModulation(const Connection& c) {
        return c.pending_modulation_;
    }

    static uint16_t modeChangeSeq(const Connection& c) {
        return c.mode_change_seq_;
    }

    // The sender's channel class (docs/SENDER_CHANNEL_CLASS_DESIGN_2026_12_11.md).
    static float wireFadingIndex(const Connection& c) { return c.wireFadingIndex(); }
    static float pacingDopplerHz(const Connection& c) { return c.pacingDopplerHz(); }
    static uint64_t connectSnrPoolTcMs(const Connection& c) { return c.connectSnrPoolTcMs(); }
    static int channelFrameCodewordsFor(const Connection& c, Modulation mod, CodeRate rate) {
        return c.channelFrameCodewordsFor(mod, rate);
    }
    static uint8_t pendingCwCount(const Connection& c) { return c.pending_cw_count_; }

    static size_t arqWindow(const Connection& c) {
        return c.arq_.getWindowSize();
    }

    static void abortArqPendingTx(Connection& c) {
        c.arq_.abortPendingTx();
    }

    static CodeRate arqCodeRate(const Connection& c) {
        return c.arq_.getCodeRate();
    }

    static uint32_t arqSackDelay(const Connection& c) {
        return c.arq_.getSackDelay();
    }

    static uint32_t arqAckTimeout(const Connection& c) {
        return c.arq_.getAckTimeout();
    }

    static void disableAdaptiveRate(Connection& c) {
        c.adaptive_rate_enabled_ = false;
    }

    static size_t dataPayloadCapacity(const Connection& c) {
        return c.currentDataPayloadCapacity();
    }

    static size_t burstFrameBudget(const Connection& c,
                                   bool force_full_group_start = false) {
        return c.burstAirtimeBudgetFrames(
            c.arq_.getWindowSize(), force_full_group_start);
    }

    static uint32_t unifiedBurstTimeout(const Connection& c, size_t frames) {
        return c.unifiedBurstAckTimeoutMs(frames);
    }

    static uint32_t physicalRoundTimeout(
        const Connection& c, const std::vector<Bytes>& frames,
        bool force_full_group_start = false) {
        return c.physicalDataRoundTiming(
            frames, force_full_group_start).ack_timeout_ms;
    }

    static uint64_t physicalRoundKeyedSamples(
        const Connection& c, const std::vector<Bytes>& frames,
        bool force_full_group_start = false) {
        return c.physicalDataRoundTiming(
            frames, force_full_group_start).keyed_samples;
    }

    static bool fragmentedMessagePending(const Connection& c) {
        return !c.pending_tx_fragments_.empty();
    }

    static void makeRemoteDataTurn(Connection& c) {
        c.turn_.setLocalHolds(false);
        c.turn_.setPeerRequested(false);
        c.turn_.setRequestPending(false);
        c.turn_.setYieldPending(false);
        c.data_turn_tx_guard_ms_ = 0;
        c.turn_request_retransmit_ms_ = 0;
        c.turn_request_holdoff_ms_ = 0;
    }

    static size_t queuedPayloadCount(const Connection& c) {
        return c.queued_payloads_.size();
    }


    // Application text of a queued message — the message-object identity prefix
    // (PayloadType::TEXT_MESSAGE_OBJECT + object id) is transport, not content.
    static std::string queuedPayloadText(const Connection& c, size_t index) {
        if (index >= c.queued_payloads_.size()) {
            return {};
        }
        const auto& data = c.queued_payloads_[index].data;
        auto begin = data.begin();
        if (!c.queued_payloads_[index].binary_payload &&
            data.size() >= kMessageObjectPrefixBytes &&
            data[0] == static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT)) {
            begin += static_cast<std::ptrdiff_t>(kMessageObjectPrefixBytes);
        }
        return std::string(begin, data.end());
    }

    static size_t queuedPayloadObjectId(const Connection& c, size_t index) {
        if (index >= c.queued_payloads_.size()) {
            return 0;
        }
        const auto& data = c.queued_payloads_[index].data;
        if (data.size() < kMessageObjectPrefixBytes ||
            data[0] != static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT)) {
            return 0;
        }
        return data[1];
    }

    static size_t outboundMessageRecordCount(const Connection& c) {
        return c.outbound_message_tx_records_.size();
    }

    static size_t deliveredMessageObjectIdCount(const Connection& c) {
        return c.delivered_message_object_ids_.size();
    }

    static unsigned messageGeometryRegridAttempts(const Connection& c,
                                                  size_t index) {
        if (index >= c.outbound_message_tx_records_.size()) {
            return 0;
        }
        return c.outbound_message_tx_records_[index].geometry_regrid_attempts;
    }

    static void deliverBinaryPayload(Connection& c, const Bytes& payload) {
        c.handleDataPayload(payload, false, v2::FrameType::DATA_END, v2::Flags::FINAL);
    }

    static void deliverDataPayloadWithFlags(Connection& c, const Bytes& payload,
                                            bool more_data, uint8_t flags) {
        c.handleDataPayload(payload, more_data, v2::FrameType::DATA, flags);
    }

    static Bytes queuedPayloadData(const Connection& c, size_t index) {
        return index < c.queued_payloads_.size() ? c.queued_payloads_[index].data : Bytes{};
    }

    static void deliverDataPayload(Connection& c, const Bytes& payload,
                                   bool more_data) {
        c.handleDataPayload(payload, more_data, v2::FrameType::DATA,
                            more_data ? v2::Flags::MORE_FRAG : v2::Flags::FINAL);
    }

    static bool queuedFile(const Connection& c) {
        return c.queued_file_path_.has_value();
    }

    static bool fileControllerSending(const Connection& c) {
        return c.file_transfer_.getState() == FileTransferState::SENDING;
    }

    static bool fileControllerReceiving(const Connection& c) {
        return c.file_transfer_.getState() == FileTransferState::RECEIVING;
    }

    static uint8_t activeFileTransferId(const Connection& c) {
        return c.file_transfer_.activeTransferId();
    }

    static void pumpQueuedOperation(Connection& c) {
        c.sendNextQueuedPayloadIfReady();
    }

    static void clearArqCallsigns(Connection& c) {
        c.arq_.setCallsigns({}, {});
    }

    static void restoreArqCallsigns(Connection& c) {
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
    }

    static void applyDataMode(Connection& c, Modulation mod, CodeRate rate,
                              int cw_count) {
        c.applyDataMode(mod, rate, cw_count, LadderRungId::UNKNOWN);
    }

    static size_t rxReassemblyBytes(const Connection& c) {
        return c.rx_reassembly_buffer_.size();
    }


    static bool sendFixedData(Connection& c, const Bytes& payload, uint8_t flags) {
        return c.arq_.sendFixedDataWithFlags(payload, flags);
    }

    // The MC-DPSK sender's v2 DATA frame (Connection::sendArqPayloadFrame, fixed_frame=false).
    static bool sendMcDpskData(Connection& c, const Bytes& payload, uint8_t flags) {
        return c.arq_.sendDataWithFlags(payload, flags);
    }

    static size_t rearmExactDataRound(Connection& c,
                                      const std::vector<Bytes>& frames,
                                      uint32_t timeout_ms) {
        return c.arq_.rearmTransmittedDataFrames(frames, timeout_ms);
    }

    static void setArqMaxRetries(Connection& c, int retries) {
        c.arq_.setMaxRetries(retries);
    }

    static size_t arqInFlightBytes(const Connection& c) {
        return c.arq_.getTxInFlightBytes();
    }

    static int arqMaxInFlightRetryCount(const Connection& c) {
        return c.arq_.maxInFlightRetryCount();
    }

    static void simulatePreviousBurstAired(Connection& c) {
        // These unit tests advance protocol time with tick(), not steady_clock. Clear
        // the wall-clock audio play-head between synthetic ACK turns to model the real
        // rig, where an ACK cannot arrive until the preceding burst has left the DAC.
        c.last_data_burst_end_valid_ = false;
    }

    // §RETX-PACING (docs/RETX_PACING_DESIGN_2026_07_03.md) test hooks.
    static void noteRoundOutcome(Connection& c, int progress_frames, const char* origin) {
        c.noteArqRoundOutcome(progress_frames, origin);
    }

    static int zeroProgressRounds(const Connection& c) {
        return c.zero_progress_rounds_;
    }


    // DESC-SWITCH (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md Phase 1) hooks.
    // The receiver's rate command (RX-AUTHORITY), as an ACK delivers it to the sender.
    static void obeyRateCommand(Connection& c, Modulation mod, CodeRate rate) {
        c.maybeObeyAuthorityCommand(coherentRungIndexFor(mod, rate));
    }

    static bool descSwitchFullAnchorArmed(const Connection& c) {
        return c.desc_switch_full_anchor_pending_;
    }

    static uint8_t arqTxMoveEpoch(const Connection& c) {
        return c.arq_.txMoveEpoch();
    }

    static int dataFrameCWCount(const Connection& c) {
        return c.data_frame_cw_count_;
    }

    static void setDataGeometry(Connection& c, Modulation mod, CodeRate rate,
                                int logical_cw) {
        c.data_modulation_ = mod;
        c.data_code_rate_ = rate;
        c.data_frame_cw_count_ = v2::sanitizeFixedFrameCodewords(logical_cw);
        c.config_.fixed_frame_codewords = c.data_frame_cw_count_;
        c.configureArqForCurrentDataMode();
    }

    static size_t arqWindowSize(const Connection& c) { return c.arq_.getWindowSize(); }
    static uint32_t ackTimeoutForFrameCount(const Connection& c, size_t n) {
        return c.arq_.ackTimeoutForFrameCount(n);
    }

    static uint32_t peerSilentLinkLostMs(const Connection& c) {
        return c.peerSilentLinkLostMs();
    }

    static int physicalDataFrameCWCount(const Connection& c) {
        return c.data_frame_cw_count_;
    }

    static LatentRateCandidateGeometry latentCandidateGeometry(
        const Connection& c, Modulation mod, CodeRate rate,
        bool force_full_group_start) {
        return c.latentRateCandidateGeometryFor(
            mod, rate, force_full_group_start);
    }

    static size_t currentPayloadCapacity(const Connection& c) {
        return c.currentDataPayloadCapacity();
    }

    static void setDataTurnTxGuard(Connection& c, uint32_t guard_ms) {
        c.data_turn_tx_guard_ms_ = guard_ms;
    }

    static bool tryStartQueuedFileIfReady(Connection& c) {
        return c.tryStartQueuedFileIfReady();
    }


    // LATENT-RATE/QSO-scope regression hooks. Keep the production entry point in the
    // loop so these tests pin the exact k/M plumbing rather than re-testing only the
    // standalone estimator.
    static void updateRxAuthorityExact(Connection& c, bool all_ok, float quality,
                                       bool full_crater, float delivered_fraction,
                                       uint8_t delivered_frames, uint8_t group_size,
                                       bool geometry_proven = true) {
        c.updateRxAuthorityCommand(all_ok, quality, full_crater, delivered_fraction,
                                   delivered_frames, group_size, geometry_proven);
    }

    static int latentObservations(const Connection& c) {
        return c.latent_ctl_.observations();
    }

    static int latentDecisions(const Connection& c) {
        return c.latent_ctl_.decisions();
    }

    static bool latentHasPrior(const Connection& c) {
        return c.latent_ctl_.havePrior();
    }

    static float latentPosteriorMean(const Connection& c) {
        return c.latent_ctl_.posteriorMean();
    }

    static bool latentVerdictClockValid(const Connection& c) {
        return c.goodput_last_verdict_valid_;
    }

    static void setLatentBootstrapRung(Connection& c, uint8_t rung) {
        c.latent_bootstrap_rung_ = rung;
    }

    static uint8_t latentBootstrapRung(const Connection& c) {
        return c.latent_bootstrap_rung_;
    }

    static uint8_t rxAuthorityCommand(const Connection& c) {
        return c.rx_authority_cmd_;
    }

    static void setCurrentCoherentMode(Connection& c, Modulation mod, CodeRate rate) {
        c.data_modulation_ = mod;
        c.data_code_rate_ = rate;
    }

    static void setLatentStartupProbeAllowed(Connection& c, bool allowed) {
        c.latent_startup_probe_allowed_ = allowed;
    }

    static bool latentStartupProbeAllowed(const Connection& c) {
        return c.latent_startup_probe_allowed_;
    }

    static bool rateAdaptationActive(const Connection& c) {
        return c.rateAdaptationActive();
    }

    static bool latentStartupProbeWaiting(const Connection& c) {
        return c.latent_startup_probe_waiting_;
    }

    static bool latentStartupProbeSpent(const Connection& c) {
        return c.latent_startup_probe_spent_;
    }

    static int latentStartupProbeCleanGroups(const Connection& c) {
        return c.latent_startup_probe_clean_groups_;
    }

    static int latentStartupProbePendingBaseGroups(const Connection& c) {
        return c.latent_startup_probe_pending_base_groups_;
    }

    static bool latentStartupProbeRollbackPending(const Connection& c) {
        return c.latent_startup_probe_rollback_pending_;
    }

    static bool latentStartupProbeFailed(const Connection& c) {
        return c.latent_startup_probe_failed_;
    }

    static void setLatentStartupProbeCleanGroups(Connection& c, int groups) {
        c.latent_startup_probe_clean_groups_ = groups;
    }

    static void seedLatentPrior(Connection& c, float x, float sigma_db) {
        c.latent_ctl_.seedPrior(x, sigma_db);
        c.latent_bootstrap_rung_ = kRungIdxNone;
    }

    static void maybeObeyAuthorityCommand(Connection& c, uint8_t rung,
                                           bool accepted_clean_round = false) {
        c.maybeObeyAuthorityCommand(rung, accepted_clean_round);
    }

    static bool startupProbeHasSufficientPayload(const Connection& c) {
        return c.startupProbeHasSufficientPayload();
    }

    static bool authorityClimbHasSufficientPayload(
        const Connection& c, Modulation mod, CodeRate rate,
        int post_ack_clean_streak = 0) {
        return c.authorityClimbHasSufficientPayload(
            mod, rate, post_ack_clean_streak);
    }

    static bool retireFileMetadata(Connection& c) {
        const Bytes metadata = c.file_transfer_.getNextChunk();
        if (metadata.empty() ||
            metadata.front() != static_cast<uint8_t>(PayloadType::FILE_START)) {
            return false;
        }
        c.file_transfer_.onChunkAcked();
        return true;
    }

    // Reproduce the production ordering inside onToneBurstAck(): authority is
    // evaluated while refill is deferred, the accepted clean round advances the
    // sender streak, then exactly one file refill forms the post-switch burst.
    static void obeyAuthorityAtCleanAckBoundary(Connection& c, uint8_t rung) {
        c.arq_callback_defer_refill_ = true;
        c.maybeObeyAuthorityCommand(rung, /*accepted_clean_round=*/true);
        c.noteArqRoundOutcome(/*progress_frames=*/1, "test-clean-tone-ack");
        if (c.file_transfer_.getState() == FileTransferState::SENDING) {
            c.deferred_file_refill_ = true;
        }
        c.arq_callback_defer_refill_ = false;
        c.runDeferredArqRefill();
    }

    static size_t targetProfileChunkBytes(const Connection& c,
                                          Modulation mod,
                                          CodeRate rate) {
        const int cw = connection_policy::recommendCWCountForChannel(
            mod, rate, c.negotiated_mode_,
            connection_policy::coherenceAdjustedFadingIndex(
                c.fading_index_, c.coherence_score_, c.coherence_valid_));
        const size_t payload = v2::getFixedFramePayloadCapacity(rate, cw);
        return payload - FileTransferController::FILE_DATA_OVERHEAD;
    }

    static size_t targetProfileBurstFrames(const Connection& c,
                                            Modulation mod,
                                            CodeRate rate,
                                            int clean_streak = -1) {
        const int cw = connection_policy::recommendCWCountForChannel(
            mod, rate, c.negotiated_mode_,
            connection_policy::coherenceAdjustedFadingIndex(
                c.fading_index_, c.coherence_score_, c.coherence_valid_));
        size_t window = connection_policy::ofdmWindowSize(mod, rate);
        window = std::min<size_t>(
            window, connection_policy::kToneBurstAckWindowCapFrames);
        const uint32_t ceiling_ms = connection_policy::burstAirtimeCeilingMs(
            mod, rate,
            clean_streak >= 0 ? clean_streak : c.burst_clean_group_streak_);
        return connection_policy::wideOFDMBurstFrameBudget(
            mod, rate, cw, window, ceiling_ms,
            connection_policy::kWideOFDMFullAnchorExtraMs);
    }

    static uint8_t txAuthorityLastObeyed(const Connection& c) {
        return c.tx_authority_last_obeyed_;
    }

    static size_t startupProbeTargetChunkBytes(const Connection& c) {
        return targetProfileChunkBytes(c, Modulation::QPSK, CodeRate::R2_3);
    }

    static bool txLatentStartupProbeActive(const Connection& c) {
        return c.tx_latent_startup_probe_active_;
    }

    static bool txLatentStartupProbeAirborne(const Connection& c) {
        return c.tx_latent_startup_probe_airborne_;
    }

    static void setTxLatentStartupProbeState(Connection& c, bool active,
                                              bool airborne, uint8_t base) {
        c.tx_latent_startup_probe_active_ = active;
        c.tx_latent_startup_probe_airborne_ = airborne;
        c.tx_latent_startup_probe_base_rung_ = base;
    }

    static void handleLatentStartupProbeTimeoutRollback(Connection& c) {
        c.handleLatentStartupProbeTimeoutRollback();
    }

    static uint8_t pendingModeChangeReason(const Connection& c) {
        return c.pending_reason_;
    }

    static void setBurstCleanGroupStreak(Connection& c, int streak) {
        c.burst_clean_group_streak_ = streak;
    }

    static void setAutomaticRateAllowed(Connection& c, bool allowed) {
        c.latent_startup_probe_allowed_ = allowed;
    }

    static int burstCleanGroupStreak(const Connection& c) {
        return c.burst_clean_group_streak_;
    }

    static void seedQsoScopedAdaptiveState(Connection& c) {
        c.consecutive_escape_drops_ = 2;
    }

    static int consecutiveEscapeDrops(const Connection& c) {
        return c.consecutive_escape_drops_;
    }

    static void executeEscapeDrop(Connection& c, const char* trigger) {
        c.executeEscapeDrop(trigger);
    }

    static void enterDisconnected(Connection& c) {
        c.enterDisconnected("unit-test boundary");
    }

    // Two-phase timeout-egress hooks. They model exactly the callback context used by
    // SelectiveRepeatARQ::tick(), without needing to wait through a full synthetic RTO.
    static void stageArqTimeoutBatch(Connection& c,
                                     const std::vector<Bytes>& frames) {
        c.arq_tick_in_progress_ = true;
        c.handleArqTimeoutBatch(frames);
        c.arq_tick_in_progress_ = false;
    }

    static size_t stagedArqTimeoutFrames(const Connection& c) {
        return c.staged_timeout_batch_.size();
    }

    static void flushStagedArqTimeoutBatch(Connection& c) {
        c.flushStagedArqTimeoutBatch();
    }

    static void markModeChangePending(Connection& c,
                                      uint32_t timeout_ms = 60000) {
        c.mode_change_pending_ = true;
        c.mode_change_timeout_ms_ = timeout_ms;
    }
};

} // namespace protocol
} // namespace ultra

namespace {

void test_local_mode_change_ack_reconfigures_arq() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 15.0f, 0.30f, Modulation::QPSK);
    // A coherent R2/3 rung selects the coherent wide window (16). The 16-bit tone-burst SACK
    // mask (kToneBurstAckWindowCapFrames) exactly covers it, so the window runs uncapped.
    CHECK(ConnectionAdaptiveTestAccess::arqWindow(c) == connection_policy::kCoherentWideOFDMWindowFrames,
          "coherent R2/3 wide window fits the 16-bit tone-burst SACK mask");
    CHECK(ConnectionAdaptiveTestAccess::arqWindow(c) <= connection_policy::kToneBurstAckWindowCapFrames,
          "in-flight window must never exceed the tone-burst SACK mask cap");

    c.requestModeChange(Modulation::QPSK, CodeRate::R1_4, 12.0f,
                        v2::ModeChangeReason::CHANNEL_DEGRADED);
    auto ack = v2::ControlFrame::makeAck("K2DEF", "W1ABC", c.getStats().arq.acks_received + 1);
    ack.seq = ConnectionAdaptiveTestAccess::modeChangeSeq(c);
    c.onFrameReceived(ack.serialize());

    CHECK(c.getDataCodeRate() == CodeRate::R1_4, "local MODE_CHANGE ACK should apply pending rate");
    CHECK(ConnectionAdaptiveTestAccess::arqCodeRate(c) == CodeRate::R1_4,
          "local MODE_CHANGE ACK should update ARQ code rate");
    // QPSK R1/4 is below R2/3 -> the recomputed window is the default wide window (8).
    CHECK(ConnectionAdaptiveTestAccess::arqWindow(c) == connection_policy::kWideOFDMWindowFrames,
          "local MODE_CHANGE ACK should recompute ARQ window (default wide window)");
}

void test_local_mode_change_timeout_keeps_current_arq_mode() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.50f, Modulation::QPSK);

    c.requestModeChange(Modulation::QPSK, CodeRate::R1_2, 20.0f,
                        v2::ModeChangeReason::CHANNEL_DEGRADED);
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::modeChangeRetryMs(c);

    CHECK(ConnectionAdaptiveTestAccess::modeChangePending(c),
          "test setup should leave MODE_CHANGE pending");
    // MODE_CHANGE is one hardened QPSK-R1/4 control frame in each direction.
    // It must not borrow the current 16-frame DATA deadline (fixed_default_03:
    // 44.75 s of dead air after all three ACK copies were already gone). Reuse
    // the field-proven one-frame control policy: at this geometry it floors at
    // 8 s, including audio/decode margin, and also exceeds one Good-channel Tc.
    const uint32_t expected_control_ms =
        connection_policy::computeWideOFDMAckTimeoutMs(
            Modulation::QPSK, CodeRate::R1_4,
            /*window_size=*/1,
            connection_policy::kCarrierSenseSackCoalesceMs,
            /*cw_count=*/1);
    CHECK(expected_control_ms == 8000,
          "QPSK-R1/4 single-control deadline should retain the proven 8 s floor");
    CHECK(retry_ms == expected_control_ms,
          "wide MODE_CHANGE retry should use one-control physical geometry");
    CHECK(retry_ms < ConnectionAdaptiveTestAccess::arqAckTimeout(c),
          "MODE_CHANGE retry must be decoupled from the multi-frame DATA deadline");
    const uint32_t good_tc_ms = connection_policy::coherenceTimeMsForDoppler(
        connection_policy::kGoodHFDesignDopplerHz);
    CHECK(retry_ms >= std::min(
              good_tc_ms, connection_policy::kRetxTroughDeferAbsCapMs),
          "MODE_CHANGE retries should be at least one capped Good-channel Tc apart");

    // A very slow measured fade must not resurrect a multi-tens-of-seconds pause:
    // raw Tc at 0.01 Hz is 42.3 s, but the shared trough-pacing engineering cap is
    // 8 s, equal to the already-safe control/decode deadline here.
    ConnectionAdaptiveTestAccess::setCoherenceDoppler(c, 0.01f);
    const uint32_t slow_fade_retry_ms =
        ConnectionAdaptiveTestAccess::modeChangeRetryMs(c);
    CHECK(connection_policy::coherenceTimeMsForDoppler(0.01f) >
              connection_policy::kRetxTroughDeferAbsCapMs,
          "slow-fade fixture should exercise the coherence cap");
    CHECK(slow_fade_retry_ms == expected_control_ms,
          "slow measured Doppler must be capped at the 8 s control deadline");

    for (int i = 0; i < ConnectionAdaptiveTestAccess::modeChangeMaxRetries() + 1; ++i) {
        c.tick(slow_fade_retry_ms);
    }

    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(c),
          "unresolved one-phase MODE_CHANGE should release the pending control state");
    CHECK(c.getDataCodeRate() == CodeRate::R2_3,
          "unacknowledged MODE_CHANGE must keep the proven shared data rate");
    CHECK(ConnectionAdaptiveTestAccess::arqCodeRate(c) == CodeRate::R2_3,
          "unacknowledged MODE_CHANGE must not reconfigure local ARQ alone");
}

void test_mode_change_retry_waits_for_clear_channel_without_spending_budget() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.50f, Modulation::QPSK);

    bool channel_busy = true;
    c.setChannelBusyQuery([&channel_busy] { return channel_busy; });

    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });

    c.requestModeChange(Modulation::QPSK, CodeRate::R1_2, 20.0f,
                        v2::ModeChangeReason::CHANNEL_DEGRADED);
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::modeChangeRetryMs(c);
    CHECK(tx_frames.size() == 1, "initial MODE_CHANGE request should transmit once");

    c.tick(retry_ms);
    CHECK(tx_frames.size() == 1,
          "due MODE_CHANGE retry must not key over an inbound ACK/signal");
    CHECK(ConnectionAdaptiveTestAccess::modeChangeRetryCount(c) == 0,
          "carrier-sense hold must not consume MODE_CHANGE retry budget");

    c.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(tx_frames.size() == 1,
          "busy channel should keep holding across retry polls");
    CHECK(ConnectionAdaptiveTestAccess::modeChangeRetryCount(c) == 0,
          "repeated busy polls must remain retry-budget neutral");

    channel_busy = false;
    c.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(tx_frames.size() == 2,
          "MODE_CHANGE should retry promptly after the channel clears");
    CHECK(ConnectionAdaptiveTestAccess::modeChangeRetryCount(c) == 1,
          "only committed clear-channel egress should consume retry budget");

    // Held at most one retry interval (INV-CONNECT-LBT-001): a channel that never reads quiet - a
    // carrier, a QRM station, a carrier sense that cannot tell - is keyed over, as the handshake's
    // retries are, instead of stalling the session.
    channel_busy = true;
    const size_t sent_before = tx_frames.size();
    c.tick(ConnectionAdaptiveTestAccess::modeChangeRetryMs(c));  // the next retry comes due
    uint32_t held_ms = 0;
    while (tx_frames.size() == sent_before && held_ms <= 3 * retry_ms) {
        c.tick(connection_policy::kCarrierSenseSackCoalesceMs);
        held_ms += connection_policy::kCarrierSenseSackCoalesceMs;
    }
    CHECK(tx_frames.size() == sent_before + 1 && held_ms >= retry_ms && held_ms <= retry_ms + 100,
          "a retry held for a whole retry interval keys over the busy channel");
    CHECK(ConnectionAdaptiveTestAccess::modeChangeRetryCount(c) == 2,
          "the retry keyed over a busy channel spends its budget");
}

void test_remote_mode_change_reconfigures_arq() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 15.0f, 0.30f, Modulation::QPSK);
    CHECK(ConnectionAdaptiveTestAccess::arqWindow(c) == connection_policy::kCoherentWideOFDMWindowFrames,
          "coherent R2/3 starts on the coherent wide window");

    auto frame = v2::ControlFrame::makeModeChange(
        "K2DEF", "W1ABC", 44, Modulation::QPSK, CodeRate::R1_4,
        12.0f, 0.80f, v2::ModeChangeReason::CHANNEL_DEGRADED);
    c.onFrameReceived(frame.serialize());

    CHECK(c.getDataCodeRate() == CodeRate::R1_4, "remote MODE_CHANGE should apply requested rate");
    CHECK(ConnectionAdaptiveTestAccess::arqCodeRate(c) == CodeRate::R1_4,
          "remote MODE_CHANGE should update ARQ code rate");
    // QPSK R1/4 -> default wide window (8).
    CHECK(ConnectionAdaptiveTestAccess::arqWindow(c) == connection_policy::kWideOFDMWindowFrames,
          "remote MODE_CHANGE should recompute ARQ window (default wide window)");
}

void test_remote_mode_change_ack_is_single_by_default() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.48f, Modulation::QPSK);

    // One prompt ACK preserves the clean success path. The pending sender supplies
    // useful time diversity with an 8 s request retry; receiver ACK copies at
    // ~0.25/0.83 s were both inside one 2.34 s measured fade and can collide with
    // resumed DATA after copy 1 succeeds (the ACK repeat was deleted 2026-12-06).

    auto frame = v2::ControlFrame::makeModeChange(
        "K2DEF", "W1ABC", 44, Modulation::QPSK, CodeRate::R1_2,
        19.8f, 0.48f, v2::ModeChangeReason::CHANNEL_DEGRADED);
    c.onFrameReceived(frame.serialize());

    CHECK(tx_frames.size() == 1,
          "remote MODE_CHANGE should send the first ACK immediately");

    // Past where the deleted repeat's third copy fell (3 x one control ACK's airtime + 60 ms,
    // + 30 ms jitter), well inside the 8 s MODE_CHANGE retry.
    constexpr uint32_t drain_ms = 2000;
    c.tick(drain_ms);

    CHECK(tx_frames.size() == 1,
          "default MODE_CHANGE response must not emit same-fade ACK copies");
    auto ack = v2::ControlFrame::deserialize(tx_frames.front());
    CHECK(ack && ack->type == v2::FrameType::ACK && ack->seq == 44,
          "the immediate MODE_CHANGE ACK should acknowledge the request seq");
}

// BUG-MC-RETRY-SPURIOUS fix 1: the MODE_CHANGE retry deadline HOLDS while our own
// TX is keyed — half-duplex means keyed time cannot be ACK-loss evidence (rig E1:
// the frame rode the tail of a ~10.6 s bundled key-down, so the request-anchored
// 18.2 s deadline lost to the 21-30 s pipeline and retried spuriously EVERY trough
// exchange). With the host provider reporting keyed, ticks must neither decrement
// nor fire the deadline; on key-up the deadline resumes from where it held.
// docs/SENDER_CHANNEL_CLASS_DESIGN_2026_12_11.md step 4 (BUG-MODE-CHANGE-FADING-UNGATED-FIRST-SEND):
// a MODE_CHANGE's first send and its retries carry ONE fading byte, computed at the request. An end
// without a reading this session sends "unknown", never 0.00 (AWGN); one with a fresh reading
// sends it on every copy. Until 2026-12-11 the first send carried the raw fading_index_ (0.00 on
// an unmeasured sender, shown "AWGN" at the peer) and the retries the gated value (-1, "n/a").
void test_mode_change_fading_byte_is_one_value() {
    auto first_and_retry = [](Connection& c, std::vector<Bytes>& tx_frames) {
        c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });
        c.requestModeChange(Modulation::QPSK, CodeRate::R1_2, 20.0f,
                            v2::ModeChangeReason::CHANNEL_DEGRADED);
        c.tick(ConnectionAdaptiveTestAccess::modeChangeRetryMs(c));
    };
    {   // Unmeasured: the session's handshake fed no reading (a data sender's state).
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.0f);
        std::vector<Bytes> tx;
        first_and_retry(c, tx);
        CHECK(tx.size() == 2, "MODE_CHANGE first send + one retry");
        CHECK(tx[0] == tx[1], "unmeasured: the first send and the retry are the same frame");
        auto f = v2::ControlFrame::deserialize(tx[0]);
        CHECK(f && f->type == v2::FrameType::MODE_CHANGE, "first send is a MODE_CHANGE");
        CHECK(f->getModeChangeInfo().fading_index < 0.0f,
              "unmeasured end sends unknown (-1), not 0.00 AWGN");
    }
    {   // Measured this session: the reading rides every copy.
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.0f);
        c.setChannelQuality(20.0f, 0.42f, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
        std::vector<Bytes> tx;
        first_and_retry(c, tx);
        CHECK(tx.size() == 2 && tx[0] == tx[1], "measured: first send and retry are the same frame");
        auto f = v2::ControlFrame::deserialize(tx[0]);
        CHECK(f && std::fabs(f->getModeChangeInfo().fading_index - 0.42f) < 0.006f,
              "measured: the reading (0.42) is on the wire");
    }
}

// Step 1: a fading reading belongs to its session. The protocol layer cleared the SNR pools at the
// session boundary but kept fading_index_ and its freshness clock: the next session's MODE_CHANGE
// byte (fresh for 3 Tc, 12.7 s) and the entry pick's fallback read the previous peer's channel.
void test_fading_reading_is_per_session() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.0f);
    CHECK(!c.fadingMeasured(), "no reading fed: unmeasured");
    c.setChannelQuality(20.0f, 0.42f, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    CHECK(c.fadingMeasured() && std::fabs(ConnectionAdaptiveTestAccess::wireFadingIndex(c) - 0.42f) < 1e-6f,
          "a reading this session is measured and fresh on the wire");
    ConnectionAdaptiveTestAccess::enterDisconnected(c);
    CHECK(!c.fadingMeasured(), "the session boundary clears the reading");
    CHECK(c.getFadingIndex() == 0.0f, "the cleared index is the default");
    CHECK(ConnectionAdaptiveTestAccess::wireFadingIndex(c) < 0.0f,
          "the next session's wire byte is unknown, not the previous peer's 0.42");
}

// Step 2 (INV-DESC-RUNG-PRIOR-001): the codeword count a receiver predicts for a lost descriptor is
// the count the sender announces, for every OFDM rung, though only the receiver measures the channel.
// Here the receiver holds a confident Moderate verdict and the sender none: until 2026-12-11 each end
// read its own channel class, and the receiver's 0.5 Hz walk predicted a shorter frame than the
// sender sent.
void test_lost_descriptor_prior_matches_the_unmeasured_sender() {
    Connection rx;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(rx, CodeRate::R2_3, 20.0f, 0.0f);
    rx.setChannelQuality(20.0f, 0.60f, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    rx.setChannelCoherence(connection_policy::kCoherenceModerateThreshold - 0.1f, 0.5f, /*valid=*/true);
    const float rx_class = connection_policy::coherenceAdjustedFadingIndex(0.60f,
        connection_policy::kCoherenceModerateThreshold - 0.1f, true);
    CHECK(rx_class >= kFadingGoodMax, "the receiver's verdict is Moderate");
    int capped_rungs = 0;
    for (uint8_t idx = kRungIdxQpskR14; idx < kRungIdxCount; ++idx) {
        const CoherentPick pick = coherentRungFromIndex(idx);
        Connection tx;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(tx, CodeRate::R1_4, 20.0f, 0.0f);
        tx.requestModeChange(pick.mod, pick.rate, 20.0f, v2::ModeChangeReason::CHANNEL_IMPROVED);
        const int sent = ConnectionAdaptiveTestAccess::pendingCwCount(tx);
        const int predicted = ConnectionAdaptiveTestAccess::channelFrameCodewordsFor(rx, pick.mod, pick.rate);
        CHECK(sent == predicted, "rung " << int(idx) << ": receiver predicts " << predicted
              << " codewords, the sender sends " << sent);
        CHECK(sent == connection_policy::recommendCWCount(pick.mod, pick.rate, WaveformMode::OFDM_CHIRP),
              "rung " << int(idx) << ": the agreed count is the rung's baseline");
        if (connection_policy::recommendCWCountForChannel(pick.mod, pick.rate, WaveformMode::OFDM_CHIRP,
                                                          rx_class) != sent) {
            ++capped_rungs;
        }
    }
    CHECK(capped_rungs > 0, "the Moderate walk caps some rung (the case this test guards)");
}

// Step 3: an end without a coherence verdict paces on the declared design point (ITU-R Good 0.1 Hz,
// Tc 4230 ms), whatever its fading index - identity with the old derivation, which mapped every
// unverdicted index to 0.1 Hz. A valid verdict paces on its measurement.
void test_pacing_doppler_is_the_design_point_without_a_verdict() {
    for (float fading : {0.0f, 0.05f, 0.13f, 0.42f, 0.70f, 0.99f, 2.0f}) {
        CHECK(connection_policy::retxTroughDopplerHz(0.0f, fading, 0.0f, false) ==
                  connection_policy::kGoodHFDesignDopplerHz,
              "the old unverdicted derivation is 0.1 Hz at fading " << fading);
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.0f);
        c.setChannelQuality(20.0f, fading, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
        CHECK(ConnectionAdaptiveTestAccess::pacingDopplerHz(c) == connection_policy::kGoodHFDesignDopplerHz,
              "no verdict: the design point at fading " << fading);
        CHECK(ConnectionAdaptiveTestAccess::connectSnrPoolTcMs(c) == 4230u,
              "no verdict: the pool's Tc is 4230 ms (not UINT32_MAX) at fading " << fading);
    }
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.0f);
    c.setChannelQuality(20.0f, 0.60f, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    c.setChannelCoherence(0.2f, 0.8f, /*valid=*/true);
    CHECK(ConnectionAdaptiveTestAccess::pacingDopplerHz(c) == 0.8f, "a valid verdict paces on its Doppler");
    c.setChannelCoherence(0.2f, 0.0f, /*valid=*/true);
    CHECK(ConnectionAdaptiveTestAccess::pacingDopplerHz(c) == connection_policy::kModerateHFDesignDopplerHz,
          "a valid Moderate verdict without a readout paces on Moderate's 0.5 Hz");
}

void test_mode_change_retry_holds_while_tx_keyed() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.50f, Modulation::QPSK);

    bool tx_keyed = true;
    c.setTxActiveProvider([&tx_keyed] { return tx_keyed; });

    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });

    c.requestModeChange(Modulation::QPSK, CodeRate::R1_2, 20.0f,
                        v2::ModeChangeReason::CHANNEL_DEGRADED);
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::modeChangeRetryMs(c);
    const size_t frames_after_request = tx_frames.size();

    // Keyed: three full deadlines elapse — the deadline must HOLD (no retry).
    for (int i = 0; i < 3; ++i) c.tick(retry_ms);
    CHECK(tx_frames.size() == frames_after_request,
          "keyed TX must hold the MODE_CHANGE retry deadline (no spurious retry)");
    CHECK(ConnectionAdaptiveTestAccess::modeChangePending(c),
          "the exchange must stay pending across the hold");

    // Key-up: the deadline resumes and one full deadline fires exactly one retry.
    tx_keyed = false;
    c.tick(retry_ms);
    CHECK(tx_frames.size() == frames_after_request + 1,
          "after key-up one elapsed deadline must fire exactly one retry");
}

// BUG-MC-RETRY-SPURIOUS fix 3: a re-arriving copy of an ALREADY-APPLIED MODE_CHANGE
// (sender diversity copy or its request-time-anchored spurious retry — rig E1/D1/D3:
// a retry fired EVERY trough exchange although copy #1 was ACKed) must not re-apply
// the mode, must not re-notify the GUI (the operator-visible duplicate [MODE] lines),
// and must not schedule a fresh fading-aware repeat set. The duplicate still carries
// information — the sender may have missed our ACKs — so the calibrated response is
// exactly ONE re-ACK copy per duplicate reception.
void test_duplicate_mode_change_single_reack_no_reapply() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    int notify_count = 0;
    c.setDataModeChangedCallback([&](Modulation, CodeRate, int, float, float,
                                     int, int, bool) {
        ++notify_count;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.48f, Modulation::QPSK);

    auto frame = v2::ControlFrame::makeModeChange(
        "K2DEF", "W1ABC", 44, Modulation::QPSK, CodeRate::R1_2,
        19.8f, 0.48f, v2::ModeChangeReason::CHANNEL_DEGRADED);

    // First copy: apply + one GUI notify + one immediate ACK.
    c.onFrameReceived(frame.serialize());
    CHECK(c.getDataCodeRate() == CodeRate::R1_2,
          "first MODE_CHANGE copy should apply the requested rate");
    CHECK(notify_count == 1, "first MODE_CHANGE copy should notify the GUI once");
    CHECK(tx_frames.size() == 1, "first MODE_CHANGE copy should ACK immediately");

    // Duplicate copy (same seq, same mod/rate): exactly ONE re-ACK, nothing else.
    c.onFrameReceived(frame.serialize());
    CHECK(tx_frames.size() == 2,
          "duplicate MODE_CHANGE should emit exactly one re-ACK copy");
    auto dup_ack = v2::ControlFrame::deserialize(tx_frames.back());
    CHECK(dup_ack && dup_ack->type == v2::FrameType::ACK && dup_ack->seq == 44,
          "the duplicate's re-ACK should acknowledge the request seq");
    CHECK(notify_count == 1, "duplicate MODE_CHANGE must not re-notify the GUI");
    CHECK(c.getDataCodeRate() == CodeRate::R1_2,
          "duplicate MODE_CHANGE must leave the applied mode untouched");
    CHECK(ConnectionAdaptiveTestAccess::arqCodeRate(c) == CodeRate::R1_2,
          "duplicate MODE_CHANGE must not re-run applyDataMode/ARQ reconfig");
    c.tick(2000);
    CHECK(tx_frames.size() == 2,
          "duplicate MODE_CHANGE must not schedule a fresh ACK repeat set");

    // Every further duplicate reception earns one more diversity re-ACK.
    c.onFrameReceived(frame.serialize());
    CHECK(tx_frames.size() == 3,
          "each duplicate reception should earn exactly one re-ACK copy");
    CHECK(notify_count == 1, "repeated duplicates must stay notify-silent");

    // A genuinely NEW request (fresh seq) applies normally again.
    const size_t before_new = tx_frames.size();
    auto next = v2::ControlFrame::makeModeChange(
        "K2DEF", "W1ABC", 45, Modulation::QPSK, CodeRate::R2_3,
        20.2f, 0.48f, v2::ModeChangeReason::CHANNEL_IMPROVED);
    c.onFrameReceived(next.serialize());
    CHECK(c.getDataCodeRate() == CodeRate::R2_3,
          "a new MODE_CHANGE seq should apply normally after a dedup");
    CHECK(notify_count == 2, "a new MODE_CHANGE seq should notify the GUI again");
    CHECK(tx_frames.size() == before_new + 1,
          "a new MODE_CHANGE seq should ACK immediately");

    // Seq-reuse guard: SAME seq but a DIFFERENT (mod, rate) tuple is NOT a duplicate
    // (a restarted peer restarts its seq counter) — it must be applied, not deduped.
    auto reused_seq = v2::ControlFrame::makeModeChange(
        "K2DEF", "W1ABC", 45, Modulation::QPSK, CodeRate::R1_2,
        18.0f, 0.48f, v2::ModeChangeReason::CHANNEL_DEGRADED);
    c.onFrameReceived(reused_seq.serialize());
    CHECK(c.getDataCodeRate() == CodeRate::R1_2,
          "same seq with a different mode tuple must apply (seq-reuse guard)");
    CHECK(notify_count == 3,
          "same seq with a different mode tuple must notify (it is a new request)");
}

void test_wide_ofdm_prices_the_receiver_ack_hold() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_4, 10.0f, 0.05f);

    const uint32_t sliding_delay = ConnectionAdaptiveTestAccess::arqSackDelay(c);
    const uint32_t physical_delay = connection_policy::wideOFDMSackDelayMs(
        Modulation::QPSK, CodeRate::R1_4,
        ConnectionAdaptiveTestAccess::arqWindow(c), v2::kDefaultFixedFrameCodewords);

    const auto r14_timing =
        connection_policy::wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_4);
    CHECK(sliding_delay ==
              r14_timing.data_ms + r14_timing.ack_ms + connection_policy::kCarrierSenseSackCoalesceMs,
          "wide OFDM in-stream SACK delay should be a data/ACK-airtime-derived quiet interval");
    CHECK(physical_delay > sliding_delay,
          "wide OFDM should retain physical RTO coverage");
    CHECK(ConnectionAdaptiveTestAccess::arqAckTimeout(c) ==
              connection_policy::computeWideOFDMAckTimeoutMs(
                  Modulation::QPSK, CodeRate::R1_4,
                  ConnectionAdaptiveTestAccess::arqWindow(c),
                  sliding_delay,
                  v2::kDefaultFixedFrameCodewords),
          "wide OFDM ACK timeout should remain derived from the long physical SACK hold");
}

void test_accepted_ofdm_data_sync_keeps_reactive_ack_without_proactive_tx() {
    Connection c;
    int confirmed_callbacks = 0;
    std::vector<Bytes> tx_frames;
    c.setHandshakeConfirmedCallback([&]() { ++confirmed_callbacks; });
    c.setTransmitCallback([&](const Bytes& data) { tx_frames.push_back(data); });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);

    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "responder CONNECT_ACK should start cached for reactive replay");
    c.onAcceptedOFDMDataSync(0.90f);
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "accepted OFDM sync alone must retain CONNECT_ACK for a decoded duplicate CONNECT");
    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c) && confirmed_callbacks == 0,
          "accepted OFDM sync alone must not confirm a responder handshake");

    c.tick(120000);
    CHECK(tx_frames.empty(),
          "cached CONNECT_ACK must never key up proactively, even after many retry windows");
}

void test_accepted_ofdm_data_sync_does_not_clear_non_ofdm_cache() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c, WaveformMode::MC_DPSK);

    c.onAcceptedOFDMDataSync(0.90f);
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "accepted OFDM DATA sync hook should not clear a non-OFDM cached ACK");
}

void test_all_failed_burst_group_is_not_handshake_evidence() {
    Connection c;
    int confirmed_callbacks = 0;
    c.setHandshakeConfirmedCallback([&]() { ++confirmed_callbacks; });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);

    c.onBurstGroupReceived(
        /*group_seq=*/0, {}, /*all_ok=*/false, /*quality=*/0.0f,
        /*frame_mask=*/0, /*group_size=*/6,
        /*geometry_proven=*/true);

    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c) && confirmed_callbacks == 0,
          "a delivered 0/6 group contains no peer frame and must not confirm the handshake");
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "an all-failed group must not destroy cached CONNECT_ACK recovery state");
}

void test_only_established_peer_burst_frame_confirms_handshake() {
    Connection c;
    int confirmed_callbacks = 0;
    c.setHandshakeConfirmedCallback([&]() { ++confirmed_callbacks; });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);

    auto wrong_peer = v2::makeFixedDataFrame(
        "N0BAD", "K2DEF", 0, Bytes{0x41}, CodeRate::R1_4).serialize();
    c.onBurstGroupReceived(
        /*group_seq=*/0, {wrong_peer}, /*all_ok=*/true, /*quality=*/0.9f,
        /*frame_mask=*/0x1, /*group_size=*/1,
        /*geometry_proven=*/true);
    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c) && confirmed_callbacks == 0,
          "a valid frame from another source must not confirm this peer's handshake");
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "another station's valid frame must not destroy the cached CONNECT_ACK");

    auto peer_frame = v2::makeFixedDataFrame(
        "W1ABC", "K2DEF", 0, Bytes{0x42}, CodeRate::R1_4).serialize();
    c.onBurstGroupReceived(
        /*group_seq=*/1, {peer_frame}, /*all_ok=*/true, /*quality=*/0.9f,
        /*frame_mask=*/0x1, /*group_size=*/1,
        /*geometry_proven=*/true);
    CHECK(ConnectionAdaptiveTestAccess::handshakeConfirmed(c) && confirmed_callbacks == 1,
          "first CRC-valid burst frame from the established peer must confirm immediately");
    CHECK(!ConnectionAdaptiveTestAccess::connectAckCached(c),
          "authoritative peer traffic must clear cached CONNECT_ACK recovery");
}

void test_only_established_peer_classic_frame_confirms_handshake() {
    Connection c;
    int confirmed_callbacks = 0;
    c.setHandshakeConfirmedCallback([&]() { ++confirmed_callbacks; });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);

    c.onFrameReceived(v2::ControlFrame::makeAck("N0BAD", "K2DEF", 7).serialize());
    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c) &&
              ConnectionAdaptiveTestAccess::connectAckCached(c),
          "a locally-addressed classic frame from another station is not handshake proof");

    c.onFrameReceived(v2::ControlFrame::makeAck("W1ABC", "K2DEF", 7).serialize());
    CHECK(ConnectionAdaptiveTestAccess::handshakeConfirmed(c) && confirmed_callbacks == 1,
          "first CRC-valid classic frame from the established peer must confirm immediately");
    CHECK(!ConnectionAdaptiveTestAccess::connectAckCached(c),
          "classic authoritative peer traffic must retire CONNECT_ACK recovery");
}

void test_duplicate_connect_replays_cached_connect_ack_without_confirming() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);
    c.onAcceptedOFDMDataSync(0.90f);

    c.tick(120000);
    CHECK(tx_frames.empty(),
          "half-open responder must stay silent until it decodes a duplicate CONNECT");

    auto duplicate_connect = v2::ConnectFrame::makeConnect(
        "W1ABC", "K2DEF",
        ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1,
        static_cast<uint8_t>(WaveformMode::AUTO));

    c.onFrameReceived(duplicate_connect.serialize());

    CHECK(tx_frames.size() == 1,
          "decoded duplicate CONNECT should replay the cached ACK reactively");
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c),
          "duplicate CONNECT must retain cached CONNECT_ACK for later reactive retries");
    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c),
          "duplicate CONNECT means CONNECT_ACK was lost and must not confirm responder handshake");
}

// BUG-STOP-TX-NAKS-OWN-PEER: the operator's Stop TX (abortTxNow) on a half-open responder keeps the
// session CONNECTED, but cleared the cached CONNECT_ACK - a leftover from when that cache drove a
// timed re-send. The initiator, which never heard the ACK (Stop TX cut it), retries CONNECT, and the
// responder answered its own session's peer with CONNECT_NAK: the initiator gave up and the responder
// sat half-open for 240 s. The replay is reactive (keyed only for the peer's retry), so it survives.
void test_stop_tx_keeps_cached_connect_ack_replay() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) { tx_frames.push_back(data); });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);
    c.abortTxNow();
    CHECK(c.getState() == ConnectionState::CONNECTED, "Stop TX keeps the session established");
    CHECK(tx_frames.empty(), "Stop TX itself transmits nothing");

    c.onFrameReceived(v2::ConnectFrame::makeConnect(
        "W1ABC", "K2DEF", ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1,
        static_cast<uint8_t>(WaveformMode::AUTO)).serialize());
    CHECK(tx_frames.size() == 1, "the peer's CONNECT retry must be answered once");
    const Bytes cached_ack{0x55, 0x4C, static_cast<uint8_t>(v2::FrameType::CONNECT_ACK)};  // the helper's
    CHECK(!tx_frames.empty() && tx_frames.front() == cached_ack,
          "after Stop TX the peer's CONNECT retry must get the cached CONNECT_ACK, not a NAK");
}

// BUG-HALF-OPEN-FALLBACK-STALE-MFSK: a half-open wideband responder runs two decoders that both read
// the peer's CONNECT retry - the MC-DPSK listener and the OFDM primary's half-open fallback - so one
// transmission can be delivered twice, seconds apart. One transmission earns ONE cached CONNECT_ACK
// replay (two back to back would put the second on the air while the initiator, now holding the
// first, starts its first post-handshake frame). The peer's next retry comes a full CONNECT retry
// interval after its previous transmission (the same formula on both stations), so a copy decoded
// within half of it is the transmission already answered; one decoded later is a new retry.
void test_duplicate_connect_replays_once_per_peer_transmission() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) { tx_frames.push_back(data); });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);
    c.onAcceptedOFDMDataSync(0.90f);

    const Bytes duplicate_connect =
        v2::ConnectFrame::makeConnect("W1ABC", "K2DEF",
                                      ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1,
                                      static_cast<uint8_t>(WaveformMode::AUTO))
            .serialize();
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::connectRetryIntervalMs(c);

    c.onFrameReceived(duplicate_connect);
    CHECK(tx_frames.size() == 1, "a decoded duplicate CONNECT replays the cached ACK");
    c.tick(1500);  // the other decoder's copy of the same reception, decoded 1.5 s later
    c.onFrameReceived(duplicate_connect);
    CHECK(tx_frames.size() == 1,
          "the same CONNECT transmission heard by the second decoder must not replay the ACK again");
    c.tick(retry_ms / 2u);  // the peer's next retry (>= one retry interval after the first)
    c.onFrameReceived(duplicate_connect);
    CHECK(tx_frames.size() == 2, "the peer's next CONNECT retry earns its own replay");
    CHECK(ConnectionAdaptiveTestAccess::connectAckCached(c) &&
              !ConnectionAdaptiveTestAccess::handshakeConfirmed(c),
          "replays keep the cached CONNECT_ACK and leave the handshake unconfirmed");
}

// BUG-NARROW-HANDSHAKE-AIRTIME-MODEL: a 500 Hz session's handshake rides the narrowband MC-DPSK
// profile (4 carriers, two 1000 ms chirps): its CONNECT is 446592 samples = 9304 ms on the air (GUI log,
// "Encoded frame: 36 bytes -> 162 coded -> 446592 samples"), = 2200 ms preamble + (9 + 2 x 162) symbols
// x 21.33 ms. The timers priced it as the wideband's 8-carrier frame (~5 s), so the initiator's
// CONNECT_ACK wait (4 x airtime) ended ~0.8 s after a prompt ACK.
void test_narrowband_connect_airtime_is_narrowband_profile() {
    Connection wide;
    const uint32_t wide_ms = ConnectionAdaptiveTestAccess::connectControlAirtimeMs(wide);
    CHECK(wide_ms > 4800 && wide_ms < 5300, "wideband CONNECT airtime stays ~5.05 s (8 carriers)");

    Connection forced;
    forced.setPreferredMode(WaveformMode::OFDM_NARROW);
    const uint32_t forced_ms = ConnectionAdaptiveTestAccess::connectControlAirtimeMs(forced);
    CHECK(forced_ms >= 9304 && forced_ms <= 9304 + 2 * 100 + 50,
          "a forced 500 Hz initiator prices its CONNECT at the narrowband frame (9.3 s + guards)");
    CHECK(ConnectionAdaptiveTestAccess::connectRetryIntervalMs(forced) >= 4 * 9304,
          "the CONNECT_ACK wait covers a narrowband CONNECT, the peer's turn and its CONNECT_ACK");

    Connection heard;
    heard.setNarrowbandOverride(WaveformMode::OFDM_NARROW);
    CHECK(ConnectionAdaptiveTestAccess::connectControlAirtimeMs(heard) == forced_ms,
          "a responder that heard a narrowband chirp prices the same narrowband frame");
}

void test_connect_retry_interval_is_control_airtime_derived() {
    Connection c;
    c.setLocalCallsign("W1ABC");
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });

    CHECK(c.connect("K2DEF"), "connect should start the call");
    CHECK(tx_frames.size() == 1, "connect should send the initial CONNECT");

    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::connectRetryInterval(c);
    CHECK(retry_ms > 0, "CONNECT retry interval should be derived from control airtime");

    c.tick(retry_ms - 1);
    CHECK(tx_frames.size() == 1, "CONNECT should not retry before the airtime-derived interval");

    // Every wait, the first included, adds a random back-off of up to half the interval
    // (BUG-SIMULTANEOUS-CONNECT-LOCKSTEP: two stations calling each other at the same moment).
    uint32_t waited_ms = retry_ms - 1;
    while (tx_frames.size() == 1 && waited_ms <= retry_ms + retry_ms / 2u + 100u) {
        c.tick(100);
        waited_ms += 100;
    }
    CHECK(tx_frames.size() == 2 && waited_ms <= retry_ms + retry_ms / 2u + 100u,
          "CONNECT should retry within the airtime-derived interval plus its back-off");
}

void test_disconnect_lost_ack_recovers_without_retry_grace_phase_lock() {
    Connection initiator;
    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        initiator, "W1ABC", "K2DEF", /*initiator=*/true);
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);

    std::vector<Bytes> initiator_tx;
    std::vector<Bytes> responder_tx;
    std::vector<bool> initiator_expect_full;
    std::vector<bool> responder_expect_full;
    int initiator_disconnected = 0;
    int responder_disconnected = 0;
    initiator.setTransmitInfoCallback(
        [&](const Bytes& frame, bool expect_full_anchor_after_tx) {
            initiator_tx.push_back(frame);
            initiator_expect_full.push_back(expect_full_anchor_after_tx);
        });
    responder.setTransmitInfoCallback(
        [&](const Bytes& frame, bool expect_full_anchor_after_tx) {
            responder_tx.push_back(frame);
            responder_expect_full.push_back(expect_full_anchor_after_tx);
        });
    initiator.setDisconnectedCallback(
        [&](const std::string&) { ++initiator_disconnected; });
    responder.setDisconnectedCallback(
        [&](const std::string&) { ++responder_disconnected; });

    const uint32_t retry_ms =
        ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(initiator);
    const uint32_t grace_ms =
        ConnectionAdaptiveTestAccess::disconnectResponderGraceMs(responder);
    const uint32_t repeat_ms =
        ConnectionAdaptiveTestAccess::disconnectAckRetransmitMs(responder);
    const int proactive_repeats =
        ConnectionAdaptiveTestAccess::disconnectAckMaxProactiveRepeats(responder);
    const uint32_t full_control_ms =
        ConnectionAdaptiveTestAccess::disconnectControlKeydownMs(responder);
    const int useful_retries =
        ConnectionAdaptiveTestAccess::disconnectUsefulRetryCount(initiator);

    CHECK(full_control_ms == 1616 && retry_ms == 8000 &&
              repeat_ms == 2000 && useful_retries == 2 &&
              proactive_repeats == 2,
          "default wide teardown policy must retain measured F=1616/R=8000/N=2/S=2000/P=2");
    const uint32_t nominal_last_retry_ms = useful_retries * retry_ms;
    const uint32_t latest_deferred_retry_ms =
        ConnectionConfig{}.disconnect_timeout_ms - retry_ms;
    CHECK(grace_ms ==
              std::max(nominal_last_retry_ms, latest_deferred_retry_ms) +
                  full_control_ms +
                  connection_policy::kCarrierSenseSackCoalesceMs,
          "wide responder grace must cover a CCA-deferred useful retry plus one full control margin");
    CHECK(static_cast<uint64_t>(proactive_repeats) * repeat_ms +
              2ULL * full_control_ms +
              connection_policy::kCarrierSenseSackCoalesceMs < retry_ms,
          "all proactive ACK copies must finish before the peer retry quiet boundary");

    // Queue callbacks deliberately do not feed the peer synchronously so each
    // physical loss/retry boundary remains explicit in this timing test.
    initiator.disconnect();
    CHECK(initiator.getState() == ConnectionState::DISCONNECTING &&
              initiator_tx.size() == 1 && initiator_expect_full.size() == 1 &&
              initiator_expect_full.front(),
          "initiator must queue one DISCONNECT and arm full-anchor ACK acquisition");
    auto initial_disconnect = v2::parseHeader(initiator_tx.front());
    CHECK(initial_disconnect.valid &&
              initial_disconnect.type == v2::FrameType::DISCONNECT &&
              initial_disconnect.seq == v2::DISCONNECT_SEQ &&
              initial_disconnect.src_hash == v2::hashCallsign("W1ABC") &&
              initial_disconnect.dst_hash == v2::hashCallsign("K2DEF"),
          "initial DISCONNECT must retain exact peer addressing and sentinel sequence");

    responder.onFrameReceived(initiator_tx.front());
    CHECK(responder.getState() == ConnectionState::CONNECTED &&
              ConnectionAdaptiveTestAccess::disconnectPending(responder) &&
              responder_tx.size() == 1 && responder_expect_full.size() == 1 &&
              responder_expect_full.front(),
          "responder must ACK immediately, arm duplicate full-anchor acquisition, and retain grace");
    auto initial_ack = v2::parseHeader(responder_tx.front());
    CHECK(initial_ack.valid && initial_ack.type == v2::FrameType::ACK &&
              initial_ack.seq == v2::DISCONNECT_SEQ &&
              initial_ack.src_hash == v2::hashCallsign("K2DEF") &&
              initial_ack.dst_hash == v2::hashCallsign("W1ABC"),
          "disconnect ACK must be addressed back to the initiating peer");

    // Lose the immediate ACK and both finite proactive copies. Advance the two
    // protocol clocks together so the responder's liveness at the retry boundary
    // is proven, rather than inferred from constants.
    uint32_t elapsed_ms = 0;
    for (int i = 0; i < proactive_repeats; ++i) {
        initiator.tick(repeat_ms);
        responder.tick(repeat_ms);
        elapsed_ms += repeat_ms;
        CHECK(initiator_tx.size() == 1 &&
                  responder_tx.size() == static_cast<size_t>(i + 2) &&
                  responder_expect_full.back() &&
                  ConnectionAdaptiveTestAccess::disconnectAckRepeatCount(responder) == i + 1,
              "each proactive ACK interval must emit exactly one full-anchor-aware repeat");
    }

    const uint32_t before_retry_ms = retry_ms - elapsed_ms;
    CHECK(before_retry_ms > 0,
          "test geometry must leave a positive interval before the first retry");
    initiator.tick(before_retry_ms - 1);
    responder.tick(before_retry_ms - 1);
    CHECK(initiator_tx.size() == 1 &&
              ConnectionAdaptiveTestAccess::disconnectPending(responder),
          "no DISCONNECT retry may fire one millisecond early");

    initiator.tick(1);
    responder.tick(1);
    CHECK(initiator_tx.size() == 2 &&
              initiator_expect_full.size() == 2 &&
              initiator_expect_full.back() &&
              ConnectionAdaptiveTestAccess::disconnectPending(responder) &&
              ConnectionAdaptiveTestAccess::disconnectPendingMs(responder) > 0,
          "first full-anchor-aware retry must arrive while responder recovery grace is still open");
    CHECK(ConnectionAdaptiveTestAccess::disconnectAckRepeatCount(responder) ==
              proactive_repeats,
          "responder must be silent after its finite proactive ACK budget");

    const size_t before_reactive_ack = responder_tx.size();
    responder.onFrameReceived(initiator_tx.back());
    CHECK(responder_tx.size() == before_reactive_ack + 1 &&
              responder_expect_full.size() == responder_tx.size() &&
              responder_expect_full.back() &&
              ConnectionAdaptiveTestAccess::disconnectPendingMs(responder) == grace_ms,
          "duplicate DISCONNECT must trigger a full-anchor-aware reactive ACK and reset grace");
    auto reactive_ack = v2::parseHeader(responder_tx.back());
    CHECK(reactive_ack.valid && reactive_ack.type == v2::FrameType::ACK &&
              reactive_ack.seq == v2::DISCONNECT_SEQ &&
              reactive_ack.dst_hash == v2::hashCallsign("W1ABC"),
          "reactive recovery ACK must preserve disconnect identity and destination");

    initiator.onFrameReceived(responder_tx.back());
    CHECK(initiator.getState() == ConnectionState::DISCONNECTED &&
              initiator_disconnected == 1,
          "the first surviving reactive ACK must close the initiator exactly once");

    responder.tick(grace_ms - 1);
    CHECK(responder.getState() == ConnectionState::CONNECTED &&
              ConnectionAdaptiveTestAccess::disconnectPending(responder),
          "responder must retain the reset grace until its exact final millisecond");
    responder.tick(1);
    CHECK(responder.getState() == ConnectionState::DISCONNECTED &&
              responder_disconnected == 1,
          "responder must close exactly once when the reset grace expires");

    initiator.tick(retry_ms * 2);
    responder.tick(grace_ms);
    CHECK(initiator_tx.size() == 2 && initiator_disconnected == 1 &&
              responder_disconnected == 1,
          "closed peers must not emit another retry or duplicate callbacks");
}

void test_disconnect_timing_scope_and_timeout_budget() {
    Connection wide;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        wide, "W1ABC", "K2DEF", /*initiator=*/true);
    std::vector<Bytes> wide_tx;
    wide.setTransmitCallback(
        [&](const Bytes& frame) { wide_tx.push_back(frame); });

    const uint32_t wide_retry_ms =
        ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(wide);
    CHECK(ConnectionAdaptiveTestAccess::disconnectUsefulRetryCount(wide) == 2,
          "30-second wide timeout must admit exactly two complete 8-second retry transactions");
    wide.disconnect();
    wide.tick(wide_retry_ms);
    wide.tick(wide_retry_ms);
    CHECK(wide_tx.size() == 3 &&
              ConnectionAdaptiveTestAccess::disconnectRetryCount(wide) == 2,
          "wide teardown must emit the initial request plus two budget-valid retries");

    wide.tick(wide_retry_ms);
    CHECK(wide_tx.size() == 3 &&
              ConnectionAdaptiveTestAccess::disconnectTimeoutRemainingMs(wide) == 6000,
          "24-second retry must be suppressed because only six seconds remain");
    wide.tick(5999);
    CHECK(wide.getState() == ConnectionState::DISCONNECTING,
          "hard timeout must retain its exact final millisecond after late-retry suppression");
    wide.tick(1);
    CHECK(wide.getState() == ConnectionState::DISCONNECTED && wide_tx.size() == 3,
          "timeout tie must close without keying an under-budget retry");

    Connection narrow;
    ConnectionAdaptiveTestAccess::makeConnectedNarrowOFDM(narrow);
    // BUG-DISCONNECT-TIMING-NON-OFDM: outside wideband OFDM the teardown ran on fixed 5 s / 5 s / 2 s
    // whatever the control frame's airtime (MC-DPSK 2.3-4.9 s, narrowband behind a 2.2 s anchor): a
    // retry keyed over the peer's ACK. The physical invariants, on narrowband and MC-DPSK alike.
    auto checkTeardownTiming = [](const Connection& c, const char* name) {
        const uint32_t keydown = ConnectionAdaptiveTestAccess::disconnectControlKeydownMs(c);
        const uint32_t retry = ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(c);
        const uint32_t grace = ConnectionAdaptiveTestAccess::disconnectResponderGraceMs(c);
        const uint32_t repeat = ConnectionAdaptiveTestAccess::disconnectAckRetransmitMs(c);
        CHECK(retry >= 2 * keydown, std::string(name) +
                                        ": a DISCONNECT retry must wait out the request and its ACK");
        CHECK(grace >= retry + keydown,
              std::string(name) + ": the grace must stay up for the initiator's retries");
        CHECK(repeat >= keydown,
              std::string(name) + ": an ACK copy must not queue behind a still-airing ACK");
        CHECK(ConnectionAdaptiveTestAccess::disconnectUsefulRetryCount(c) >= 2,
              std::string(name) + ": the close must keep at least two complete retries");
    };
    checkTeardownTiming(narrow, "narrow OFDM");
    Connection mcdpsk_teardown;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(mcdpsk_teardown);
    checkTeardownTiming(mcdpsk_teardown, "MC-DPSK");

}

void test_disconnect_retries_and_ack_copies_obey_half_duplex_gates() {
    Connection initiator;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        initiator, "W1ABC", "K2DEF", /*initiator=*/true);
    bool initiator_busy = true;
    initiator.setChannelBusyQuery([&] { return initiator_busy; });
    std::vector<Bytes> initiator_tx;
    initiator.setTransmitCallback(
        [&](const Bytes& frame) { initiator_tx.push_back(frame); });
    const uint32_t retry_ms =
        ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(initiator);
    initiator.disconnect();
    initiator.tick(retry_ms);
    CHECK(initiator_tx.size() == 1 &&
              ConnectionAdaptiveTestAccess::disconnectRetryCount(initiator) == 0,
          "busy channel must hold a due DISCONNECT retry without spending its budget");
    initiator.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(initiator_tx.size() == 1 &&
              ConnectionAdaptiveTestAccess::disconnectRetryCount(initiator) == 0,
          "repeated busy polls must remain disconnect-retry-budget neutral");
    initiator_busy = false;
    initiator.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(initiator_tx.size() == 2 &&
              ConnectionAdaptiveTestAccess::disconnectRetryCount(initiator) == 1,
          "DISCONNECT retry must key promptly once carrier sense clears");

    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);
    bool responder_busy = true;
    responder.setChannelBusyQuery([&] { return responder_busy; });
    std::vector<Bytes> responder_tx;
    responder.setTransmitCallback(
        [&](const Bytes& frame) { responder_tx.push_back(frame); });
    const auto request =
        v2::ControlFrame::makeDisconnect("W1ABC", "K2DEF").serialize();
    responder.onFrameReceived(request);
    const uint32_t repeat_ms =
        ConnectionAdaptiveTestAccess::disconnectAckRetransmitMs(responder);
    responder.tick(repeat_ms);
    CHECK(responder_tx.size() == 1 &&
              ConnectionAdaptiveTestAccess::disconnectAckRepeatCount(responder) == 0,
          "busy channel must hold a proactive disconnect ACK without spending its budget");
    responder_busy = false;
    responder.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(responder_tx.size() == 2 &&
              ConnectionAdaptiveTestAccess::disconnectAckRepeatCount(responder) == 1,
          "proactive disconnect ACK must key promptly once carrier sense clears");

    Connection late;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        late, "K2DEF", "W1ABC", /*initiator=*/false);
    bool late_busy = true;
    late.setChannelBusyQuery([&] { return late_busy; });
    std::vector<Bytes> late_tx;
    late.setTransmitCallback(
        [&](const Bytes& frame) { late_tx.push_back(frame); });
    late.onFrameReceived(request);
    const uint32_t late_boundary_ms =
        ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(late) -
        2 * ConnectionAdaptiveTestAccess::disconnectControlKeydownMs(late) -
        connection_policy::kCarrierSenseSackCoalesceMs;
    late.tick(late_boundary_ms);
    CHECK(late_tx.size() == 1 &&
              ConnectionAdaptiveTestAccess::disconnectAckRepeatCount(late) ==
                  ConnectionAdaptiveTestAccess::disconnectAckMaxProactiveRepeats(late),
          "a delayed proactive ACK that would finish on the retry boundary must be skipped");
}

void test_disconnect_grace_is_egress_exclusive_and_crossed_close_is_reactive() {
    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);
    std::vector<Bytes> responder_tx;
    responder.setTransmitCallback(
        [&](const Bytes& frame) { responder_tx.push_back(frame); });
    responder.requestModeChange(Modulation::QPSK, CodeRate::R1_2, 20.0f,
                                v2::ModeChangeReason::CHANNEL_DEGRADED);
    const auto request =
        v2::ControlFrame::makeDisconnect("W1ABC", "K2DEF").serialize();
    responder.onFrameReceived(request);
    responder.tick(ConnectionAdaptiveTestAccess::modeChangeRetryMs(responder));
    size_t mode_change_frames = 0;
    for (const auto& frame : responder_tx) {
        const auto header = v2::parseHeader(frame);
        if (header.valid && header.type == v2::FrameType::MODE_CHANGE) {
            ++mode_change_frames;
        }
    }
    CHECK(mode_change_frames == 1,
          "responder grace must suppress ordinary MODE_CHANGE retries and all non-close egress");

    Connection a;
    Connection b;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        a, "W1ABC", "K2DEF", /*initiator=*/true);
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        b, "K2DEF", "W1ABC", /*initiator=*/false);
    std::vector<Bytes> a_tx;
    std::vector<Bytes> b_tx;
    a.setTransmitCallback([&](const Bytes& frame) { a_tx.push_back(frame); });
    b.setTransmitCallback([&](const Bytes& frame) { b_tx.push_back(frame); });
    a.disconnect();
    b.disconnect();
    a.onFrameReceived(b_tx.front());
    b.onFrameReceived(a_tx.front());
    CHECK(a_tx.size() == 2 && b_tx.size() == 2,
          "crossed close must emit one immediate ACK from each peer");
    a.tick(ConnectionAdaptiveTestAccess::disconnectAckRetransmitMs(a));
    b.tick(ConnectionAdaptiveTestAccess::disconnectAckRetransmitMs(b));
    CHECK(a_tx.size() == 2 && b_tx.size() == 2,
          "crossed close must not start symmetric proactive ACK trains");
    a.onFrameReceived(b_tx.back());
    b.onFrameReceived(a_tx.back());
    CHECK(a.getState() == ConnectionState::DISCONNECTED &&
              b.getState() == ConnectionState::DISCONNECTED,
          "crossed close must converge when either immediate ACK survives");
}

// BUG-LOCAL-CLOSE-DROPS-HELD-ACK: a local close tells the frontend before the teardown edge (which
// discards a held tone ACK) and before the DISCONNECT goes to the transmitter, so an ACK the frontend
// still holds for the peer's data keys first. Only this station's own close fires it.
void test_local_close_fires_before_teardown_and_disconnect() {
    Connection initiator;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        initiator, "W1ABC", "K2DEF", /*initiator=*/true);
    std::vector<std::string> order;
    initiator.setTransmitCallback([&](const Bytes&) { order.push_back("frame"); });
    initiator.setDisconnectTeardownCallback(
        [&](bool active) { order.push_back(active ? "teardown+" : "teardown-"); });
    initiator.setLocalCloseCallback([&]() { order.push_back("local_close"); });
    order.clear();  // registration publishes the current teardown level
    initiator.disconnect();
    CHECK(order.size() >= 3 && order[0] == "local_close" && order[1] == "teardown+" &&
              order[2] == "frame" &&
              std::count(order.begin(), order.end(), std::string("local_close")) == 1,
          "a local close fires once, before the teardown edge and the DISCONNECT");

    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);
    int local_closes = 0;
    responder.setTransmitCallback([](const Bytes&) {});
    responder.setLocalCloseCallback([&]() { ++local_closes; });
    responder.onFrameReceived(v2::ControlFrame::makeDisconnect("W1ABC", "K2DEF").serialize());
    CHECK(responder.isDisconnectTeardownActive() && local_closes == 0,
          "the peer's close never fires the local-close callback");
}

void test_disconnect_teardown_phase_quarantines_rx_and_all_non_close_egress() {
    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);

    std::vector<Bytes> tx_frames;
    std::vector<bool> teardown_edges;
    int tone_acks = 0;
    responder.setTransmitCallback(
        [&](const Bytes& frame) { tx_frames.push_back(frame); });
    responder.setTransmitToneBurstAckCallback(
        [&](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&,
            bool) { ++tone_acks; });
    responder.setDisconnectTeardownCallback(
        [&](bool active) { teardown_edges.push_back(active); });

    const auto request =
        v2::ControlFrame::makeDisconnect("W1ABC", "K2DEF").serialize();
    responder.onFrameReceived(request);
    CHECK(responder.getState() == ConnectionState::CONNECTED &&
              responder.isDisconnectTeardownActive() &&
              teardown_edges.size() == 2 && !teardown_edges.front() &&
              teardown_edges.back() && tx_frames.size() == 1,
          "responder close grace must publish one explicit active teardown edge");

    const auto stale_mode_change = v2::ControlFrame::makeModeChange(
        "W1ABC", "K2DEF", 77, Modulation::QPSK, CodeRate::R1_2,
        20.0f, 0.3f, v2::ModeChangeReason::CHANNEL_DEGRADED);
    responder.onFrameReceived(stale_mode_change.serialize());
    CHECK(responder.getDataCodeRate() == CodeRate::R2_3 &&
              tx_frames.size() == 1,
          "stale MODE_CHANGE must neither apply nor ACK during teardown");

    auto stale_data = v2::makeFixedDataFrame(
        "W1ABC", "K2DEF", 0, Bytes{0x42}, CodeRate::R2_3);
    stale_data.flags |= v2::Flags::FINAL;
    responder.onFrameReceived(stale_data.serialize(),
                              /*physical_turn_complete=*/true);
    responder.onBurstGroupReceived(
        /*group_seq=*/0, {stale_data.serialize()}, /*all_ok=*/true,
        /*quality=*/1.0f, /*frame_mask=*/0x1,
        /*group_size=*/1, /*geometry_proven=*/true);
    CHECK(tone_acks == 0 && tx_frames.size() == 1,
          "classic and grouped DATA must not manufacture an ACK during teardown");

    const auto turnover =
        v2::ControlFrame::makeTurnover("K2DEF", "W1ABC").serialize();
    ConnectionAdaptiveTestAccess::transmitFrame(responder, turnover);
    ConnectionAdaptiveTestAccess::transmitFrameBatch(responder, {turnover});
    CHECK(tx_frames.size() == 1,
          "direct and batched protocol egress must be close-only during teardown");
    CHECK(!responder.sendMessage("must not queue") &&
              !responder.isReadyToSend(),
          "application DATA submission must fail closed during responder grace");

    ultra::waveform::tone_burst_ack::ToneBurstAckDetection stale_tone{};
    CHECK(!responder.onToneBurstAck(stale_tone),
          "stale tone ACK must not mutate the sender while teardown is active");

    responder.onFrameReceived(request);
    CHECK(tx_frames.size() == 2 && teardown_edges.size() == 2,
          "duplicate DISCONNECT must remain the sole reactive egress without re-publishing the phase");

    responder.tick(
        ConnectionAdaptiveTestAccess::disconnectResponderGraceMs(responder));
    CHECK(responder.getState() == ConnectionState::DISCONNECTED &&
              !responder.isDisconnectTeardownActive() &&
              teardown_edges.size() == 3 && !teardown_edges.back(),
          "grace completion must clear control-only teardown exactly once");

    Connection aborting_responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        aborting_responder, "K2DEF", "W1ABC", /*initiator=*/false);
    std::vector<bool> abort_edges;
    aborting_responder.setTransmitCallback([](const Bytes&) {});
    aborting_responder.setDisconnectTeardownCallback(
        [&](bool active) { abort_edges.push_back(active); });
    aborting_responder.onFrameReceived(request);
    aborting_responder.abortTxNow();
    CHECK(aborting_responder.getState() == ConnectionState::DISCONNECTED &&
              !aborting_responder.isDisconnectTeardownActive() &&
              abort_edges.size() == 3 && !abort_edges.back(),
          "TX abort during responder grace must finish the accepted peer close, not resurrect CONNECTED");
}

void test_disconnect_responder_grace_covers_long_cca_deferred_retry() {
    Connection initiator;
    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        initiator, "W1ABC", "K2DEF", /*initiator=*/true);
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);

    bool busy = true;
    initiator.setChannelBusyQuery([&] { return busy; });
    std::vector<Bytes> initiator_tx;
    std::vector<Bytes> responder_tx;
    initiator.setTransmitCallback(
        [&](const Bytes& frame) { initiator_tx.push_back(frame); });
    responder.setTransmitCallback(
        [&](const Bytes& frame) { responder_tx.push_back(frame); });

    const uint32_t retry_ms =
        ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(initiator);
    const uint32_t grace_ms =
        ConnectionAdaptiveTestAccess::disconnectResponderGraceMs(responder);
    const uint32_t nominal_grace_ms =
        ConnectionAdaptiveTestAccess::disconnectUsefulRetryCount(initiator) * retry_ms +
        ConnectionAdaptiveTestAccess::disconnectControlKeydownMs(responder) +
        connection_policy::kCarrierSenseSackCoalesceMs;
    CHECK(grace_ms > nominal_grace_ms,
          "wide grace must include the legal CCA deferral beyond nominal retry slots");

    initiator.disconnect();
    responder.onFrameReceived(initiator_tx.front());
    CHECK(responder.isDisconnectTeardownActive(),
          "responder must enter close grace after the initial request");

    initiator.tick(retry_ms);
    responder.tick(retry_ms);
    const uint32_t long_busy_hold_ms = 13000;
    initiator.tick(long_busy_hold_ms);
    responder.tick(long_busy_hold_ms);
    CHECK(initiator_tx.size() == 1 &&
              responder.getState() == ConnectionState::CONNECTED,
          "a 13-second CCA hold must spend neither retry budget nor responder liveness");

    busy = false;
    initiator.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    responder.tick(connection_policy::kCarrierSenseSackCoalesceMs);
    CHECK(initiator_tx.size() == 2 && responder.isDisconnectTeardownActive(),
          "the still-budget-valid deferred retry must launch while responder grace remains open");

    responder.onFrameReceived(initiator_tx.back());
    CHECK(responder_tx.size() >= 2,
          "late CCA-deferred DISCONNECT must receive a reactive ACK");
    initiator.onFrameReceived(responder_tx.back());
    CHECK(initiator.getState() == ConnectionState::DISCONNECTED,
          "late reactive ACK must still complete the initiator close");
}

void test_disconnect_supports_synchronous_host_loopback() {
    Connection initiator;
    Connection responder;
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        initiator, "W1ABC", "K2DEF", /*initiator=*/true);
    ConnectionAdaptiveTestAccess::makeConnectedEndpoint(
        responder, "K2DEF", "W1ABC", /*initiator=*/false);

    initiator.setTransmitCallback(
        [&](const Bytes& frame) { responder.onFrameReceived(frame); });
    responder.setTransmitCallback(
        [&](const Bytes& frame) { initiator.onFrameReceived(frame); });

    initiator.disconnect();
    CHECK(initiator.getState() == ConnectionState::DISCONNECTED &&
              !initiator.isDisconnectTeardownActive() &&
              responder.isDisconnectTeardownActive(),
          "a synchronous transport must see DISCONNECTING before returning the sentinel ACK");
}

void test_responder_handshake_timer_does_not_false_confirm() {
    Connection c;
    int confirmed_callbacks = 0;
    c.setHandshakeConfirmedCallback([&]() {
        ++confirmed_callbacks;
    });
    ConnectionAdaptiveTestAccess::makeResponderWithCachedConnectAck(c);
    ConnectionAdaptiveTestAccess::setResponderHandshakeWait(c, 1);

    c.tick(1);

    CHECK(!ConnectionAdaptiveTestAccess::handshakeConfirmed(c),
          "responder timer alone must not confirm a half-connected handshake");
    CHECK(confirmed_callbacks == 0,
          "responder timer must not switch TX to connected waveform without an initiator frame");
}

// §RETX-PACING round accounting (docs/RETX_PACING_DESIGN_2026_07_03.md §1.1/§2.3): the
// g42-PROTECTIVE property holds: ANY progress resets the zero-round streak, and a
// duplicate/stale ack (progress −1) is never a round.
void test_zero_progress_round_counter_g42_protective() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.40f, Modulation::QPSK);
    TempPayloadFile payload("retx_pacing_rounds", 4096);
    CHECK(payload.dir.valid() && !payload.path.empty(),
          "temp payload file should be created");
    ConnectionAdaptiveTestAccess::startFile(c, payload.path);
    ConnectionAdaptiveTestAccess::fillArqWindow(c, 4);

    // Two consecutive zero-progress rounds accumulate (scope: CONNECTED wideband OFDM,
    // file SENDING, in-flight bytes — all true here).
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 0, "toneburst-ack");
    CHECK(ConnectionAdaptiveTestAccess::zeroProgressRounds(c) == 0,
          "an empty ACK is the peer answering: not a silent round");
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 0, "rto");
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 0, "rto");
    CHECK(ConnectionAdaptiveTestAccess::zeroProgressRounds(c) == 2,
          "two silent (timeout) rounds should accumulate");
    CHECK(c.getDataCodeRate() == CodeRate::R2_3,
          "silent rounds alone must not move the data rate");

    // g42-protective (§2.3): a round in which ANY frame progressed resets the streak —
    // a lone straggler retrying amid deliveries can never accumulate rounds.
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 0, "rto");
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 1, "toneburst-ack");
    CHECK(ConnectionAdaptiveTestAccess::zeroProgressRounds(c) == 0,
          "any delivered/SACKed frame must reset the zero-round streak");

    // §1.1 dedup: progress −1 (duplicate/stale ack — no fresh ack processed) is NOT a round.
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, 0, "rto");
    ConnectionAdaptiveTestAccess::noteRoundOutcome(c, -1, "toneburst-ack");
    CHECK(ConnectionAdaptiveTestAccess::zeroProgressRounds(c) == 1,
          "a duplicate/stale ack (progress -1) must not create or reset a round");
}

// ─────────── DESC-SWITCH (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md Phase 1) ───────────

int countModeChangeFrames(const std::vector<Bytes>& frames) {
    int n = 0;
    for (const auto& f : frames) {
        auto hdr = v2::parseHeader(f);
        if (hdr.valid && hdr.type == v2::FrameType::MODE_CHANGE) ++n;
    }
    return n;
}

// Knob-ON sender commit: a clean-boundary ladder move commits LOCALLY — mode applied
// immediately (ARQ included), NO mode_change_pending_, NO MODE_CHANGE frame on the
// wire, the switch one-shot armed for the next burst group (warm on wideband), and no epoch bump
// (an EMPTY window has nothing to abort — the descriptor + EPOCH_REBASE flag suffice).
void test_descriptor_switch_commits_locally_at_clean_boundary() {
    Connection c;

    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });
    std::vector<bool> burst_full_anchor;
    std::vector<size_t> burst_sizes;
    std::vector<uint8_t> burst_reasons;
    c.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t /*seq*/,
                                   uint8_t anchor_reason) {
        burst_sizes.push_back(frames.size());
        // Any non-None reason means "this burst carries a full anchor".
        burst_full_anchor.push_back(anchor_reason != Connection::kAnchorReasonNone);
        burst_reasons.push_back(anchor_reason);
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QAM16);
    TempPayloadFile payload("desc_switch_on", 60 * 1024);
    CHECK(payload.dir.valid() && !payload.path.empty(),
          "temp payload file should be created");
    ConnectionAdaptiveTestAccess::startFile(c, payload.path);
    const uint8_t epoch_before = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);

    // QAM16 NACK at a clean boundary -> demote decision -> descriptor commit.
    ConnectionAdaptiveTestAccess::obeyRateCommand(c, Modulation::QPSK, CodeRate::R3_4);

    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(c),
          "commit must not arm the MODE_CHANGE stop-and-wait (no TX freeze)");
    CHECK(c.getDataModulation() == Modulation::QPSK &&
              c.getDataCodeRate() == CodeRate::R3_4,
          "commit applies the new mode immediately (sender-local)");
    CHECK(ConnectionAdaptiveTestAccess::arqCodeRate(c) == CodeRate::R3_4,
          "commit must reconfigure the ARQ to the new rate");
    CHECK(countModeChangeFrames(tx_frames) == 0,
          "knob-on: NO MODE_CHANGE control frame may go on the wire");
    CHECK(c.getStats().descriptor_mode_switches == 1,
          "commit must count in descriptor_mode_switches");
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) == epoch_before,
          "clean-boundary commit: EMPTY window -> no ARQ abort -> no epoch bump");
    // The commit arms the switch one-shot, but a WIDEBAND switch burst carries no chirp:
    // the receiver finds its descriptor by frame structure, the same control-profile
    // template on every rung (rateSwitchCarriesAnchor; only a 500 Hz switch to a low rung
    // anchors). The chirp-mode rule "every commit anchors" (F163) died with that mode.
    CHECK(ConnectionAdaptiveTestAccess::descSwitchFullAnchorArmed(c) ||
              !burst_sizes.empty(),
          "the DESC-SWITCH commit must arm its one-shot for the next burst");
    for (size_t i = 0; i < burst_full_anchor.size(); ++i) {
        CHECK(!(burst_sizes[i] >= 2 && burst_full_anchor[i]),
              "a wideband DESC-SWITCH burst must go warm, without a chirp anchor");
        CHECK(burst_reasons[i] == Connection::kAnchorReasonNone,
              "a wideband DESC-SWITCH burst carries no anchor reason");
    }
}

// Sender-initiated stuck/collapse escapes are triggered by ACK silence.  Silence
// cannot prove the receiver decoded a new descriptor, so even with descriptor +
// move-epoch enabled they must hold the old local geometry and use synchronized
// MODE_CHANGE. Receiver-commanded demotes remain the separately-tested sanctioned
// mid-window descriptor path because the command itself proves reverse control.
void test_silent_escape_never_unilaterally_descriptor_switches() {
    auto run = [](Modulation mod) {
        Connection c;

        std::vector<Bytes> tx_frames;
        c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R2_3, 20.0f, 0.30f, mod);

        ConnectionAdaptiveTestAccess::executeEscapeDrop(c, "unit-test ACK silence");

        CHECK(ConnectionAdaptiveTestAccess::modeChangePending(c),
              "a silent escape must arm synchronized MODE_CHANGE");
        CHECK(c.getDataModulation() == mod && c.getDataCodeRate() == CodeRate::R2_3,
              "a silent escape must hold the old local geometry until peer ACK");
        CHECK(countModeChangeFrames(tx_frames) == 1,
              "a silent escape must put exactly one MODE_CHANGE request on the wire");
        CHECK(c.getStats().descriptor_mode_switches == 0,
              "a silent escape must never count a unilateral descriptor commit");
        CHECK(ConnectionAdaptiveTestAccess::consecutiveEscapeDrops(c) == 1,
              "the collapse-episode counter must still record the escape");
    };

    run(Modulation::QPSK);
    run(Modulation::QAM16);
}

// Knob-ON receiver adopt: a mode-hop descriptor notification runs the RX-relevant
// subset of applyDataMode (mode + CW + ARQ reconfig + GUI notify) and must NOT send
// any ACK (no MODE_CHANGE ACK machinery); a re-announced descriptor is idempotent,
// and a receiver with its OWN data in flight skips the adopt (ISS asymmetry guard).
void test_descriptor_adopt_reconfigures_receiver_without_ack() {
    Connection c;

    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });
    int notify_count = 0;
    Modulation notified_mod = Modulation::AUTO;
    CodeRate notified_rate = CodeRate::AUTO;
    c.setDataModeChangedCallback([&](Modulation mod, CodeRate rate, int /*cw*/,
                                     float /*snr*/, float /*fading*/, int /*carriers*/,
                                     int /*sps*/, bool /*wire*/) {
        ++notify_count;
        notified_mod = mod;
        notified_rate = rate;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    c.onDescriptorModeChange(Modulation::QAM16, CodeRate::R2_3, 8);

    CHECK(c.getDataModulation() == Modulation::QAM16 &&
              c.getDataCodeRate() == CodeRate::R2_3,
          "adopt must apply the descriptor's announced mode at the protocol layer");
    CHECK(ConnectionAdaptiveTestAccess::dataFrameCWCount(c) == 8,
          "adopt must apply the descriptor's announced CW count");
    CHECK(tx_frames.empty(),
          "adopt must transmit NOTHING (no MODE_CHANGE ACK machinery)");
    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(c),
          "adopt must not arm any pending mode-change state");
    CHECK(c.getStats().descriptor_mode_switches == 1, "adopt must count once");
    CHECK(notify_count == 1 && notified_mod == Modulation::QAM16 &&
              notified_rate == CodeRate::R2_3,
          "adopt must fire the data-mode-changed notify (GUI/modem follow-through)");

    // Idempotent: the resend's re-announced descriptor must be a no-op.
    c.onDescriptorModeChange(Modulation::QAM16, CodeRate::R2_3, 8);
    CHECK(c.getStats().descriptor_mode_switches == 1,
          "re-announced descriptor must not double-adopt");
    CHECK(notify_count == 1, "re-announced descriptor must not re-notify");

    // ISS asymmetry guard: with our OWN data in flight the adopt is skipped.
    ConnectionAdaptiveTestAccess::fillArqWindow(c, 1);
    c.onDescriptorModeChange(Modulation::QPSK, CodeRate::R3_4, 8);
    CHECK(c.getDataModulation() == Modulation::QAM16 &&
              c.getDataCodeRate() == CodeRate::R2_3,
          "adopt with local DATA in flight must be skipped (per-direction rungs)");
    CHECK(c.getStats().descriptor_mode_switches == 1,
          "skipped adopt must not count");
}

// ─────────── RX-RATE-CMD (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md Phase 2) ───────────

using ultra::waveform::tone_burst_ack::AckType;
using ultra::waveform::tone_burst_ack::ToneBurstAckDetection;
using ultra::waveform::tone_burst_ack::ToneBurstAckPayload;
using ultra::waveform::tone_burst_ack::kDriveAdvisoryReserved;
using ultra::waveform::tone_burst_ack::kRungCmdDownHard;
using ultra::waveform::tone_burst_ack::kRungCmdNone;

void test_stale_epoch_tone_ack_has_no_connection_side_effects() {
    Connection c;

    std::vector<Bytes> transmitted;
    int drive_advisories = 0;
    c.setTransmitCallback(
        [&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setDriveAdvisoryCallback(
        [&](uint8_t, uint8_t) { ++drive_advisories; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              c, Bytes{0x10}, v2::Flags::FINAL),
          "old-era DATA should enter the sender");
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) == 0,
          "fixture should begin in move epoch zero");
    ConnectionAdaptiveTestAccess::abortArqPendingTx(c);
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) == 1,
          "aborting live DATA must advance the move epoch");
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              c, Bytes{0x20}, v2::Flags::FINAL),
          "new-era DATA should enter the sender");
    CHECK(transmitted.size() == 2,
          "fixture should have emitted exactly the old- and new-era DATA frames");

    const size_t bytes_before = ConnectionAdaptiveTestAccess::arqInFlightBytes(c);
    const int acks_before = c.getStats().arq.acks_received;
    const std::string action_before = c.lastAdaptiveAction();

    ToneBurstAckDetection stale;
    stale.payload.group_seq = 1;  // valid support for the new seq, wrong era only
    stale.payload.frame_mask = 0;
    stale.payload.rate_hint = 7;
    stale.payload.type = AckType::Ack;
    stale.payload.move_epoch = 0;
    stale.payload.rung_cmd = kRungCmdNone;
    stale.payload.drive_advisory =
        ultra::waveform::tone_burst_ack::kDriveAdvisoryUp;
    CHECK(!c.onToneBurstAck(stale),
          "old-era tone ACK must be rejected by Connection");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == bytes_before,
          "stale-era ACK must not retire new-era bytes");
    CHECK(c.getStats().arq.acks_received == acks_before &&
              c.getStats().arq.stale_epoch_acks_ignored == 1,
          "stale-era ACK should only increment its rejection diagnostic");
    CHECK(drive_advisories == 0 && c.lastAdaptiveAction() == action_before,
          "stale-era ACK must not steer ALC or rate feedback");
    CHECK(transmitted.size() == 2,
          "stale-era ACK must not trigger a refill or retransmission");

    stale.payload.move_epoch = 1;
    CHECK(c.onToneBurstAck(stale),
          "same ACK in the current era should be accepted");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "current-era ACK should retire the live DATA frame");
    CHECK(drive_advisories == 1,
          "accepted ACK should still deliver its ALC advisory");
}

// BUG-TONEACK-EPOCH-UNPROTECTED: a file cancel ends a TRANSFER, not the connection. It restarts the
// ARQ's sequence numbers at 0 for whatever is sent next - DIFFERENT content under seqs the cancelled
// transfer already used, the seq <-> payload remap the move epoch exists for - and it used to reset
// the epoch to 0 as well (SelectiveRepeatARQ::reset). Era 0 is not new: a late ACK of the cancelled
// transfer whose echo is 0 passed the era gate and could retire the next transfer's seq 0. The cancel
// now starts a new era (never era 0 again, never the cancelled transfer's).
void test_file_cancel_keeps_the_move_epoch() {
    Connection c;
    std::vector<Bytes> standalone;
    std::vector<std::vector<Bytes>> bursts;
    c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) { bursts.push_back(frames); });
    c.setTransmitToneBurstAckCallback([](const ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    // Era 1 before the file, so "reset to 0" and "kept" are told apart.
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes{0x10}, v2::Flags::FINAL),
          "cancel fixture: era-0 DATA enters the sender");
    ConnectionAdaptiveTestAccess::abortArqPendingTx(c);
    const uint8_t file_era = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    CHECK(file_era == 1, "cancel fixture: the abort starts era 1");

    TempPayloadFile payload("file_cancel_epoch", 4096);
    CHECK(payload.dir.valid() && !payload.path.empty(), "cancel fixture: file created");
    CHECK(c.sendFile(payload.path) && !bursts.empty(),
          "cancel fixture: the file's first group goes on the air");
    c.cancelFileTransfer();
    const uint8_t after_cancel = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    CHECK(after_cancel != 0 && after_cancel != file_era,
          "a file cancel starts a new move epoch: never era 0 again, never the cancelled file's");

    // The next DATA restarts at seq 0, in the new era.
    const size_t before = standalone.size();
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes{0x20}, v2::Flags::FINAL) &&
              standalone.size() == before + 1,
          "DATA after the cancel enters the sender");
    const auto next = v2::DataFrame::deserialize(standalone.back());
    CHECK(next && v2::epochFromFlags(next->flags) == after_cancel,
          "the first frame after the cancel carries the new era");
    if (!next) return;

    ToneBurstAckDetection late;
    late.payload.group_seq = static_cast<uint8_t>(next->seq & 0x3F);
    late.payload.frame_mask = 0;
    late.payload.rate_hint = 7;
    late.payload.type = AckType::Ack;
    late.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    for (const uint8_t stale_era : {file_era, static_cast<uint8_t>(0)}) {
        late.payload.move_epoch = stale_era;
        CHECK(!c.onToneBurstAck(late),
              "a late ACK of an era before the cancel must not retire the next transfer's seq");
    }
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) > 0,
          "the post-cancel DATA is still in flight after the stale ACKs");
    late.payload.move_epoch = after_cancel;
    CHECK(c.onToneBurstAck(late), "the new era's ACK is accepted");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "the new era's ACK retires the post-cancel DATA");
}

void test_latent_rate_consumes_exact_group_geometry_and_resets_per_qso() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    c.noteBurstChannelMeasured();

    const uint8_t rung = coherentRungIndexFor(Modulation::QPSK, CodeRate::R2_3);
    // Seeded exactly like production (latentSeedXForRung), so the check is about the 6/8
    // geometry.
    LatentRateController exact_reference;
    exact_reference.seedPrior(latentSeedXForRung(rung), 3.0f);
    exact_reference.observe(rung, /*k=*/6, /*M=*/8);
    exact_reference.relax(0.35f);
    LatentRateController old_rounded_reference;
    old_rounded_reference.seedPrior(latentSeedXForRung(rung), 3.0f);
    old_rounded_reference.observe(rung, /*k=*/4, /*M=*/5);
    old_rounded_reference.relax(0.35f);

    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        c, /*all_ok=*/false, /*quality=*/0.75f, /*full_crater=*/false,
        /*delivered_fraction=*/0.75f, /*delivered_frames=*/6, /*group_size=*/8);
    const float production_mean =
        ConnectionAdaptiveTestAccess::latentPosteriorMean(c);
    CHECK(ConnectionAdaptiveTestAccess::latentObservations(c) == 1 &&
              ConnectionAdaptiveTestAccess::latentDecisions(c) == 1,
          "one 6/8 verdict should produce one latent observation and decision");
    CHECK(std::fabs(production_mean - exact_reference.posteriorMean()) < 1e-4f,
          "Connection must feed the estimator the descriptor's exact 6/8 geometry");
    CHECK(std::fabs(production_mean - old_rounded_reference.posteriorMean()) > 1e-3f,
          "exact 6/8 evidence must not collapse back to the old rounded 4/5 proxy");
    CHECK(ConnectionAdaptiveTestAccess::latentHasPrior(c) &&
              ConnectionAdaptiveTestAccess::latentVerdictClockValid(c),
          "a real verdict should arm the QSO-scoped latent state and cadence clock");

    // The physical startup cap is QPSK R1/2, but the automatic connect selector may
    // have picked a much stronger rung.  A clean safety probe must update that original
    // prior; seeding from the capped rung would manufacture a long slow-start.
    Connection capped;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        capped, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    capped.noteBurstChannelMeasured();
    const uint8_t automatic_rung =
        coherentRungIndexFor(Modulation::QPSK, CodeRate::R3_4);
    ConnectionAdaptiveTestAccess::setLatentBootstrapRung(capped, automatic_rung);
    LatentRateController bootstrap_reference;
    bootstrap_reference.seedPrior(latentSeedXForRung(automatic_rung), 3.0f);  // production seed
    bootstrap_reference.observe(
        coherentRungIndexFor(Modulation::QPSK, CodeRate::R1_2), 5, 5);
    bootstrap_reference.relax(0.35f);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        capped, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(std::fabs(ConnectionAdaptiveTestAccess::latentPosteriorMean(capped) -
                    bootstrap_reference.posteriorMean()) < 1e-4f,
          "capped first group must update the pre-cap automatic selector prior");
    CHECK(ConnectionAdaptiveTestAccess::latentBootstrapRung(capped) == kRungIdxNone,
          "the pre-cap bootstrap must be consumed exactly once");

    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(c, 3);
    ConnectionAdaptiveTestAccess::seedQsoScopedAdaptiveState(c);
    ConnectionAdaptiveTestAccess::setLatentBootstrapRung(c, automatic_rung);
    ConnectionAdaptiveTestAccess::enterDisconnected(c);
    CHECK(!ConnectionAdaptiveTestAccess::latentHasPrior(c) &&
              ConnectionAdaptiveTestAccess::latentObservations(c) == 0 &&
              ConnectionAdaptiveTestAccess::latentDecisions(c) == 0 &&
              !ConnectionAdaptiveTestAccess::latentVerdictClockValid(c) &&
              ConnectionAdaptiveTestAccess::burstCleanGroupStreak(c) == 0 &&
              ConnectionAdaptiveTestAccess::latentBootstrapRung(c) == kRungIdxNone &&
              ConnectionAdaptiveTestAccess::consecutiveEscapeDrops(c) == 0,
          "disconnect must clear posterior, cadence, burst-size and escape-episode "
          "evidence (prior=" << ConnectionAdaptiveTestAccess::latentHasPrior(c)
              << " obs=" << ConnectionAdaptiveTestAccess::latentObservations(c)
              << " decisions=" << ConnectionAdaptiveTestAccess::latentDecisions(c)
              << " clock=" << ConnectionAdaptiveTestAccess::latentVerdictClockValid(c)
              << " burst_streak=" << ConnectionAdaptiveTestAccess::burstCleanGroupStreak(c)
              << " escapes=" << ConnectionAdaptiveTestAccess::consecutiveEscapeDrops(c)
              << " bootstrap=" << static_cast<int>(
                     ConnectionAdaptiveTestAccess::latentBootstrapRung(c)) << ")");

    // Connected entry is independently defensive: even a reused Connection object with
    // state manufactured before the callback boundary cannot leak it into the new QSO.
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    c.noteBurstChannelMeasured();
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        c, false, 0.75f, false, 0.75f, 6, 8);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(c, 2);
    ConnectionAdaptiveTestAccess::seedQsoScopedAdaptiveState(c);
    ConnectionAdaptiveTestAccess::setLatentBootstrapRung(c, automatic_rung);
    CHECK(ConnectionAdaptiveTestAccess::latentObservations(c) == 1,
          "second fixture must re-populate the estimator before connected entry");
    ConnectionAdaptiveTestAccess::enterConnected(c);
    CHECK(!ConnectionAdaptiveTestAccess::latentHasPrior(c) &&
              ConnectionAdaptiveTestAccess::latentObservations(c) == 0 &&
              ConnectionAdaptiveTestAccess::latentDecisions(c) == 0 &&
              !ConnectionAdaptiveTestAccess::latentVerdictClockValid(c) &&
              ConnectionAdaptiveTestAccess::burstCleanGroupStreak(c) == 0 &&
              ConnectionAdaptiveTestAccess::consecutiveEscapeDrops(c) == 0 &&
              ConnectionAdaptiveTestAccess::latentBootstrapRung(c) == automatic_rung,
          "connected entry must clear outcome state while preserving this QSO's pre-cap seed");
}

// BUG-UNPROVEN-HOLD-REVERSES-STEPDOWN: the receiver commanded a step-down, the
// sender obeyed, and the switch's descriptor was lost, so the receiver still believes the old rung.
// A verdict with no proven geometry (the anchored-burst backstop's) carries no evidence and must
// keep the command this end issued - holding the physical rung re-commanded the rung that had
// just failed (GUI ITU Good 20 -> 5 dB drop: idx 2 commanded, then idx 3 again).
void test_latent_unproven_verdict_keeps_the_last_command() {
    const uint8_t r23 = coherentRungIndexFor(Modulation::QPSK, CodeRate::R2_3);
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    c.noteBurstChannelMeasured();
    for (int i = 0; i < 3; ++i) {
        const uint8_t cmd = ConnectionAdaptiveTestAccess::rxAuthorityCommand(c);
        if (cmd != kRungIdxNone && cmd < r23) break;
        ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
            c, /*all_ok=*/false, /*quality=*/0.0f, /*full_crater=*/true,
            /*delivered_fraction=*/0.0f, /*delivered_frames=*/0, /*group_size=*/4);
    }
    const uint8_t down = ConnectionAdaptiveTestAccess::rxAuthorityCommand(c);
    CHECK(down != kRungIdxNone && down < r23,
          "proven 0/4 craters at QPSK R2/3 must command a lower rung (got idx "
              << static_cast<int>(down) << ")");
    // The sender obeys; the descriptor announcing it is lost, so the physical rung this end
    // believes in stays QPSK R2/3.  The next verdict has no proven geometry.
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        c, /*all_ok=*/false, /*quality=*/0.0f, /*full_crater=*/false,
        /*delivered_fraction=*/-1.0f, /*delivered_frames=*/0, /*group_size=*/0,
        /*geometry_proven=*/false);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(c) == down,
          "an unproven verdict must keep the step-down (got idx "
              << static_cast<int>(ConnectionAdaptiveTestAccess::rxAuthorityCommand(c))
              << ", commanded " << static_cast<int>(down) << ")");
    // With no command issued yet, the hold falls back to the physical rung.
    Connection fresh;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        fresh, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    fresh.noteBurstChannelMeasured();
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        fresh, false, 0.0f, false, -1.0f, 0, 0, /*geometry_proven=*/false);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(fresh) == r23,
          "an unproven first verdict holds the physical rung");
}

void test_latent_startup_probe_is_one_group_and_fails_closed() {
    const uint8_t r12 = coherentRungIndexFor(Modulation::QPSK, CodeRate::R1_2);
    const uint8_t r23 = coherentRungIndexFor(Modulation::QPSK, CodeRate::R2_3);

    // The probe exists for a posterior too pessimistic to leave R1/2 by itself (R1/2
    // successes saturate the likelihood). A prior seeded at the bootstrap's own R1/2 is not
    // that: one clean group already moves its argmax to R2/3, since a wideband switch costs
    // no anchor under structure acquisition (rateSwitchCarriesAnchor). On air the regime
    // follows a lossy first group on fading (a GUI Good 10 dB run launched and fail-closed
    // the probe); here an R1/4-seeded prior puts the posterior there.
    auto make_startup = [](Connection& c) {
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
        c.noteBurstChannelMeasured();
        ConnectionAdaptiveTestAccess::setLatentBootstrapRung(c, kRungIdxQpskR14);
    };

    // fixed04's corrected startup shape is a tail-proven 4/4 repair followed by a
    // descriptor-proven 5/5 group.  One clean group is insufficient; the clean pair
    // earns exactly one R2/3 trial instead of waiting ~16 observations at saturated R1/2.
    Connection pass;
    make_startup(pass);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pass, true, 1.0f, false, 1.0f, 4, 4);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(pass) == r12 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pass),
          "one trusted clean R1/2 group must not launch the startup probe");
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pass, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(pass) == r23 &&
              ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pass) &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeSpent(pass),
          "two trusted clean R1/2 groups should command one-rung R2/3 exploration");

    // Command loss/adoption latency must not consume extra probes.  A clean intervening
    // R1/2 group re-carries the same absolute target until the descriptor announces R2/3.
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pass, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(pass) == r23 &&
              ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pass),
          "clean pre-adoption R1/2 group should keep the one standing R2/3 command");
    ConnectionAdaptiveTestAccess::setCurrentCoherentMode(
        pass, Modulation::QPSK, CodeRate::R2_3);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pass, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(pass) == r23 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pass) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(pass),
          "a clean physical R2/3 probe should retain R2/3 and spend the QSO probe");

    // The higher-rung downside is bounded to one physical group: its first imperfect
    // result emits the R1/2 rollback command immediately, independently of the argmax.
    Connection lossy;
    make_startup(lossy);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        lossy, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        lossy, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::setCurrentCoherentMode(
        lossy, Modulation::QPSK, CodeRate::R2_3);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        lossy, false, 0.8f, false, 0.8f, 4, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(lossy) == r12 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(lossy) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(lossy),
          "the first imperfect R2/3 probe group must command immediate R1/2 rollback");

    // Missing descriptor/tail geometry cannot masquerade as a clean trial even if a
    // fallback fraction says 100%.  It fails closed to the base rung.
    Connection unknown;
    make_startup(unknown);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        unknown, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        unknown, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::setCurrentCoherentMode(
        unknown, Modulation::QPSK, CodeRate::R2_3);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        unknown, true, 1.0f, false, 1.0f, 0, 0);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(unknown) == r12 &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(unknown),
          "unknown probe geometry must roll back even when fallback quality looks clean");

    // A stale fallback can report a plausible full-size 5/5.  Provenance, not the
    // numerical fraction, decides whether it reaches the posterior or clean-pair gate.
    Connection stale_fallback;
    make_startup(stale_fallback);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        stale_fallback, true, 1.0f, false, 1.0f, 5, 5, /*geometry_proven=*/true);
    const int obs_before_stale =
        ConnectionAdaptiveTestAccess::latentObservations(stale_fallback);
    const float mean_before_stale =
        ConnectionAdaptiveTestAccess::latentPosteriorMean(stale_fallback);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        stale_fallback, true, 1.0f, false, 1.0f, 5, 5,
        /*geometry_proven=*/false);
    CHECK(ConnectionAdaptiveTestAccess::latentObservations(stale_fallback) ==
                  obs_before_stale &&
              std::fabs(ConnectionAdaptiveTestAccess::latentPosteriorMean(
                            stale_fallback) - mean_before_stale) < 1e-5f &&
              ConnectionAdaptiveTestAccess::latentStartupProbeCleanGroups(
                  stale_fallback) == 0 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(stale_fallback),
          "unproven fallback 5/5 must not update/relax the posterior or qualify startup");

    // The same fail-closed rule applies before descriptor adoption: degraded base-rung
    // evidence cancels the pending command without spending a higher-rung group.
    Connection pending_loss;
    make_startup(pending_loss);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_loss, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_loss, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_loss, false, 0.8f, false, 0.8f, 4, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(pending_loss) == r12 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pending_loss) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(pending_loss),
          "imperfect R1/2 evidence while adoption is pending must cancel the probe");

    // ACK diversity is finite.  Two additional clean base groups may re-carry the
    // flagged target; a third non-adoption expires it and latches the QSO safety ceiling.
    Connection pending_expiry;
    make_startup(pending_expiry);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_expiry, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_expiry, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_expiry, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_expiry, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pending_expiry) &&
              ConnectionAdaptiveTestAccess::latentStartupProbePendingBaseGroups(
                  pending_expiry) == 2,
          "startup target may be re-carried across at most two clean base groups");
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        pending_expiry, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(!ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(pending_expiry) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeFailed(pending_expiry) &&
              ConnectionAdaptiveTestAccess::rxAuthorityCommand(pending_expiry) == r12,
          "third base non-adoption must expire and fail-close the startup probe");

    // A failed physical target cannot be undone by its own posterior update or by later
    // clean base groups.  Settle adoption, then provide ample optimistic evidence: the
    // QSO-scoped failed-probe ceiling remains R1/2.
    CHECK(ConnectionAdaptiveTestAccess::latentStartupProbeRollbackPending(lossy) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeFailed(lossy),
          "lossy target must arm rollback hold and the failed-probe ceiling");
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        lossy, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(lossy) == r12 &&
              ConnectionAdaptiveTestAccess::latentStartupProbeRollbackPending(lossy),
          "rollback must keep riding while the sender still reports the target rung");
    ConnectionAdaptiveTestAccess::setCurrentCoherentMode(
        lossy, Modulation::QPSK, CodeRate::R1_2);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        lossy, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(!ConnectionAdaptiveTestAccess::latentStartupProbeRollbackPending(lossy) &&
              ConnectionAdaptiveTestAccess::rxAuthorityCommand(lossy) == r12,
          "one trusted clean adopted base group settles rollback without an immediate climb");
    for (int i = 0; i < 6; ++i) {
        ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
            lossy, true, 1.0f, false, 1.0f, 5, 5);
        CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(lossy) <= r12,
              "failed startup probe must never re-enter R2/3 in the same QSO");
    }

    // Startup exploration must not override a natural safety demotion.
    Connection natural_down;
    make_startup(natural_down);
    ConnectionAdaptiveTestAccess::seedLatentPrior(natural_down, -4.0f, 0.25f);
    ConnectionAdaptiveTestAccess::setLatentStartupProbeCleanGroups(natural_down, 1);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        natural_down, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(natural_down) < r12 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(natural_down),
          "clean-pair exploration must not override the model's natural demotion");

    // An operator-forced data mode is a measurement contract.  Automatic exploration
    // must never override it, regardless of clean outcomes.
    Connection forced;
    make_startup(forced);
    ConnectionAdaptiveTestAccess::setLatentStartupProbeAllowed(forced, false);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        forced, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        forced, true, 1.0f, false, 1.0f, 5, 5);
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(forced) != r23 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(forced) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(forced),
          "forced-mode QSO must never launch automatic startup exploration");

    Connection callback_gate;
    make_startup(callback_gate);
    bool callback_saw_forced_gate = false;
    callback_gate.setConnectedCallback([&]() {
        callback_saw_forced_gate =
            !ConnectionAdaptiveTestAccess::latentStartupProbeAllowed(callback_gate);
    });
    ConnectionAdaptiveTestAccess::enterConnected(
        callback_gate, /*automatic_rate_allowed=*/false);
    CHECK(callback_saw_forced_gate &&
              !ConnectionAdaptiveTestAccess::rateAdaptationActive(callback_gate),
          "forced-QSO gate must freeze every rate actuator before on_connected");

    // The pin is QSO-scoped, not dependent on a live env variable.  Once the handshake
    // establishes an explicit profile, clearing all force/lock knobs must not let a later
    // receiver command or escape path move it.
    unsetenv("ULTRA_FORCE_DATA_MOD");
    unsetenv("ULTRA_FORCE_DATA_RATE");
    unsetenv("ULTRA_LOCK_RATE");
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(
        callback_gate, coherentRungIndexFor(Modulation::QPSK, CodeRate::R1_4));
    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(callback_gate) &&
              !ConnectionAdaptiveTestAccess::rateAdaptationActive(callback_gate),
          "forced-QSO pin must survive env removal and reject authority movement");

    // Environment force knobs bypass the CONNECT forced fields, so production must
    // inspect the live measurement contract too.  ULTRA_LOCK_RATE has the same priority.
    Connection env_forced;
    make_startup(env_forced);
    setenv("ULTRA_FORCE_DATA_RATE", "R1_2", 1);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        env_forced, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        env_forced, true, 1.0f, false, 1.0f, 5, 5);
    unsetenv("ULTRA_FORCE_DATA_RATE");
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(env_forced) != r23 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(env_forced) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(env_forced),
          "ULTRA_FORCE_DATA_RATE must suppress the automatic startup probe");

    Connection locked;
    make_startup(locked);
    setenv("ULTRA_LOCK_RATE", "1", 1);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        locked, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        locked, true, 1.0f, false, 1.0f, 5, 5);
    unsetenv("ULTRA_LOCK_RATE");
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(locked) != r23 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(locked) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeSpent(locked),
          "ULTRA_LOCK_RATE must suppress the automatic startup probe");

    // ULTRA_MAX_OFDM_RATE is an absolute ladder ceiling, including the latent early-return
    // path.  Seed an intentionally strong prior: neither the normal argmax nor the startup
    // probe may escape the requested canonical QPSK ceiling.
    Connection cap_r12;
    make_startup(cap_r12);
    ConnectionAdaptiveTestAccess::setLatentBootstrapRung(
        cap_r12, coherentRungIndexFor(Modulation::QAM16, CodeRate::R2_3));
    setenv("ULTRA_MAX_OFDM_RATE", "R1_2", 1);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        cap_r12, true, 1.0f, false, 1.0f, 5, 5);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        cap_r12, true, 1.0f, false, 1.0f, 5, 5);
    unsetenv("ULTRA_MAX_OFDM_RATE");
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(cap_r12) <= r12 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(cap_r12),
          "latent selector and startup probe must honor absolute R1/2 ceiling");

    Connection cap_r23;
    make_startup(cap_r23);
    ConnectionAdaptiveTestAccess::setLatentBootstrapRung(
        cap_r23, coherentRungIndexFor(Modulation::QAM16, CodeRate::R2_3));
    setenv("ULTRA_MAX_OFDM_RATE", "R2_3", 1);
    ConnectionAdaptiveTestAccess::updateRxAuthorityExact(
        cap_r23, true, 1.0f, false, 1.0f, 5, 5);
    unsetenv("ULTRA_MAX_OFDM_RATE");
    CHECK(ConnectionAdaptiveTestAccess::rxAuthorityCommand(cap_r23) <= r23,
          "latent selector must honor absolute R2/3 ceiling on a strong prior");

    // QSO lifecycle resets every arm/pending/spent counter.  The next automatic link may
    // earn its own one-shot probe, but no command state crosses the disconnect boundary.
    ConnectionAdaptiveTestAccess::enterDisconnected(lossy);
    CHECK(ConnectionAdaptiveTestAccess::latentStartupProbeAllowed(lossy) &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeWaiting(lossy) &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeSpent(lossy) &&
              ConnectionAdaptiveTestAccess::latentStartupProbeCleanGroups(lossy) == 0 &&
              ConnectionAdaptiveTestAccess::latentStartupProbePendingBaseGroups(lossy) == 0 &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeRollbackPending(lossy) &&
              !ConnectionAdaptiveTestAccess::latentStartupProbeFailed(lossy),
          "disconnect must reset the bounded startup-probe state for the next QSO");
}

void test_forced_connect_ack_conflict_fails_closed() {
    Connection conflict;
    ConnectionAdaptiveTestAccess::makeConnectingWithOutboundForce(
        conflict, Modulation::QAM8, CodeRate::R2_3);
    const auto conflicting_ack = v2::ConnectFrame::makeConnectAck(
        "K2DEF", "W1ABC", static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
        Modulation::QPSK, CodeRate::R1_2, 20.0f, 0.50f, 8);
    ConnectionAdaptiveTestAccess::handleConnectAck(conflict, conflicting_ack);
    CHECK(conflict.getState() == ConnectionState::DISCONNECTED,
          "forced CONNECT_ACK mismatch must abort instead of creating a split PHY");

    Connection matching;
    ConnectionAdaptiveTestAccess::makeConnectingWithOutboundForce(
        matching, Modulation::QAM8, CodeRate::R2_3);
    const auto matching_ack = v2::ConnectFrame::makeConnectAck(
        "K2DEF", "W1ABC", static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
        Modulation::QAM8, CodeRate::R2_3, 20.0f, 0.50f, 12);
    ConnectionAdaptiveTestAccess::handleConnectAck(matching, matching_ack);
    CHECK(matching.getState() == ConnectionState::CONNECTED &&
              matching.getDataModulation() == Modulation::QAM8 &&
              matching.getDataCodeRate() == CodeRate::R2_3 &&
              !ConnectionAdaptiveTestAccess::rateAdaptationActive(matching),
          "matching forced CONNECT_ACK must connect exactly and pin all actuators");

    // A responder-local force was not present in our outbound CONNECT fields. Its ACK
    // provenance bit is therefore the only way the initiator can retain the same
    // QSO-scoped pin and avoid later moving the responder through MODE_CHANGE.
    Connection responder_forced;
    ConnectionAdaptiveTestAccess::makeConnectingWithOutboundForce(
        responder_forced, Modulation::AUTO, CodeRate::AUTO);
    auto responder_forced_ack = v2::ConnectFrame::makeConnectAck(
        "K2DEF", "W1ABC", static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
        Modulation::QAM8, CodeRate::R2_3, 20.0f, 0.50f, 12);
    responder_forced_ack.flags |= v2::Flags::CONNECT_FORCED_PROFILE;
    ConnectionAdaptiveTestAccess::handleConnectAck(responder_forced,
                                                    responder_forced_ack);
    CHECK(responder_forced.getState() == ConnectionState::CONNECTED &&
              responder_forced.getDataModulation() == Modulation::QAM8 &&
              responder_forced.getDataCodeRate() == CodeRate::R2_3 &&
              !ConnectionAdaptiveTestAccess::rateAdaptationActive(responder_forced),
          "responder-only forced ACK must pin initiator actuators for the whole QSO");
}

void test_startup_probe_sender_guards_and_timeout_rollback() {
    const uint8_t r12 = kRungIdxQpskR12;
    const uint8_t r23 = kRungIdxQpskR23;

    // A prospective 1/2/3-frame file tail cannot produce the trusted M>=4 probe
    // outcome.  Refuse it before paying a mode transition.
    Connection shape;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        shape, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    const size_t chunk =
        ConnectionAdaptiveTestAccess::startupProbeTargetChunkBytes(shape);
    CHECK(chunk > 0, "target startup-probe chunk size must be non-zero");
    for (size_t frames = 1; frames <= 3; ++frames) {
        Connection tail;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            tail, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
        TempPayloadFile payload("startup_tail", chunk * frames);
        CHECK(payload.dir.valid() && !payload.path.empty(),
              "startup-tail payload fixture should be created");
        ConnectionAdaptiveTestAccess::startFile(tail, payload.path);
        CHECK(!ConnectionAdaptiveTestAccess::startupProbeHasSufficientPayload(tail),
              "a 1/2/3-frame target tail must not qualify for startup probing");
    }
    Connection enough;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        enough, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TempPayloadFile four_frames("startup_four", chunk * 4);
    ConnectionAdaptiveTestAccess::startFile(enough, four_frames.path);
    CHECK(ConnectionAdaptiveTestAccess::startupProbeHasSufficientPayload(enough),
          "four prospective target frames meet the trusted probe minimum");

    // The ordinary tail-climb guard must not silently narrow the startup probe's
    // explicit M>=4 contract to the steady-state N=5/8 group size.  Retire FILE_START
    // first so this is a real four-DATA-frame mid-file tail, then assert the command
    // emits exactly that one physical probe group.
    Connection four_frame_command;
    size_t four_frame_burst_size = 0;
    int four_frame_bursts = 0;
    four_frame_command.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            ++four_frame_bursts;
            four_frame_burst_size = frames.size();
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        four_frame_command, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TempPayloadFile four_frame_command_payload(
        "startup_four_command", chunk * 4);
    ConnectionAdaptiveTestAccess::startFile(
        four_frame_command, four_frame_command_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(four_frame_command),
          "startup command fixture must retire FILE_START before its data tail");
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(
        four_frame_command,
        static_cast<uint8_t>(kRungAuthorityStartupProbeFlag | r23));
    CHECK(four_frame_command.getDataCodeRate() == CodeRate::R2_3 &&
              ConnectionAdaptiveTestAccess::txLatentStartupProbeActive(
                  four_frame_command) &&
              four_frame_bursts == 1 && four_frame_burst_size == 4,
          "valid four-frame startup probe must remain one real physical target group");

    // A valid flagged command with enough payload commits exactly one target group and
    // arms sender-side timeout protection before that group reaches the transport.
    Connection flagged_sender;
    int flagged_bursts = 0;
    int flagged_standalone_data = 0;
    flagged_sender.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) { ++flagged_bursts; });
    flagged_sender.setTransmitCallback([&](const Bytes& bytes) {
        const auto h = v2::parseHeader(bytes);
        if (h.valid && !h.is_control) ++flagged_standalone_data;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        flagged_sender, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TempPayloadFile probe_payload("startup_probe_sender", chunk * 10);
    ConnectionAdaptiveTestAccess::startFile(flagged_sender, probe_payload.path);
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(
        flagged_sender,
        static_cast<uint8_t>(kRungAuthorityStartupProbeFlag | r23));
    CHECK(flagged_sender.getDataCodeRate() == CodeRate::R2_3 &&
              ConnectionAdaptiveTestAccess::txLatentStartupProbeActive(flagged_sender) &&
              ConnectionAdaptiveTestAccess::txLatentStartupProbeAirborne(flagged_sender) &&
              flagged_bursts == 1,
          "valid flagged authority command must arm protection and emit one target group");

    // The original launch ACK can be detected again while the target group awaits its
    // own verdict. It is a valid base-1/no-progress SACK, but must not reach generic
    // refill and put a second target group on air.
    ToneBurstAckDetection launch_replay;
    launch_replay.payload.group_seq = 0x3F;
    launch_replay.payload.frame_mask = 0;
    launch_replay.payload.rate_hint = static_cast<uint8_t>(r23 & 0x7);
    launch_replay.payload.rung_cmd = static_cast<uint8_t>(
        ((kRungAuthorityStartupProbeFlag | r23) >> 3) & 0x3);
    launch_replay.payload.type = AckType::Ack;
    launch_replay.payload.move_epoch = 0;
    const int replay_retx_before = flagged_sender.getStats().arq.retransmissions;
    CHECK(flagged_sender.onToneBurstAck(launch_replay) &&
              flagged_bursts == 1 && flagged_standalone_data == 0 &&
              flagged_sender.getStats().arq.retransmissions == replay_retx_before,
          "replayed launch ACK must be consumed without a second target egress/refill");

    // Sender-local absolute ceiling wins even when a peer commands a higher rung.
    Connection capped;
    std::vector<Bytes> capped_controls;
    capped.setTransmitCallback([&](const Bytes& b) { capped_controls.push_back(b); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        capped, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    setenv("ULTRA_MAX_OFDM_RATE", "R1_2", 1);
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(capped, r23);
    unsetenv("ULTRA_MAX_OFDM_RATE");
    CHECK(capped.getDataCodeRate() == CodeRate::R1_2 &&
              !ConnectionAdaptiveTestAccess::modeChangePending(capped) &&
              capped_controls.empty(),
          "asymmetric peer authority must not bypass the sender's local rate ceiling");

    // Drive the real ARQ tick after one flagged R2/3 group has gone on air. The timeout
    // transaction must preserve retry budget, suppress all target DATA egress, and arm
    // the synchronized base rollback. If that rollback cannot be confirmed, no target
    // intent may resume: the session disconnects.
    Connection timeout;
    std::vector<Bytes> timeout_initial_data;
    int timeout_controls = 0;
    int timeout_standalone_data = 0;
    int timeout_bursts = 0;
    timeout.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) {
            ++timeout_controls;
        } else if (h.valid) {
            ++timeout_standalone_data;
            timeout_initial_data.push_back(b);
        }
    });
    timeout.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) { ++timeout_bursts; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        timeout, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(timeout);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              timeout, Bytes{0x55}, v2::Flags::FINAL) &&
              timeout_initial_data.size() == 1,
          "startup timeout fixture must seed one live target DATA identity");
    const Bytes target_identity = timeout_initial_data.front();
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              timeout, {target_identity}, 1) == 1,
          "startup target identity must be rearmed to a deterministic one-tick RTO");
    ConnectionAdaptiveTestAccess::setTxLatentStartupProbeState(
        timeout, /*active=*/true, /*airborne=*/true, r12);
    timeout_controls = 0;
    timeout_standalone_data = 0;
    timeout_bursts = 0;
    timeout_initial_data.clear();
    timeout.tick(1);
    CHECK(ConnectionAdaptiveTestAccess::modeChangePending(timeout) &&
              ConnectionAdaptiveTestAccess::pendingRate(timeout) == CodeRate::R1_2 &&
              ConnectionAdaptiveTestAccess::pendingModeChangeReason(timeout) ==
                  v2::ModeChangeReason::STARTUP_PROBE_TIMEOUT &&
              ConnectionAdaptiveTestAccess::stagedArqTimeoutFrames(timeout) == 0 &&
              !ConnectionAdaptiveTestAccess::txLatentStartupProbeActive(timeout) &&
              timeout_controls == 1 && timeout_standalone_data == 0 &&
              timeout_bursts == 0 && timeout.getStats().arq.timeouts == 1 &&
              timeout.getStats().arq.retransmissions == 0 &&
              ConnectionAdaptiveTestAccess::arqMaxInFlightRetryCount(timeout) == 0,
          "first unACKed target RTO must preserve retry budget, suppress target "
          "egress, and arm one synchronized base rollback");
    const uint32_t rollback_retry_ms =
        ConnectionAdaptiveTestAccess::modeChangeRetryMs(timeout);
    for (int i = 0;
         i < ConnectionAdaptiveTestAccess::modeChangeMaxRetries() + 1; ++i) {
        timeout.tick(rollback_retry_ms);
    }
    CHECK(timeout.getState() == ConnectionState::DISCONNECTING &&
              timeout_standalone_data == 0 && timeout_bursts == 0 &&
              timeout.getStats().arq.retransmissions == 0,
          "unconfirmed startup rollback must disconnect without resuming target DATA");

    // A different MODE_CHANGE already in flight at the target RTO is not safely
    // reorderable. Preserve the probe identity, cancel the staged target egress, and
    // disconnect rather than silently clearing state or overwriting the control.
    Connection collided;
    std::vector<Bytes> collided_data;
    int collided_controls = 0;
    int collided_data_tx = 0;
    int collided_bursts = 0;
    collided.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) ++collided_controls;
        else if (h.valid) {
            ++collided_data_tx;
            collided_data.push_back(b);
        }
    });
    collided.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) { ++collided_bursts; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        collided, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(collided);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              collided, Bytes{0x66}, v2::Flags::FINAL) &&
              collided_data.size() == 1,
          "collided-mode fixture must seed one live target identity");
    const Bytes collided_identity = collided_data.front();
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              collided, {collided_identity}, 1) == 1,
          "collided-mode target identity must be rearmed to one tick");
    ConnectionAdaptiveTestAccess::setTxLatentStartupProbeState(
        collided, /*active=*/true, /*airborne=*/true, r12);
    collided.requestModeChange(Modulation::QPSK, CodeRate::R3_4, 20.0f,
                               v2::ModeChangeReason::CHANNEL_IMPROVED);
    collided_controls = 0;
    collided_data_tx = 0;
    collided_bursts = 0;
    collided_data.clear();
    collided.tick(1);
    CHECK(collided.getState() == ConnectionState::DISCONNECTING &&
              ConnectionAdaptiveTestAccess::txLatentStartupProbeActive(collided) &&
              ConnectionAdaptiveTestAccess::txLatentStartupProbeAirborne(collided) &&
              ConnectionAdaptiveTestAccess::stagedArqTimeoutFrames(collided) == 0 &&
              collided_controls == 1 && collided_data_tx == 0 &&
              collided_bursts == 0 &&
              collided.getStats().arq.retransmissions == 0 &&
              ConnectionAdaptiveTestAccess::arqMaxInFlightRetryCount(collided) == 0,
          "startup RTO colliding with unrelated MODE_CHANGE must preserve probe state "
          "and disconnect without target egress");

}

// The smallest production data geometry, QPSK R1/4 x 1 codeword, carries the compact OFDM frame's
// cw x getBytesPerCodeword(R1/4) - 8 = 12 payload bytes. Every implemented rate and codeword count
// carries FILE_START (MIN_FILE_START_PAYLOAD, 11 bytes), so the FILE_START-capacity guards in
// sendFile/startFileTransferNow are unreachable from any production geometry (the LDPC data frame's
// v2 layout reached them: R1/4 cw1 carried 1 byte). A tiny geometry must still carry a message by
// fragmenting it.
void test_smallest_geometry_carries_file_start_and_fragments_messages() {
    for (CodeRate rate : {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4,
                          CodeRate::R5_6}) {
        CHECK(v2::isImplementedCodeRate(rate), "the sweep covers implemented rates only");
        for (int cw = v2::kMinFixedFrameCodewords; cw <= v2::kMaxFixedFrameCodewords; ++cw) {
            CHECK(v2::ofdmSessionPayloadCapacity(rate, cw) >=
                      FileTransferController::MIN_FILE_START_PAYLOAD,
                  "every OFDM data geometry carries FILE_START (" << codeRateToString(rate)
                      << " cw" << cw << ")");
            CHECK(mcdpsk_frame::payloadCapacity(cw, rate) >=
                      FileTransferController::MIN_FILE_START_PAYLOAD,
                  "every MC-DPSK compact data geometry carries FILE_START ("
                      << codeRateToString(rate) << " cw" << cw << ")");
        }
    }

    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R1_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R1_4, /*logical_cw=*/1);
    c.setHalfDuplexInteractive(true);

    const size_t capacity = ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    CHECK(capacity == v2::ofdmFixedFrameInfoBytes(CodeRate::R1_4, 1) -
                          v2::kOfdmCompactHeaderBytes &&
              capacity == 12,
          "QPSK R1/4 cw1 carries one R1/4 air block of information (20 B) minus the 8-byte "
          "compact header");

    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& frame) { tx_frames.push_back(frame); });
    // A text message has no FILE_START minimum: it fragments over the tiny geometry.
    const std::string message = "message-over-one-tiny-frame";
    CHECK(c.sendMessage(message),
          "the smallest profile must accept a fragmented operator message");
    // The fragmented object is the WIRE object: text plus the message-object
    // identity prefix that makes a re-grid resend idempotent.
    const size_t wire_bytes = message.size() + kMessageObjectPrefixBytes;
    CHECK(tx_frames.size() == (wire_bytes + capacity - 1) / capacity,
          "message must split into the exact number of capacity-sized DATA frames");
    for (const auto& bytes : tx_frames) {
        const auto frame = v2::DataFrame::deserialize(bytes);
        CHECK(frame && frame->type == v2::FrameType::DATA &&
                  frame->payload.size() <= capacity,
              "every tiny-profile message fragment must be bounded DATA");
    }
}

void test_queued_file_start_failure_reports_terminal_result() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    c.setHalfDuplexInteractive(true);
    CHECK(ConnectionAdaptiveTestAccess::currentPayloadCapacity(c) >=
              FileTransferController::MIN_FILE_START_PAYLOAD,
          "queued-file fixture must begin on a FILE_START-capable profile");

    // Hold an otherwise clear local DATA turn so sendFile accepts into the queue
    // without transmitting a TURN_REQUEST or starting the controller yet.
    ConnectionAdaptiveTestAccess::setDataTurnTxGuard(c, 1000);
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& frame) { tx_frames.push_back(frame); });
    std::vector<bool> sent_results;
    std::vector<std::string> sent_errors;
    c.setFileSentCallback([&](bool success, const std::string& error) {
        sent_results.push_back(success);
        sent_errors.push_back(error);
    });

    TempPayloadFile payload("queued_file_start_failure", 32);
    CHECK(!payload.path.empty(), "create queued-start source file");
    CHECK(c.sendFile(payload.path),
          "FILE_START-capable profile should accept the deferred file request");
    CHECK(c.isFileTransferInProgress(),
          "accepted deferred file must remain observable while queued");
    CHECK(sent_results.empty(),
          "queue acceptance alone must not emit a terminal file callback");

    // Adaptation changes the physical profile before the ISS turn opens. Down to the
    // smallest production geometry the request still carries FILE_START, so it stays queued.
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R1_4, /*logical_cw=*/1);
    CHECK(ConnectionAdaptiveTestAccess::currentPayloadCapacity(c) >=
              FileTransferController::MIN_FILE_START_PAYLOAD &&
              c.isFileTransferInProgress() && sent_results.empty(),
          "a geometry shrink to the smallest production profile keeps the queued request");

    // The start itself fails when the turn opens (the operator removed the file while it
    // waited). The accepted request must be failed exactly once, never erased silently by
    // tryStartQueuedFileIfReady().
    std::error_code ec;
    std::filesystem::remove(payload.path, ec);
    CHECK(!ec && !std::filesystem::exists(payload.path),
          "queued-start fixture must remove the source file");
    ConnectionAdaptiveTestAccess::setDataTurnTxGuard(c, 0);
    CHECK(!ConnectionAdaptiveTestAccess::tryStartQueuedFileIfReady(c),
          "a queued request that cannot start must fail instead of entering the sender");
    CHECK(sent_results.size() == 1 && !sent_results.front() &&
              sent_errors.size() == 1 && !sent_errors.front().empty(),
          "accepted queued request must report one explicit terminal failure");
    CHECK(!c.isFileTransferInProgress(),
          "terminal queued-start failure must clear queued and controller state");
    CHECK(tx_frames.empty(),
          "queued FILE_START failure must occur before wire transmission");
}

void test_empty_message_requests_are_rejected_atomically() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    CHECK(!c.sendMessage(""), "empty single message must be rejected");
    CHECK(!c.sendBinary(Bytes{}), "empty binary block must be rejected");
    CHECK(transmitted.empty() && c.getTxBacklogBytes() == 0 &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 0,
          "rejected empty requests must leave no wire, backlog, or status record");
}

void test_deferred_queue_refuses_newest_and_abort_fails_every_accepted_message() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);

    constexpr size_t kQueueLimit = 32;
    for (size_t i = 0; i < kQueueLimit; ++i) {
        CHECK(c.sendMessage("queued-" + std::to_string(i)),
              "every message through the documented deferred-queue limit must be accepted");
    }
    CHECK(!c.sendMessage("refused-newest"),
          "the payload beyond the queue limit must be refused, not evict an accepted one");
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == kQueueLimit &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == kQueueLimit,
          "queue overflow must preserve all previously accepted payloads and records");
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadText(c, 0) == "queued-0" &&
              ConnectionAdaptiveTestAccess::queuedPayloadText(c, kQueueLimit - 1) ==
                  "queued-31",
          "queue overflow must preserve FIFO endpoints exactly");

    const size_t wire_before_abort = transmitted.size();
    c.abortTxNow();
    size_t failed = 0;
    for (const auto& status : statuses) {
        failed += status.status == Connection::MessageTxStatus::FAILED ? 1 : 0;
    }
    CHECK(failed == kQueueLimit &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0 &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 0,
          "TX abort must terminal-fail and remove every accepted queued message");
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);
    CHECK(transmitted.size() == wire_before_abort,
          "an aborted queued message must never transmit later after turn acquisition");
}

void test_reset_terminal_fails_accepted_queued_message() {
    Connection c;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    c.setTransmitCallback([](const Bytes&) {});
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);
    CHECK(c.sendMessage("reset-me"),
          "queued reset fixture message must be accepted");

    c.reset();
    CHECK(statuses.size() == 1 &&
              statuses.front().status == Connection::MessageTxStatus::FAILED &&
              statuses.front().text == "reset-me" &&
              statuses.front().remote_call == "K2DEF" &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0 &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 0,
          "reset must publish one peer-attributed terminal failure and clear the accepted request");
}

void test_accepted_queued_start_failure_reports_terminal_status() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    std::vector<bool> outcomes;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            recordTerminalOutcome(event, outcomes);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);
    CHECK(c.sendMessage("accepted-before-start"),
          "deferred message must be accepted while waiting for the turn");

    // Model an asynchronous start-time invalidation after acceptance. The queue
    // pump sees an otherwise-ready ARQ, but frame submission refuses missing peers.
    ConnectionAdaptiveTestAccess::clearArqCallsigns(c);
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);

    CHECK(transmitted.size() == 1,
          "only the earlier TURN_REQUEST control may exist after start refusal");
    CHECK(statuses.size() == 1 &&
              statuses.front().status == Connection::MessageTxStatus::FAILED &&
              statuses.front().text == "accepted-before-start" &&
              outcomes.size() == 1 && !outcomes.front(),
          "accepted start failure must publish exactly one terminal FAILED result");
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0 &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 0,
          "terminal queued-start failure must leave no stranded queue or record");
}

void test_deferred_payload_fifo_survives_failed_head_and_new_submission() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);
    CHECK(c.sendMessage("fifo-A") && c.sendMessage("fifo-B"),
          "FIFO fixture head and successor must both enter the deferred queue");

    ConnectionAdaptiveTestAccess::clearArqCallsigns(c);
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);
    CHECK(statuses.size() == 1 &&
              statuses.front().status == Connection::MessageTxStatus::FAILED &&
              statuses.front().text == "fifo-A" &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1,
          "failed queue head must terminal-fail once without consuming its successor");

    const size_t wire_before_c = transmitted.size();
    CHECK(c.sendMessage("fifo-C"),
          "a new payload must remain admissible behind the surviving queued item");
    CHECK(transmitted.size() == wire_before_c &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 2 &&
              ConnectionAdaptiveTestAccess::queuedPayloadText(c, 0) == "fifo-B" &&
              ConnectionAdaptiveTestAccess::queuedPayloadText(c, 1) == "fifo-C",
          "new payload must queue behind the older accepted successor, never bypass it");

    ConnectionAdaptiveTestAccess::restoreArqCallsigns(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);
    CHECK(transmitted.size() == wire_before_c + 1,
          "restoring the transport must start exactly one queued payload");
    const auto first_after_recovery = v2::DataFrame::deserialize(transmitted.back());
    CHECK(first_after_recovery &&
              first_after_recovery->payload.size() >= kMessageObjectPrefixBytes &&
              std::string(first_after_recovery->payload.begin() +
                              kMessageObjectPrefixBytes,
                          first_after_recovery->payload.end()) == "fifo-B",
          "the older surviving payload must retain wire priority over the new submission");

    c.abortTxNow();
    size_t failed_a = 0;
    size_t failed_b = 0;
    size_t failed_c = 0;
    for (const auto& event : statuses) {
        if (event.status != Connection::MessageTxStatus::FAILED) continue;
        failed_a += event.text == "fifo-A" ? 1 : 0;
        failed_b += event.text == "fifo-B" ? 1 : 0;
        failed_c += event.text == "fifo-C" ? 1 : 0;
    }
    CHECK(failed_a == 1 && failed_b == 1 && failed_c == 1,
          "every accepted FIFO item must receive exactly one terminal result");
}

// BUG-MESSAGE-LOST-ON-FORCED-DEMOTE. A mandatory escape used to DESTROY the
// in-flight message. Nothing physical requires that: a geometry change invalidates
// the object's fragmentation, not the object. These tests pin the replacement
// contract — re-grid the same object, and let the RECEIVER suppress the duplicate,
// because the sender cannot resolve "never received" vs "ACK in flight".
void test_midwindow_message_geometry_change_regrids_object_and_delivers_once() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    std::vector<bool> outcomes;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            recordTerminalOutcome(event, outcomes);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R3_4, /*logical_cw=*/4);

    // Six characters + the two-byte identity prefix (8 bytes) fit the smallest
    // post-demotion geometry (QPSK R1/4 cw1, 12 bytes), so the object survives the re-cut
    // whole and the round trip stays one frame at both geometries.
    const std::string message = "REGRID";
    CHECK(c.sendMessage(message) && transmitted.size() == 1,
          "regrid fixture must put one live message frame on the wire");
    const auto first_attempt = v2::DataFrame::deserialize(transmitted.front());
    CHECK(first_attempt &&
              first_attempt->payload.size() == message.size() + kMessageObjectPrefixBytes &&
              first_attempt->payload[0] ==
                  static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT),
          "a message must reach the wire behind its object identity");
    const uint8_t object_id = first_attempt->payload[1];
    CHECK(object_id != 0, "object id 0 is reserved for 'no identity'");
    const uint8_t epoch_before =
        ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);

    // Model an unavoidable receiver-commanded/stuck-frame demotion while the
    // message slot is live.
    ConnectionAdaptiveTestAccess::applyDataMode(
        c, Modulation::QPSK, CodeRate::R1_4, /*cw_count=*/1);
    CHECK(!ConnectionAdaptiveTestAccess::fragmentedMessagePending(c) &&
              ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 1 &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1 &&
              ConnectionAdaptiveTestAccess::queuedPayloadText(c, 0) == message &&
              ConnectionAdaptiveTestAccess::queuedPayloadObjectId(c, 0) == object_id &&
              ConnectionAdaptiveTestAccess::messageGeometryRegridAttempts(c, 0) == 1,
          "a mandatory escape must re-admit the SAME object, not destroy it");
    CHECK(statuses.size() == 1 &&
              statuses.front().status == Connection::MessageTxStatus::SUBMITTED &&
              outcomes.empty(),
          "a re-gridded object must not publish any terminal result");
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) != epoch_before,
          "abandoning the old slots must enter a fresh move epoch so the peer drops the stale prefix");
    const size_t new_capacity = ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    CHECK(new_capacity == v2::ofdmSessionPayloadCapacity(CodeRate::R1_4, 1) &&
              new_capacity < v2::ofdmSessionPayloadCapacity(CodeRate::R3_4, 4),
          "forced demotion fixture must establish the smaller QPSK R1/4 cw1 capacity");

    const size_t wire_before_resume = transmitted.size();
    CHECK(!ConnectionAdaptiveTestAccess::sendFixedData(
              c, Bytes(new_capacity + 1, 0xA5), v2::Flags::FINAL) &&
              transmitted.size() == wire_before_resume,
          "production ARQ must refuse an oversized stale-geometry chunk before wire serialization");

    // Production dispatch (the CONNECTED tick) re-fragments at the NEW geometry.
    c.tick(1);
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0 &&
              transmitted.size() == wire_before_resume + 1,
          "the re-admitted object must go back on the wire at the new geometry");
    const auto resumed = v2::DataFrame::deserialize(transmitted.back());
    CHECK(resumed && resumed->payload.size() <= new_capacity &&
              resumed->payload[0] ==
                  static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) &&
              resumed->payload[1] == object_id,
          "the resend must carry the SAME object id — that is what makes it idempotent at the peer");
    CHECK(resumed->payload ==
              Bytes({static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT),
                     object_id, 'R','E','G','R','I','D'}),
          "the resent payload must be exact, never silently truncated");

    ToneBurstAckDetection ack;
    ack.payload.group_seq = static_cast<uint8_t>(resumed->seq & 0x3F);
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 7;
    ack.payload.type = AckType::Ack;
    ack.payload.move_epoch = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack), "resumed message ACK must be accepted");
    CHECK(statuses.size() == 2 &&
              statuses.back().status == Connection::MessageTxStatus::DELIVERED &&
              statuses.back().text == message &&
              statuses.back().remote_call == "K2DEF" &&
              outcomes.size() == 1 && outcomes.front(),
          "one accepted message must yield exactly one SUBMITTED and one DELIVERED across the re-grid");
}

// BUG-BINARY-LOST-ON-GEOMETRY-CHANGE: a binary block (a TNC data-port block) in flight across a
// geometry change was dropped and the host told BUFFER 0. It now carries an object identity, is
// re-gridded like a message, and the receiver drops the duplicate.
void test_midwindow_binary_geometry_change_regrids_block() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R3_4, /*logical_cw=*/4);
    const Bytes block = {0x00, 'B', '2', 'F', 'F', 'C'};
    CHECK(c.sendBinary(block) && transmitted.size() == 1,
          "binary regrid fixture must put one live frame on the wire");
    const auto first = v2::DataFrame::deserialize(transmitted.front());
    CHECK(first && first->payload.size() == block.size() + kMessageObjectPrefixBytes &&
              first->payload[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT),
          "a binary block must reach the wire behind its object identity");
    const uint8_t object_id = first ? first->payload[1] : 0;

    ConnectionAdaptiveTestAccess::applyDataMode(
        c, Modulation::QPSK, CodeRate::R1_4, /*cw_count=*/1);
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1,
          "a geometry change must re-admit the in-flight binary block, not drop it");
    const size_t before = transmitted.size();
    c.tick(1);
    CHECK(transmitted.size() == before + 1, "the re-admitted block must go back on the wire");
    const auto resumed = v2::DataFrame::deserialize(transmitted.back());
    Bytes expected = {static_cast<uint8_t>(PayloadType::BINARY_OBJECT), object_id};
    expected.insert(expected.end(), block.begin(), block.end());
    CHECK(resumed && v2::isDataFrame(resumed->type) && resumed->payload == expected,
          "the resend must carry the same object id and the exact block");

    // Receiver: a block is delivered once, without its identity; the resend is suppressed; a
    // bare block from an older sender is delivered as it came.
    Connection rx;
    std::vector<Bytes> got;
    rx.setTransmitCallback([](const Bytes&) {});
    rx.setDataReceivedCallback([&](const Bytes& data, bool) { got.push_back(data); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        rx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::deliverBinaryPayload(rx, expected);
    ConnectionAdaptiveTestAccess::deliverBinaryPayload(rx, expected);
    CHECK(got.size() == 1 && got.front() == block,
          "a binary object must be delivered once, without its identity");
    ConnectionAdaptiveTestAccess::deliverBinaryPayload(rx, block);
    CHECK(got.size() == 2 && got.back() == block,
          "a bare block from an older sender must still be delivered");
    // A binary object in plain DATA frames reaches the data consumer
    // only - never the text-message callback - and its resend is suppressed too.
    std::vector<std::string> texts;
    rx.setMessageReceivedCallback([&](const std::string& t) { texts.push_back(t); });
    Bytes in_data = {static_cast<uint8_t>(PayloadType::BINARY_OBJECT), 0x33, 0x00, 'X', 'Y'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, in_data, /*more_data=*/false);
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, in_data, /*more_data=*/false);
    CHECK(got.size() == 3 && got.back() == Bytes({0x00, 'X', 'Y'}) && texts.empty(),
          "a binary object in DATA frames goes to the data consumer once, never as text");
}

// BUG-OBJECT-REGRID-RESTARTS: a geometry change re-sent a fragmented object from byte 0, so on a
// link crossing every 30-40 s a 900-byte TNC block never completed. The sender now resumes from the
// prefix it saw retired in order, and the receiver keeps that prefix across the move-epoch change.
// Fragments whose first byte is 0x02 also pin BUG-FRAGMENT-ROUTED-AS-FILE.
// BUG-MESSAGE-FRAGMENT-EATEN-BY-STALE-FILE: the sender abandoned a file (its FILE_CANCEL lost on the
// air) and sent a binary block; the receiver, still RECEIVING, offered the block's fragments to the file
// layer (the fragment guard stood down while a file was received): one starting 0x02 was taken as
// FILE_DATA, one starting 0x01 as a FILE_START that opened a phantom receive. The block arrived short.
void test_object_after_abandoned_file_is_delivered_whole() {
    Connection rx;
    rx.setTransmitCallback([](const Bytes&) {});
    std::vector<Bytes> got;
    rx.setDataReceivedCallback([&](const Bytes& data, bool) { got.push_back(data); });
    std::vector<std::string> file_results;
    rx.setFileReceivedCallback([&](const std::string&, bool ok, const std::string& error) {
        file_results.push_back(ok ? std::string("ok") : error);
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(rx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    // FILE_START of transfer 7: 1000 bytes, a CRC, a name; then the sender cancels and the cancel is lost.
    const Bytes start = {0x01, 0x00, 7, 0x00, 0x03, 0xE8, 0x12, 0x34, 0x56, 0x78, 'a', '.', 'b', 'i', 'n'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, start, false);
    CHECK(ConnectionAdaptiveTestAccess::fileControllerReceiving(rx), "the file receive is open");

    // The block, three fragments: the second's first byte reads FILE_DATA of transfer 7, the third's
    // a full FILE_START.
    const Bytes f0 = {static_cast<uint8_t>(PayloadType::BINARY_OBJECT), 3, 'h', 'e', 'a', 'd'};
    const Bytes f1 = {0x02, 7, 0x00, 0x00, 0x00, 'm', 'i', 'd', 'd', 'l', 'e'};
    const Bytes f2 = {0x01, 0x00, 9, 0x00, 0x00, 0x10, 0xAA, 0xBB, 0xCC, 0xDD, 't', 'a', 'i', 'l'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, f0, true);
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, f1, true);
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, f2, false);
    Bytes want(f0.begin() + 2, f0.end());
    want.insert(want.end(), f1.begin(), f1.end());
    want.insert(want.end(), f2.begin(), f2.end());
    std::cout << "  block after an abandoned file: " << got.size() << " delivered ("
              << (got.empty() ? 0 : got.front().size()) << " of " << want.size() << " bytes), file results "
              << file_results.size() << (file_results.empty() ? "" : " (" + file_results.front() + ")")
              << ", receiving " << ConnectionAdaptiveTestAccess::fileControllerReceiving(rx) << "\n";
    CHECK(got.size() == 1 && got.front() == want, "the block must arrive whole, every fragment content");
    CHECK(file_results.size() == 1 && file_results.front() == "Transfer cancelled",
          "the abandoned file is reported cancelled, once");
    CHECK(!ConnectionAdaptiveTestAccess::fileControllerReceiving(rx), "no receive stays open (no phantom)");
}

// BUG-REASSEMBLY-UNBOUNDED: one bound on a message / binary object, kMaxObjectWireBytes (what
// OBJECT_RESUME's 24-bit offset addresses), on both ends. The sender refuses past it; a receiver whose
// peer streams MORE_FRAG past it discards the object, stays bounded and goes on.
void test_object_size_bound_on_both_ends() {
    {
        Connection tx;
        tx.setTransmitCallback([](const Bytes&) {});
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(tx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
        CHECK(Connection::kMaxPayloadObjectBytes + kMessageObjectPrefixBytes == kMaxObjectWireBytes,
              "the payload bound is the wire object bound less its prefix");
        CHECK(!tx.sendBinary(Bytes(Connection::kMaxPayloadObjectBytes + 1, 0x41)),
              "a payload one byte past the bound is refused");
        CHECK(tx.sendBinary(Bytes(Connection::kMaxPayloadObjectBytes, 0x41)),
              "a payload of exactly the bound is accepted");
    }
    Connection rx;
    rx.setTransmitCallback([](const Bytes&) {});
    std::vector<Bytes> got;
    rx.setDataReceivedCallback([&](const Bytes& data, bool) { got.push_back(data); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(rx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    Bytes fragment(64 * 1024, 0x5A);
    fragment[0] = static_cast<uint8_t>(PayloadType::BINARY_OBJECT);
    fragment[1] = 9;
    size_t peak = 0;
    for (size_t sent = 0; sent < kMaxObjectWireBytes + 4 * fragment.size(); sent += fragment.size()) {
        ConnectionAdaptiveTestAccess::deliverDataPayload(rx, fragment, true);
        fragment[0] = fragment[1] = 0x5A;  // continuation fragments are content
        peak = std::max(peak, ConnectionAdaptiveTestAccess::rxReassemblyBytes(rx));
    }
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, Bytes(100, 0x5A), false);  // its final fragment
    std::cout << "  streamed MORE_FRAG past the bound: peak buffer " << peak << " bytes, delivered "
              << got.size() << "\n";
    CHECK(peak <= kMaxObjectWireBytes, "the reassembly never holds more than the bound");
    CHECK(got.empty(), "the oversized object is discarded, never delivered");
    const Bytes next = {static_cast<uint8_t>(PayloadType::BINARY_OBJECT), 10, 'o', 'k'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, next, false);
    CHECK(got.size() == 1 && got.front() == Bytes({'o', 'k'}) &&
              rx.getState() == ConnectionState::CONNECTED,
          "the session goes on: the next object arrives whole");

    // Object sizes the fragment size does not divide: `total` wire bytes in `frag`-byte fragments,
    // the last one FINAL. Returns the largest reassembly held and whether anything was delivered.
    auto stream = [&](size_t total, size_t frag, uint8_t object_id) {
        got.clear();
        size_t held = 0;
        for (size_t off = 0; off < total; off += frag) {
            const size_t n = std::min(frag, total - off);
            Bytes f(n, 0x33);
            if (off == 0) {
                f[0] = static_cast<uint8_t>(PayloadType::BINARY_OBJECT);
                f[1] = object_id;
            }
            ConnectionAdaptiveTestAccess::deliverDataPayload(rx, f, off + n < total);
            held = std::max(held, ConnectionAdaptiveTestAccess::rxReassemblyBytes(rx));
        }
        return held;
    };
    const size_t odd = 65537;  // does not divide 2^24
    size_t held = stream(kMaxObjectWireBytes + 5 * odd, odd, 11);
    std::cout << "  MORE_FRAG past the bound in " << odd << "-byte fragments: peak " << held << ", delivered "
              << got.size() << "\n";
    CHECK(held <= kMaxObjectWireBytes && got.empty(),
          "an object past the bound is never held or delivered, whatever the fragment size");
    // The final fragment alone takes it past: limit - 10 held, then a FINAL of 11 bytes.
    held = stream(kMaxObjectWireBytes + 1, kMaxObjectWireBytes - 10, 12);
    CHECK(held <= kMaxObjectWireBytes && got.empty(),
          "a final fragment that takes the object past the bound discards it");
    // Exactly the bound arrives whole.
    held = stream(kMaxObjectWireBytes, odd, 13);
    CHECK(got.size() == 1 && got.front().size() == kMaxObjectWireBytes - kMessageObjectPrefixBytes,
          "an object of exactly the bound arrives whole");
}

// BUG-SALVAGE-COMPLETES-STALE-OBJECT: a message's fragments were part-delivered when the sender gave the
// rest up (max retries: the epoch moves on) and started a small file. Its era base (FILE_START, the
// EPOCH_REBASE frame) was lost; its FINAL chunk arrived in the unanchored interregnum, where the ARQ
// salvages FILE frames - with no rebase bit, so the stale prefix stayed, and the chunk (not offered to
// the file layer inside an object) completed the dead message: prefix + file bytes delivered as text.
void test_salvaged_file_frame_never_completes_a_stale_object() {
    Connection rx;
    rx.setTransmitCallback([](const Bytes&) {});
    std::vector<std::string> messages;
    rx.setMessageReceivedCallback([&](const std::string& text) { messages.push_back(text); });
    std::vector<Bytes> data;
    rx.setDataReceivedCallback([&](const Bytes& d, bool) { data.push_back(d); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(rx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    auto frame = [](uint16_t seq, const Bytes& payload, uint8_t flags) {
        auto f = v2::DataFrame::makeData("K2DEF", "W1ABC", seq, payload);
        f.flags = flags;
        return f.serialize();
    };
    const uint8_t text_object = static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT);
    rx.onFrameReceived(frame(0, {text_object, 5, 'A', 'A', 'A', 'A'}, v2::Flags::MORE_FRAG));
    rx.onFrameReceived(frame(1, {'B', 'B', 'B', 'B'}, v2::Flags::MORE_FRAG));
    // seq 2 (the message's next fragment) never arrives; the sender aborts it: epoch 0 -> 1.
    // seq 3, the new era's base (FILE_START, EPOCH_REBASE), is lost too. seq 4 is the file's last chunk.
    rx.onFrameReceived(frame(4, {0x02, 7, 0x00, 0x00, 0x00, 'f', 'i', 'l', 'e'},
                             static_cast<uint8_t>(v2::Flags::FINAL | v2::epochToFlags(1))));
    std::cout << "  salvaged FINAL file chunk after a dead message: " << messages.size() << " message(s)"
              << (messages.empty() ? "" : " (\"" + messages.front() + "\")") << ", " << data.size()
              << " data block(s)\n";
    CHECK(messages.empty() && data.empty(),
          "a file frame salvaged into a new era never completes the old era's object");
}

void test_binary_geometry_regrid_resumes_from_confirmed_prefix() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R3_4, /*logical_cw=*/4);
    const size_t cap = ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    // Every byte 0x02 (FILE_DATA's type): any fragment start reads as a file frame.
    Bytes block(3 * cap + 17, 0x02);
    for (size_t i = 0; i < block.size(); i += 7) block[i] = static_cast<uint8_t>(i);
    CHECK(c.sendBinary(block) && !transmitted.empty(), "resume fixture must start the block");
    const auto f0 = v2::DataFrame::deserialize(transmitted.front());
    CHECK(f0 && f0->payload.size() == cap &&
              f0->payload[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT),
          "the first fragment fills the old geometry behind the identity");
    const uint8_t object_id = f0 ? f0->payload[1] : 0;

    ToneBurstAckDetection ack;
    ack.payload.group_seq = static_cast<uint8_t>(f0->seq & 0x3F);
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 7;
    ack.payload.type = AckType::Ack;
    ack.payload.move_epoch = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack), "the first fragment's ACK must be accepted");

    ConnectionAdaptiveTestAccess::applyDataMode(
        c, Modulation::QPSK, CodeRate::R1_4, /*cw_count=*/1);
    const size_t new_cap = ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    CHECK(new_cap == v2::ofdmSessionPayloadCapacity(CodeRate::R1_4, 1) && new_cap < cap,
          "the re-grid lands on the smaller QPSK R1/4 cw1 capacity");
    const Bytes resume = ConnectionAdaptiveTestAccess::queuedPayloadData(c, 0);
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1 && resume.size() >= 6 &&
              resume[0] == static_cast<uint8_t>(PayloadType::OBJECT_RESUME) &&
              resume[1] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT) &&
              resume[2] == object_id &&
              ((size_t(resume[3]) << 16) | (size_t(resume[4]) << 8) | resume[5]) == cap,
          "the re-grid resumes after the retired first fragment, not from byte 0");
    Bytes wire = {static_cast<uint8_t>(PayloadType::BINARY_OBJECT), object_id};
    wire.insert(wire.end(), block.begin(), block.end());
    CHECK(Bytes(resume.begin() + 6, resume.end()) == Bytes(wire.begin() + cap, wire.end()),
          "the resume carries exactly the rest of the object");

    // Receiver: the first fragment, then the resume (new epoch, rebase) cut at the new capacity.
    Connection rx;
    std::vector<Bytes> got;
    rx.setTransmitCallback([](const Bytes&) {});
    rx.setDataReceivedCallback([&](const Bytes& data, bool) { got.push_back(data); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        rx, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    // The receiver had more than the sender saw acknowledged (a lost ACK): it truncates.
    ConnectionAdaptiveTestAccess::deliverDataPayload(rx, Bytes(wire.begin(), wire.begin() + cap), true);
    ConnectionAdaptiveTestAccess::deliverDataPayload(
        rx, Bytes(wire.begin() + cap, wire.begin() + 2 * cap), true);
    const uint8_t new_epoch = v2::epochToFlags(1);
    for (size_t off = 0; off < resume.size(); off += new_cap) {
        const size_t n = std::min(new_cap, resume.size() - off);
        const bool more = off + n < resume.size();
        uint8_t flags = static_cast<uint8_t>(new_epoch | (more ? v2::Flags::MORE_FRAG : v2::Flags::FINAL));
        if (off == 0) flags |= v2::Flags::EPOCH_REBASE;
        ConnectionAdaptiveTestAccess::deliverDataPayloadWithFlags(
            rx, Bytes(resume.begin() + off, resume.begin() + off + n), more, flags);
    }
    CHECK(got.size() == 1 && got.front() == block,
          "the receiver must deliver the whole block once, stitched at the resume offset");

    // A resume of an object already delivered is a duplicate; one without its prefix is dropped.
    for (size_t off = 0; off < resume.size(); off += new_cap) {
        const size_t n = std::min(new_cap, resume.size() - off);
        const bool more = off + n < resume.size();
        ConnectionAdaptiveTestAccess::deliverDataPayloadWithFlags(
            rx, Bytes(resume.begin() + off, resume.begin() + off + n), more,
            static_cast<uint8_t>(new_epoch | (more ? v2::Flags::MORE_FRAG : v2::Flags::FINAL)));
    }
    CHECK(got.size() == 1, "a resend of a delivered object must be suppressed");
    Bytes orphan = resume;
    orphan[2] = static_cast<uint8_t>(object_id + 40);
    ConnectionAdaptiveTestAccess::deliverDataPayloadWithFlags(rx, orphan, false,
                                                              static_cast<uint8_t>(new_epoch | v2::Flags::FINAL));
    CHECK(got.size() == 1, "a resume without its prefix must never be delivered as content");
    c.abortTxNow();
}

void test_message_geometry_regrid_recuts_fragments_at_new_capacity() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R3_4, /*logical_cw=*/4);

    const size_t old_capacity =
        ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    const std::string long_message(old_capacity + 17, 'G');
    CHECK(c.sendMessage(long_message) &&
              ConnectionAdaptiveTestAccess::fragmentedMessagePending(c),
          "re-cut fixture must own a live multi-frame message");
    const auto first_attempt = v2::DataFrame::deserialize(transmitted.front());
    CHECK(first_attempt && first_attempt->payload.size() == old_capacity,
          "the first attempt must fill the old geometry exactly");
    const uint8_t object_id = first_attempt->payload[1];

    const size_t wire_before_resume = transmitted.size();
    ConnectionAdaptiveTestAccess::applyDataMode(
        c, Modulation::QPSK, CodeRate::R1_4, /*cw_count=*/1);
    const size_t new_capacity = ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    CHECK(new_capacity == v2::ofdmSessionPayloadCapacity(CodeRate::R1_4, 1) &&
              new_capacity < old_capacity,
          "the re-cut fixture must land on the smaller QPSK R1/4 cw1 capacity");
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1 &&
              ConnectionAdaptiveTestAccess::queuedPayloadText(c, 0) == long_message,
          "the whole logical object must be re-admitted, not the leftover fragments");

    c.tick(1);
    CHECK(ConnectionAdaptiveTestAccess::fragmentedMessagePending(c) &&
              transmitted.size() > wire_before_resume,
          "the re-admitted object must re-fragment and resume transmission");
    const auto resumed = v2::DataFrame::deserialize(transmitted[wire_before_resume]);
    CHECK(resumed && resumed->payload.size() == new_capacity,
          "re-fragmentation must cut to the NEW capacity, not the old one");
    CHECK(resumed->payload[0] ==
              static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT) &&
              resumed->payload[1] == object_id,
          "a re-cut object keeps its identity so the peer can suppress the duplicate");
    // Every resumed frame must respect the new geometry — a stale oversized chunk
    // reaching the smaller frame builder is the failure this escape exists to avoid.
    for (size_t i = wire_before_resume; i < transmitted.size(); ++i) {
        const auto frame = v2::DataFrame::deserialize(transmitted[i]);
        CHECK(frame && frame->payload.size() <= new_capacity,
              "no resumed frame may exceed the new payload capacity");
    }
    c.abortTxNow();
}

void test_message_geometry_regrid_is_bounded_then_fails_closed() {
    Connection c;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    std::vector<bool> outcomes;
    c.setTransmitCallback([](const Bytes&) {});
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            recordTerminalOutcome(event, outcomes);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QPSK, CodeRate::R3_4, /*logical_cw=*/4);

    const std::string message = "REGRID";
    CHECK(c.sendMessage(message), "bounded-regrid fixture must accept one message");

    // A message that re-cuts forever on a flapping ladder is worse for the operator
    // than one honest failure, so the escape is budgeted.
    const CodeRate ladder[] = {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3};
    for (size_t attempt = 0; attempt < 2; ++attempt) {
        ConnectionAdaptiveTestAccess::applyDataMode(
            c, Modulation::QPSK, ladder[attempt], /*cw_count=*/1);
        CHECK(ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 1 &&
                  ConnectionAdaptiveTestAccess::messageGeometryRegridAttempts(c, 0) ==
                      attempt + 1,
              "each escape within budget must re-grid the object and count the attempt");
        CHECK(outcomes.empty(),
              "a re-gridded object must not report failure while it is still in budget");
        c.tick(1);  // resume: put it back on the wire so the next escape can see it
        CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0,
              "the re-admitted object must be dispatched before the next escape");
    }

    ConnectionAdaptiveTestAccess::applyDataMode(
        c, Modulation::QPSK, ladder[2], /*cw_count=*/1);
    CHECK(ConnectionAdaptiveTestAccess::outboundMessageRecordCount(c) == 0 &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 0,
          "an out-of-budget object must be dropped, not re-queued forever");
    CHECK(statuses.size() == 2 &&
              statuses.front().status == Connection::MessageTxStatus::SUBMITTED &&
              statuses.back().status == Connection::MessageTxStatus::FAILED &&
              statuses.back().text == message,
          "exhausting the re-grid budget must publish one attributed terminal failure");
    CHECK(outcomes.size() == 1 && !outcomes.front(),
          "the terminal outcome must be reported exactly once, as a failure");
}

void test_receiver_suppresses_duplicate_message_object() {
    Connection c;
    std::vector<std::string> received;
    std::vector<Bytes> raw_received;
    c.setTransmitCallback([](const Bytes&) {});
    c.setMessageReceivedCallback(
        [&](const std::string& text) { received.push_back(text); });
    c.setDataReceivedCallback(
        [&](const Bytes& data, bool) { raw_received.push_back(data); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    const Bytes object = {
        static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 7,
        'h','e','l','l','o'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, object, /*more_data=*/false);
    CHECK(received.size() == 1 && received.front() == "hello",
          "a message object must be delivered once, without its transport prefix");
    CHECK(raw_received.size() == 1 &&
              raw_received.front() == Bytes({'h','e','l','l','o'}),
          "raw data consumers must not see the transport prefix either");

    // The sender may legitimately re-send after a geometry escape without knowing
    // the peer already has the object. Suppressing it here is what makes that safe.
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, object, /*more_data=*/false);
    CHECK(received.size() == 1 && raw_received.size() == 1,
          "a resend of an already-delivered object id must be suppressed");

    // A DIFFERENT object with the same text is a real second message, not a
    // duplicate — suppression keys on identity, never on content.
    const Bytes second = {
        static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 8,
        'h','e','l','l','o'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, second, /*more_data=*/false);
    CHECK(received.size() == 2 && received.back() == "hello",
          "a distinct object id carrying identical text must still be delivered");

    // Fragmented objects are keyed the same way: the identity rides the first
    // fragment and is read after reassembly.
    const Bytes frag_a = {
        static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 9, 'a','b'};
    const Bytes frag_b = {'c','d'};
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, frag_a, /*more_data=*/true);
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, frag_b, /*more_data=*/false);
    CHECK(received.size() == 3 && received.back() == "abcd",
          "a fragmented object must reassemble to exact text");
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, frag_a, /*more_data=*/true);
    ConnectionAdaptiveTestAccess::deliverDataPayload(c, frag_b, /*more_data=*/false);
    CHECK(received.size() == 3,
          "a re-sent fragmented object must be suppressed after reassembly");

    CHECK(ConnectionAdaptiveTestAccess::deliveredMessageObjectIdCount(c) == 3,
          "suppression history must hold one entry per delivered object");
}

// A receiver-commanded rate move (RX-AUTHORITY) during a multi-frame message regrids the rest of the
// message at the new rung (BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP: its regrid allowance is kept); it
// must never fail the accepted message.
void test_commanded_rate_move_keeps_the_message() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QAM16);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QAM16, CodeRate::R2_3, /*logical_cw=*/4);

    const size_t capacity =
        ConnectionAdaptiveTestAccess::currentPayloadCapacity(c);
    CHECK(c.sendMessage(std::string(capacity + 11, 'A')) &&
              ConnectionAdaptiveTestAccess::fragmentedMessagePending(c),
          "the fixture must start one multi-frame message");
    ConnectionAdaptiveTestAccess::obeyRateCommand(c, Modulation::QPSK, CodeRate::R3_4);
    for (int i = 0; i < 4; ++i) c.tick(50);
    bool failed = false;
    for (const auto& e : statuses) failed = failed || e.status == Connection::MessageTxStatus::FAILED;
    CHECK(!failed, "a receiver-commanded rate move must not fail an accepted message");
    CHECK(!statuses.empty() && statuses.front().status == Connection::MessageTxStatus::SUBMITTED,
          "the message stays submitted");
    c.abortTxNow();
}

void test_submitted_status_reset_runs_after_physical_handoff() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    bool reset_from_submitted = false;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            if (!reset_from_submitted &&
                event.status == Connection::MessageTxStatus::SUBMITTED) {
                reset_from_submitted = true;
                c.reset();
            }
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    CHECK(c.sendMessage("reset-after-handoff"),
          "message admission should complete before SUBMITTED callback reset");
    CHECK(transmitted.size() == 1 &&
              v2::DataFrame::deserialize(transmitted.front()).has_value(),
          "SUBMITTED callback reset must not clear the ARQ slot before physical handoff");
    CHECK(reset_from_submitted && c.getState() == ConnectionState::DISCONNECTED &&
              ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0 &&
              !ConnectionAdaptiveTestAccess::fragmentedMessagePending(c),
          "reentrant reset must leave the connection fully reset after sendMessage returns");
    CHECK(statuses.size() == 2 &&
              statuses[0].status == Connection::MessageTxStatus::SUBMITTED &&
              statuses[0].sequence_valid &&
              statuses[1].status == Connection::MessageTxStatus::FAILED &&
              statuses[1].sequence_valid &&
              statuses[0].text == "reset-after-handoff" &&
              statuses[1].text == "reset-after-handoff",
          "status FIFO must publish SUBMITTED then attributed FAILED under reentrant reset");
}

void test_failure_batch_precedes_reentrant_replacement_submission() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    bool replacement_started = false;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            if (!replacement_started &&
                event.status == Connection::MessageTxStatus::FAILED &&
                event.text == "abort-batch-A") {
                replacement_started = c.sendMessage("abort-batch-replacement");
            }
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    // The second message waits behind the first (one outbound DATA operation at a time), so the
    // abort detaches one in-flight and one queued record.
    CHECK(c.sendMessage("abort-batch-A") && c.sendMessage("abort-batch-B"),
          "failure-order fixture must admit the original two messages");
    CHECK(statuses.size() == 1 &&
              statuses[0].status == Connection::MessageTxStatus::SUBMITTED &&
              statuses[0].text == "abort-batch-A" &&
              ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1,
          "the first message must be submitted and the second queued behind it before abort");

    c.abortTxNow();
    CHECK(replacement_started && statuses.size() == 4 &&
              statuses[1].status == Connection::MessageTxStatus::FAILED &&
              statuses[1].text == "abort-batch-A" &&
              statuses[2].status == Connection::MessageTxStatus::FAILED &&
              statuses[2].text == "abort-batch-B" &&
              statuses[3].status == Connection::MessageTxStatus::SUBMITTED &&
              statuses[3].text == "abort-batch-replacement",
          "detached old failures must drain before a reentrant replacement submission");
    c.abortTxNow();
}

void test_delivered_status_reset_runs_after_ack_unwind() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    bool reset_from_delivered = false;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            if (!reset_from_delivered &&
                event.status == Connection::MessageTxStatus::DELIVERED) {
                reset_from_delivered = true;
                c.reset();
            }
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    CHECK(c.sendMessage("reset-after-delivery") && transmitted.size() == 1,
          "delivery-reset fixture must submit one DATA frame");
    const auto frame = v2::DataFrame::deserialize(transmitted.front());
    CHECK(frame.has_value(), "delivery-reset fixture must put a valid frame on wire");

    ToneBurstAckDetection ack;
    ack.payload.group_seq = static_cast<uint8_t>(frame->seq & 0x3F);
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 7;
    ack.payload.type = AckType::Ack;
    ack.payload.move_epoch = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack),
          "terminal tone ACK should be consumed before DELIVERED callback reset");
    CHECK(reset_from_delivered && c.getState() == ConnectionState::DISCONNECTED &&
              ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "DELIVERED callback reset must run after the complete ACK transaction unwinds");
    CHECK(statuses.size() == 2 &&
              statuses[0].status == Connection::MessageTxStatus::SUBMITTED &&
              statuses[1].status == Connection::MessageTxStatus::DELIVERED,
          "terminal callback reset must retain exactly one ordered SUBMITTED/DELIVERED pair");
}

void test_file_and_payload_queues_preserve_cross_class_fifo() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);

    const Bytes short_binary{0x42, 0x32, 0x46};
    TempPayloadFile payload("message_file_fifo", 64);
    CHECK(!payload.path.empty(), "cross-class FIFO source file must be created");
    CHECK(c.sendBinary(short_binary),
          "short binary operation must queue while the peer owns the turn");
    CHECK(c.sendFile(payload.path),
          "later bulk file operation must be accepted behind the short payload");
    CHECK(ConnectionAdaptiveTestAccess::queuedPayloadCount(c) == 1 &&
              ConnectionAdaptiveTestAccess::queuedFile(c) &&
              !ConnectionAdaptiveTestAccess::fileControllerSending(c),
          "both logical operations must remain queued before turn acquisition");

    transmitted.clear();  // discard the standalone TURN_REQUEST control
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);
    CHECK(!transmitted.empty() &&
              !ConnectionAdaptiveTestAccess::fileControllerSending(c),
          "the earlier short payload, not the queued file, must own the first ARQ slot");
    const auto first = v2::DataFrame::deserialize(transmitted.front());
    // A binary block rides behind its object identity {BINARY_OBJECT, id}
    // (BUG-BINARY-LOST-ON-GEOMETRY-CHANGE); the bytes after it are the block, exactly.
    CHECK(first && first->type == v2::FrameType::DATA &&
              first->payload.size() == kMessageObjectPrefixBytes + short_binary.size() &&
              first->payload[0] == static_cast<uint8_t>(PayloadType::BINARY_OBJECT) &&
              Bytes(first->payload.begin() + kMessageObjectPrefixBytes, first->payload.end()) ==
                  short_binary,
          "cross-class FIFO must preserve the exact earlier binary payload");

    ToneBurstAckDetection ack;
    ack.payload.group_seq = static_cast<uint8_t>(first->seq & 0x3F);
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 7;
    ack.payload.type = AckType::Ack;
    ack.payload.move_epoch = 0;
    ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack), "short-payload completion ACK must be consumed");
    CHECK(ConnectionAdaptiveTestAccess::fileControllerSending(c),
          "the file may start only after the earlier short payload retires");
}

void test_file_start_respects_reversed_data_turn_without_prior_local_backlog() {
    Connection c;
    std::vector<Bytes> transmitted;
    c.setTransmitCallback([&](const Bytes& frame) { transmitted.push_back(frame); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);

    TempPayloadFile payload("reversed_turn_file", 64);
    CHECK(!payload.path.empty(), "reversed-turn source file must be created");
    CHECK(c.sendFile(payload.path),
          "file request must be accepted into the ISS queue while the peer owns DATA");
    CHECK(ConnectionAdaptiveTestAccess::queuedFile(c) &&
              !ConnectionAdaptiveTestAccess::fileControllerSending(c),
          "non-interactive burst mode must not bypass a legitimately reversed DATA turn");
    CHECK(transmitted.size() == 1 &&
              v2::parseHeader(transmitted.front()).type == v2::FrameType::TURN_REQUEST,
          "remote-turn file request must emit only TURN_REQUEST, never FILE DATA");

    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    ConnectionAdaptiveTestAccess::pumpQueuedOperation(c);
    CHECK(ConnectionAdaptiveTestAccess::fileControllerSending(c),
          "queued file must start after TURNOVER grants the local DATA turn");
}

// BUG-QUEUED-FILE-DROPPED-SILENTLY: sendFile() accepted a file into the ISS queue (true), and a local
// cancel, a TX abort or the session's end dropped it with no file-sent result. A peer FILE_CANCEL no
// longer touches it (BUG-FILE-CANCEL-NAMES-NO-TRANSFER).
void test_queued_file_dropped_reports_failure() {
    enum class Drop { LocalCancel, AbortTx, PeerCancel, Abort, Reset };
    bool ok = true;
    for (const Drop drop : {Drop::LocalCancel, Drop::AbortTx, Drop::PeerCancel, Drop::Abort, Drop::Reset}) {
        Connection c;
        c.setTransmitCallback([](const Bytes&) {});
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
        ConnectionAdaptiveTestAccess::makeRemoteDataTurn(c);
        int results = 0;
        bool last_success = true;
        c.setFileSentCallback([&](bool success, const std::string&) {
            ++results;
            last_success = success;
        });
        TempPayloadFile payload("queued_file_drop", 64);
        CHECK(c.sendFile(payload.path), "file request must be accepted into the ISS queue");
        CHECK(ConnectionAdaptiveTestAccess::queuedFile(c), "the file must be queued, not started");
        switch (drop) {
            case Drop::LocalCancel: c.cancelFileTransfer(); break;
            case Drop::AbortTx: c.abortTxNow(); break;
            case Drop::PeerCancel:
                c.onFrameReceived(v2::ControlFrame::makeFileCancel("K2DEF", "W1ABC").serialize());
                break;
            case Drop::Abort: c.abort(); break;
            case Drop::Reset: c.reset(); break;
        }
        if (drop == Drop::PeerCancel) {
            // A peer FILE_CANCEL names a transfer in flight; our queued file is none of its business
            // (BUG-FILE-CANCEL-NAMES-NO-TRANSFER): it stays queued, no result yet.
            ok = ok && results == 0 && ConnectionAdaptiveTestAccess::queuedFile(c);
            continue;
        }
        CHECK(!ConnectionAdaptiveTestAccess::queuedFile(c), "the queued file must be dropped");
        ok = ok && results == 1 && !last_success;
    }
    CHECK(ok, "a queued file dropped by its own station gets one failed result; a peer cancel keeps it queued");
}

// BUG-FILE-CANCEL-NAMES-NO-TRANSFER: a FILE_CANCEL names the transfer it cancels. One naming another
// transfer (the confirmation of an earlier cancel) leaves the file in flight alone; one naming it, or
// naming none (an older peer), cancels it; and our own cancel names it on the air.
void test_file_cancel_acts_only_on_the_transfer_it_names() {
    enum class Named { Other, Same, None };
    for (const Named named : {Named::Other, Named::Same, Named::None}) {
        Connection c;
        std::vector<Bytes> tx;
        c.setTransmitCallback([&](const Bytes& f) { tx.push_back(f); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
        int failed = 0;
        c.setFileSentCallback([&](bool success, const std::string&) { failed += success ? 0 : 1; });
        TempPayloadFile payload("cancel_names_transfer", 4000);
        CHECK(c.sendFile(payload.path), "the file must start");
        CHECK(ConnectionAdaptiveTestAccess::fileControllerSending(c), "the file must be in flight");
        const uint8_t id = ConnectionAdaptiveTestAccess::activeFileTransferId(c);
        CHECK(id != 0, "a transfer in flight has an id");
        const uint8_t wire = named == Named::Other ? static_cast<uint8_t>(id + 1 == 0 ? 1 : id + 1)
                             : named == Named::Same ? id
                                                    : 0;
        c.onFrameReceived(v2::ControlFrame::makeFileCancel("K2DEF", "W1ABC", wire).serialize());
        if (named == Named::Other) {
            CHECK(ConnectionAdaptiveTestAccess::fileControllerSending(c) && failed == 0,
                  "a FILE_CANCEL naming another transfer must leave the file in flight alone");
            // Our own cancel names the transfer on the air.
            tx.clear();
            c.cancelFileTransfer();
            bool named_on_air = false;
            for (const auto& f : tx) {
                const auto cf = v2::ControlFrame::deserialize(f);
                if (cf && cf->type == v2::FrameType::FILE_CANCEL) named_on_air = cf->fileCancelTransferId() == id;
            }
            CHECK(named_on_air, "our FILE_CANCEL must name the transfer it cancels");
        } else {
            CHECK(!ConnectionAdaptiveTestAccess::fileControllerSending(c) && failed == 1,
                  "a FILE_CANCEL naming the file in flight (or naming none) must cancel it");
        }
    }
}

void test_same_epoch_rebase_preserves_multiwindow_message_prefix() {
    Connection receiver;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        receiver, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    std::vector<std::string> messages;
    receiver.setMessageReceivedCallback(
        [&](const std::string& text) { messages.push_back(text); });
    receiver.setTransmitCallback([](const Bytes&) {});

    auto inject = [&](uint16_t seq, const Bytes& payload, bool more) {
        auto frame = v2::makeFixedDataFrame(
            "K2DEF", "W1ABC", seq, payload, CodeRate::R2_3);
        frame.flags = static_cast<uint8_t>(
            frame.flags | v2::Flags::EPOCH_REBASE | v2::epochToFlags(0) |
            (more ? v2::Flags::MORE_FRAG : v2::Flags::FINAL));
        receiver.onFrameReceived(frame.serialize());
    };

    // Stop-and-wait/window-drain traffic can create each next fragment at the
    // current TX base, so every fragment legitimately carries EPOCH_REBASE in
    // the SAME epoch. None of those window boundaries is a logical-message reset.
    // The object identity rides the FIRST fragment only.
    inject(0, Bytes{static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 1, 'A'},
           true);
    inject(1, Bytes{'B'}, true);
    inject(2, Bytes{'C'}, false);
    CHECK(messages.size() == 1 && messages.front() == "ABC" &&
              ConnectionAdaptiveTestAccess::rxReassemblyBytes(receiver) == 0,
          "same-epoch rebase boundaries must preserve the complete message prefix");
}

void test_move_epoch_rebase_drops_stale_message_prefix() {
    Connection receiver;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        receiver, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    std::vector<std::string> messages;
    receiver.setMessageReceivedCallback(
        [&](const std::string& text) { messages.push_back(text); });
    receiver.setTransmitCallback([](const Bytes&) {});

    const uint8_t kObjectType =
        static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT);
    auto old_fragment = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 0, Bytes{kObjectType, 4, 'O', 'L', 'D', '-'},
        CodeRate::R2_3);
    old_fragment.flags = static_cast<uint8_t>(
        old_fragment.flags | v2::Flags::EPOCH_REBASE | v2::Flags::MORE_FRAG |
        v2::epochToFlags(0));
    receiver.onFrameReceived(old_fragment.serialize());
    CHECK(messages.empty() &&
              ConnectionAdaptiveTestAccess::rxReassemblyBytes(receiver) == 6,
          "old-era prefix must be buffered but not delivered");

    auto new_message = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 1, Bytes{kObjectType, 5, 'N', 'E', 'W'}, CodeRate::R2_3);
    new_message.flags = static_cast<uint8_t>(
        new_message.flags | v2::Flags::EPOCH_REBASE | v2::Flags::FINAL |
        v2::epochToFlags(1));
    receiver.onFrameReceived(new_message.serialize());

    CHECK(messages.size() == 1 && messages.front() == "NEW" &&
              ConnectionAdaptiveTestAccess::rxReassemblyBytes(receiver) == 0,
          "new-era message must deliver without contamination from the abandoned prefix");

    // Belt and braces on the same failure mode: if the stale prefix were NOT
    // dropped, the stitched object would start with the old era's bytes and no
    // longer parse as a message object. Prove that case is refused rather than
    // handed to the operator as content.
    auto stitched = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 2, Bytes{'O', 'L', 'D', '-', kObjectType, 6, 'X'},
        CodeRate::R2_3);
    stitched.flags = static_cast<uint8_t>(stitched.flags | v2::Flags::FINAL);
    receiver.onFrameReceived(stitched.serialize());
    CHECK(messages.size() == 1,
          "a payload with no valid message discriminator must never be delivered as text");
}

void test_authority_climb_prices_the_real_file_tail() {
    const uint8_t qpsk_r23 = kRungIdxQpskR23;
    const uint8_t psk8_r23 = kRungIdxQam8R23;

    // Derive the boundary from the same post-ACK target profile used in production.
    // The receiver prices after including the just-decoded clean group, while sender
    // round accounting commits that same evidence later in the ACK callback.  Start at
    // one clean group and require the guard plus actual refill to see the resulting
    // streak=2 escalated target geometry.  This generalizes final_default_07: the
    // selector priced a full 8PSK group but only three physical tail frames existed.
    constexpr int kPreAckCleanStreak = 1;
    constexpr int kPostAckCleanStreak = 2;
    Connection shape;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        shape, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    const size_t target_chunk =
        ConnectionAdaptiveTestAccess::targetProfileChunkBytes(
            shape, Modulation::QAM8, CodeRate::R2_3);
    const size_t target_group =
        ConnectionAdaptiveTestAccess::targetProfileBurstFrames(
            shape, Modulation::QAM8, CodeRate::R2_3,
            kPostAckCleanStreak);
    CHECK(target_chunk > 0 && target_group >= 2,
          "8PSK target geometry must expose a real multi-frame burst boundary");

    // N-1 target frames are a different, shorter counterfactual than the full-cycle
    // geometry the latent argmax priced.  HOLD must emit neither descriptor DATA nor
    // a legacy MODE_CHANGE, and it must remain re-evaluable (no authority dedup latch).
    Connection short_tail;
    int short_controls = 0;
    int short_bursts = 0;
    short_tail.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) ++short_controls;
    });
    short_tail.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) { ++short_bursts; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        short_tail, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(
        short_tail, kPreAckCleanStreak);
    TempPayloadFile short_payload(
        "authority_short_tail", target_chunk * (target_group - 1));
    ConnectionAdaptiveTestAccess::startFile(short_tail, short_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(short_tail),
          "short-tail fixture must retire FILE_START before pricing DATA frames");
    CHECK(!ConnectionAdaptiveTestAccess::authorityClimbHasSufficientPayload(
              short_tail, Modulation::QAM8, CodeRate::R2_3,
              kPostAckCleanStreak),
          "N-1 prospective target frames must fail the full-group price invariant");
    // The commanded 8PSK R2/3 group would outlast the tail, but QPSK R3/4 (between the
    // current QPSK R2/3 and the command, at least as reliable) fills a whole group of its own
    // from the same tail: the sender climbs part-way instead of holding.
    CHECK(ConnectionAdaptiveTestAccess::authorityClimbHasSufficientPayload(
              short_tail, Modulation::QPSK, CodeRate::R3_4, kPostAckCleanStreak),
          "fixture: the same tail fills a QPSK R3/4 group");
    ConnectionAdaptiveTestAccess::obeyAuthorityAtCleanAckBoundary(
        short_tail, psk8_r23);
    CHECK(short_tail.getDataModulation() == Modulation::QPSK &&
              short_tail.getDataCodeRate() == CodeRate::R3_4 &&
              !ConnectionAdaptiveTestAccess::modeChangePending(short_tail) &&
              short_tail.getStats().descriptor_mode_switches == 1 && short_controls == 0 &&
              ConnectionAdaptiveTestAccess::txAuthorityLastObeyed(short_tail) ==
                  kRungIdxQpskR34,
          "short tail: climb to the highest rung below the command that fills a whole group "
          "(QPSK R3/4), by descriptor, never past it");

    // A tail too short for any rung between the current one and the command: a real HOLD,
    // with neither descriptor DATA at a new rung nor a MODE_CHANGE, and no dedup latch.
    Connection tiny_tail;
    int tiny_controls = 0;
    tiny_tail.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) ++tiny_controls;
    });
    tiny_tail.setTransmitBurstCallback([](const std::vector<Bytes>&, uint16_t, uint8_t) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        tiny_tail, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(tiny_tail, kPreAckCleanStreak);
    TempPayloadFile tiny_payload("authority_tiny_tail", target_chunk);
    ConnectionAdaptiveTestAccess::startFile(tiny_tail, tiny_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(tiny_tail),
          "tiny-tail fixture must retire FILE_START before pricing DATA frames");
    CHECK(!ConnectionAdaptiveTestAccess::authorityClimbHasSufficientPayload(
              tiny_tail, Modulation::QPSK, CodeRate::R3_4, kPostAckCleanStreak),
          "fixture: one frame of tail fills no intermediate group");
    ConnectionAdaptiveTestAccess::obeyAuthorityAtCleanAckBoundary(tiny_tail, psk8_r23);
    CHECK(tiny_tail.getDataModulation() == Modulation::QPSK &&
              tiny_tail.getDataCodeRate() == CodeRate::R2_3 &&
              !ConnectionAdaptiveTestAccess::modeChangePending(tiny_tail) &&
              tiny_tail.getStats().descriptor_mode_switches == 0 && tiny_controls == 0 &&
              ConnectionAdaptiveTestAccess::txAuthorityLastObeyed(tiny_tail) != psk8_r23,
          "a tail no intermediate rung can fill holds: no switch egress, no dedup latch");

    // Exactly one complete target group still permits the normal descriptor climb.
    Connection full_group;
    int full_group_bursts = 0;
    size_t full_group_burst_size = 0;
    full_group.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            ++full_group_bursts;
            full_group_burst_size = frames.size();
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        full_group, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(
        full_group, kPreAckCleanStreak);
    TempPayloadFile full_payload(
        "authority_full_group", target_chunk * target_group);
    ConnectionAdaptiveTestAccess::startFile(full_group, full_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(full_group),
          "full-group fixture must retire FILE_START before pricing DATA frames");
    CHECK(ConnectionAdaptiveTestAccess::authorityClimbHasSufficientPayload(
              full_group, Modulation::QAM8, CodeRate::R2_3,
              kPostAckCleanStreak),
          "N prospective target frames must meet the full-group price invariant");
    ConnectionAdaptiveTestAccess::obeyAuthorityAtCleanAckBoundary(
        full_group, psk8_r23);
    CHECK(full_group.getDataModulation() == Modulation::QAM8 &&
              !ConnectionAdaptiveTestAccess::modeChangePending(full_group) &&
              full_group.getStats().descriptor_mode_switches == 1 &&
              full_group_bursts == 1 &&
              full_group_burst_size == target_group &&
              ConnectionAdaptiveTestAccess::txAuthorityLastObeyed(full_group) ==
                  psk8_r23,
          "a complete mid-file target group must climb and emit the exact physical "
          "group that was priced");

    // The hold sits before both commit transports.  Descriptor-disabled operation
    // must not reinterpret tryDescriptorModeSwitch(false) as permission to pay a
    // legacy MODE_CHANGE for the same unprofitable tail.
    Connection legacy_tail;
    int legacy_controls = 0;
    legacy_tail.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) ++legacy_controls;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        legacy_tail, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(
        legacy_tail, kPreAckCleanStreak);
    TempPayloadFile legacy_payload(
        "authority_legacy_tail", target_chunk * (target_group - 1));
    ConnectionAdaptiveTestAccess::startFile(legacy_tail, legacy_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(legacy_tail),
          "legacy-tail fixture must retire FILE_START before pricing DATA frames");
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(
        legacy_tail, psk8_r23, /*accepted_clean_round=*/true);
    CHECK(legacy_tail.getDataModulation() == Modulation::QPSK &&
              !ConnectionAdaptiveTestAccess::modeChangePending(legacy_tail) &&
              legacy_controls == 0,
          "descriptor-disabled short-tail hold must not fall through to MODE_CHANGE");

    // Reliability is asymmetric: a DOWN command may be the only way to recover a
    // failed FINAL-bearing member, so even a one-frame tail must bypass the UP-only
    // economic guard and enter the synchronized fallback when no descriptor can ride.
    Connection down_tail;
    int down_controls = 0;
    down_tail.setTransmitCallback([&](const Bytes& b) {
        const auto h = v2::parseHeader(b);
        if (h.valid && h.is_control) ++down_controls;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        down_tail, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QAM8);
    TempPayloadFile down_payload("authority_down_tail", 64);
    ConnectionAdaptiveTestAccess::startFile(down_tail, down_payload.path);
    CHECK(ConnectionAdaptiveTestAccess::retireFileMetadata(down_tail),
          "down-tail fixture must retire FILE_START before its one-frame DATA tail");
    ConnectionAdaptiveTestAccess::maybeObeyAuthorityCommand(down_tail, qpsk_r23);
    CHECK(ConnectionAdaptiveTestAccess::modeChangePending(down_tail) &&
              down_tail.getDataModulation() == Modulation::QAM8 &&
              down_controls == 1,
          "short-tail reliability demotion must bypass the climb price guard");
}

void test_timeout_batch_waits_for_post_tick_flush_and_discards_obsolete_geometry() {
    Connection committed;
    int committed_bursts = 0;
    int committed_standalone = 0;
    int committed_ack_arms = 0;
    std::vector<Bytes> committed_frames;
    committed.setTransmitCallback(
        [&](const Bytes& frame) {
            ++committed_standalone;
            committed_frames.push_back(frame);
        });
    committed.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) {
            ++committed_bursts;
        });
    committed.setArmToneBurstAckMonitorCallback(
        [&](uint32_t) { ++committed_ack_arms; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        committed, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(committed);
    ConnectionAdaptiveTestAccess::setArqMaxRetries(committed, 3);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              committed, Bytes{0x31}, v2::Flags::FINAL),
          "commit fixture should seed one live DATA identity");
    CHECK(committed_standalone == 1,
          "initial DATA should leave through the standalone callback");
    // Re-arm the exact identity to a deterministic one-tick deadline, then discard
    // initial-egress observations so only the timeout transaction is measured.
    const Bytes committed_identity = committed_frames.front();
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              committed, {committed_identity}, 1) == 1,
          "commit fixture should rearm the exact serialized identity");
    committed_bursts = 0;
    committed_standalone = 0;
    committed_ack_arms = 0;
    committed_frames.clear();
    committed.tick(1);
    CHECK(ConnectionAdaptiveTestAccess::stagedArqTimeoutFrames(committed) == 0 &&
              committed_bursts == 1 && committed_standalone == 0 &&
              committed_ack_arms == 1,
          "unchanged geometry should commit exactly one timeout egress (a silent singleton "
          "above the bottom rung leaves as a padded two-frame group, BUG-LATENT-CRATER-ONE-RUNG)");
    CHECK(committed.getStats().arq.timeouts == 1 &&
              committed.getStats().arq.retransmissions_timeout == 1 &&
              ConnectionAdaptiveTestAccess::arqMaxInFlightRetryCount(committed) == 1,
          "committed timeout egress must consume exactly one retry transaction");

    Connection obsolete;
    int obsolete_physical_tx = 0;
    int obsolete_ack_arms = 0;
    std::vector<Bytes> obsolete_frames;
    obsolete.setTransmitCallback(
        [&](const Bytes& frame) {
            ++obsolete_physical_tx;
            obsolete_frames.push_back(frame);
        });
    obsolete.setTransmitBurstCallback(
        [&](const std::vector<Bytes>&, uint16_t, uint8_t) {
            ++obsolete_physical_tx;
        });
    obsolete.setArmToneBurstAckMonitorCallback(
        [&](uint32_t) { ++obsolete_ack_arms; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        obsolete, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(obsolete);
    // max_retries=1 is the sharp edge: the old pre-transaction implementation
    // terminal-failed inside ARQ::tick before Connection could discard the batch.
    ConnectionAdaptiveTestAccess::setArqMaxRetries(obsolete, 1);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              obsolete, Bytes{0x41}, v2::Flags::FINAL),
          "obsolete fixture should seed one live DATA identity");
    const Bytes obsolete_identity = obsolete_frames.front();
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              obsolete, {obsolete_identity}, 1) == 1,
          "obsolete fixture should rearm the exact serialized identity");
    obsolete_physical_tx = 0;
    obsolete_ack_arms = 0;
    obsolete_frames.clear();
    ConnectionAdaptiveTestAccess::markModeChangePending(obsolete);
    obsolete.tick(1);
    CHECK(ConnectionAdaptiveTestAccess::stagedArqTimeoutFrames(obsolete) == 0,
          "obsolete staged batch should be consumed by the discard path");
    CHECK(obsolete_physical_tx == 0 && obsolete_ack_arms == 0,
          "mode/geometry transition must discard old-rung timeout egress completely");
    CHECK(obsolete.getStats().arq.timeouts == 1 &&
              obsolete.getStats().arq.retransmissions == 0 &&
              obsolete.getStats().arq.failed == 0 &&
              ConnectionAdaptiveTestAccess::arqMaxInFlightRetryCount(obsolete) == 0 &&
              ConnectionAdaptiveTestAccess::arqInFlightBytes(obsolete) > 0,
          "discard must preserve retry budget and cannot terminal-fail a live identity");

    // The canceled intent is transition-suspended, not merely reset to another scalar
    // RTO: a long tick inside the same MODE_CHANGE must remain completely inert.
    obsolete.tick(1000);
    CHECK(obsolete_physical_tx == 0 && obsolete_ack_arms == 0 &&
              obsolete.getStats().arq.timeouts == 1 &&
              obsolete.getStats().arq.retransmissions == 0 &&
              obsolete.getStats().arq.failed == 0,
          "pending MODE_CHANGE must not repeatedly regenerate or consume canceled intents");
}

void test_silent_singleton_resend_carries_descriptor() {
    // BUG-LATENT-CRATER-ONE-RUNG: a lone frame resent after a silent round goes out as a
    // two-frame group (frame + addressed-away pad), so the receiver hears a descriptor and can
    // grade the crater; at the bottom coherent rung it stays a singleton (silence feeds the
    // down-crossing there).
    for (const bool bottom : {false, true}) {
        Connection c;
        std::vector<Bytes> singles;
        std::vector<std::vector<Bytes>> bursts;
        c.setTransmitCallback([&](const Bytes& frame) { singles.push_back(frame); });
        c.setTransmitBurstCallback(
            [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) { bursts.push_back(frames); });
        const CodeRate rate = bottom ? CodeRate::R1_4 : CodeRate::R2_3;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, rate, 8.0f, 0.30f, Modulation::QPSK);
        ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 4);
        CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes{0x51}, v2::Flags::FINAL),
              "silent-singleton fixture should seed one live DATA identity");
        CHECK(singles.size() == 1 && bursts.empty(),
              "the first round of one frame is a descriptor-less singleton");
        const std::vector<Bytes> identity = singles;
        singles.clear();
        ConnectionAdaptiveTestAccess::stageArqTimeoutBatch(c, identity);
        ConnectionAdaptiveTestAccess::flushStagedArqTimeoutBatch(c);
        if (bottom) {
            CHECK(singles.size() == 1 && bursts.empty(),
                  "at QPSK R1/4 the timeout resend stays one frame");
        } else {
            CHECK(bursts.size() == 1 && bursts.front().size() == 2 && singles.empty(),
                  "above the bottom rung the timeout resend is a two-frame group");
            if (bursts.size() == 1 && bursts.front().size() == 2) {
                const auto first = v2::parseHeader(bursts.front()[0]);
                const auto pad = v2::parseHeader(bursts.front()[1]);
                CHECK(first.valid && !v2::isOFDMBurstPadHeader(first) &&
                          pad.valid && v2::isOFDMBurstPadHeader(pad),
                      "the group is the live frame followed by the addressed-away pad");
            }
        }
    }
}

void test_timeout_repair_batch_is_capped_before_retry_commit() {
    Connection c;
    std::vector<Bytes> initial_frames;
    std::vector<size_t> repair_sizes;
    std::vector<uint8_t> repair_reasons;
    c.setTransmitCallback(
        [&](const Bytes& frame) { initial_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t reason) {
            repair_sizes.push_back(frames.size());
            repair_reasons.push_back(reason);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QAM8);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        c, Modulation::QAM8, CodeRate::R2_3, /*logical_cw=*/12);
    ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 4);

    for (size_t i = 0; i < 8; ++i) {
        CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
                  c, Bytes{static_cast<uint8_t>(0x60 + i)},
                  i == 7 ? v2::Flags::FINAL : v2::Flags::MORE_FRAG),
              "timeout-cap fixture should seed all eight live identities");
    }
    CHECK(initial_frames.size() == 8,
          "timeout-cap fixture must retain the exact eight serialized identities");

    // A no-callback RTO is itself a zero-progress outcome, so it resets the
    // clean streak before pricing its reliability burst. The base full-anchor
    // ceiling is N4; only those four may spend retry budget in this round.
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(c, 2);
    ConnectionAdaptiveTestAccess::stageArqTimeoutBatch(c, initial_frames);
    CHECK(ConnectionAdaptiveTestAccess::stagedArqTimeoutFrames(c) == 8,
          "all eight timeout intents must stage before the physical cap is applied");
    ConnectionAdaptiveTestAccess::flushStagedArqTimeoutBatch(c);

    CHECK(repair_sizes.size() == 1 && repair_sizes.front() == 4 &&
              repair_reasons.front() == Connection::kAnchorReasonResend,
          "an N8 timeout must emit one base-ceiling N4 full-anchor repair");
    CHECK(c.getStats().arq.retransmissions_timeout == 4 &&
              ConnectionAdaptiveTestAccess::arqMaxInFlightRetryCount(c) == 1 &&
              ConnectionAdaptiveTestAccess::arqInFlightBytes(c) > 0,
          "overflow intents must remain live without consuming retry budget");
}

void test_arq_control_feedback_does_not_arm_data_ack_monitor() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<uint32_t> ack_monitor_windows;
    size_t tone_acks = 0;
    c.setTransmitCallback(
        [&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback([&](const ToneBurstAckPayload&) { ++tone_acks; });
    c.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { ack_monitor_windows.push_back(window_ms); });

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    // A FINAL frame past a hole: the receiver answers with one tone ACK (the hole in its
    // bitmap) and no control frame. Its own ACK must not replace/extend a sender's DATA
    // listen window.
    auto final_out_of_order = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 1, Bytes{0x42}, CodeRate::R2_3);
    final_out_of_order.flags |= v2::Flags::FINAL;
    c.onFrameReceived(final_out_of_order.serialize());

    CHECK(tone_acks == 1, "a final gap is answered by one tone ACK");
    CHECK(transmitted.empty(), "a final gap queues no control frame (no frame NACK, no SACK frame)");
    CHECK(ack_monitor_windows.empty(),
          "ARQ ACK feedback must not arm the DATA tone-ACK monitor");
}

void test_data_ack_monitor_arms_before_synchronous_transport_callback() {
    Connection c;
    std::vector<std::string> callback_order;
    std::vector<uint32_t> ack_monitor_windows;
    bool synchronous_ack_consumed = false;
    size_t data_tx_count = 0;

    c.setArmToneBurstAckMonitorCallback([&](uint32_t window_ms) {
        callback_order.push_back("arm");
        ack_monitor_windows.push_back(window_ms);
    });
    c.setTransmitCallback([&](const Bytes& frame) {
        const auto data = v2::DataFrame::deserialize(frame);
        if (!data) return;
        ++data_tx_count;
        callback_order.push_back("tx");

        ToneBurstAckDetection ack;
        ack.payload.group_seq = static_cast<uint8_t>(data->seq & 0x3F);
        ack.payload.frame_mask = 0;
        ack.payload.rate_hint = 7;
        ack.payload.type = AckType::Ack;
        ack.payload.move_epoch = 0;
        ack.payload.rung_cmd = kRungCmdNone;
        synchronous_ack_consumed = c.onToneBurstAck(ack);
    });

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              c, Bytes{0x51, 0x52}, v2::Flags::FINAL),
          "standalone DATA should enter the ARQ sender");
    CHECK(data_tx_count == 1 && synchronous_ack_consumed,
          "transport callback should synchronously loop one valid tone ACK");
    CHECK(callback_order.size() == 2 && callback_order[0] == "arm" &&
              callback_order[1] == "tx",
          "DATA ACK monitor must arm before handing DATA to a synchronous transport");
    CHECK(ack_monitor_windows.size() == 1,
          "synchronous ACK must not leave a second stale monitor arm after transport returns");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "synchronous cumulative ACK should retire the transmitted DATA identity");
}

// BUG-CONTROL-ACK-RETIRES-DATA: a control ACK frame (a MODE_CHANGE's late duplicate re-ACK, seq 1,
// 2, ...: the same small numbers as the session's first DATA seqs) is not a data ACK. Data ACKs are
// tone bursts; the ARQ must never read a control frame's seq as a cumulative data base.
void test_control_ack_frame_does_not_retire_data() {
    Connection c;
    c.setTransmitCallback([](const Bytes&) {});
    c.setTransmitToneBurstAckCallback([](const ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    for (uint8_t i = 0; i < 3; ++i) {
        CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
                  c, Bytes{static_cast<uint8_t>(0x60 + i)}, v2::Flags::MORE_FRAG),
              "DATA should enter the ARQ sender");
    }
    const size_t in_flight = ConnectionAdaptiveTestAccess::arqInFlightBytes(c);
    CHECK(in_flight > 0, "precondition: DATA seqs 0..2 in flight");

    // The peer's duplicate re-ACK of MODE_CHANGE seq 1, arriving after the change committed.
    c.onFrameReceived(v2::ControlFrame::makeAck("K2DEF", "W1ABC", 1).serialize());

    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == in_flight,
          "a control ACK frame must not retire DATA seqs 0..1 that the peer never acknowledged");
}

void test_full_repair_timing_uses_encoder_samples_and_respects_ceiling() {
    constexpr Modulation kMod = Modulation::QAM8;
    constexpr CodeRate kRate = CodeRate::R2_3;
    constexpr int kCW = 12;

    auto frames = [=](size_t count) {
        std::vector<Bytes> result;
        result.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            result.push_back(v2::makeFixedDataFrame(
                "W1ABC", "K2DEF", static_cast<uint16_t>(i), Bytes{0x5A},
                kRate, kCW).serialize());
        }
        return result;
    };

    Connection adaptive;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        adaptive, kRate, 20.0f, 0.30f, kMod);
    ConnectionAdaptiveTestAccess::setDataGeometry(
        adaptive, kMod, kRate, kCW);

    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(adaptive, 0);
    CHECK(ConnectionAdaptiveTestAccess::burstFrameBudget(adaptive) == 5 &&
              ConnectionAdaptiveTestAccess::burstFrameBudget(
                  adaptive, /*force_full_group_start=*/true) == 4,
          "base ceiling must retain light N5 but cap a full-anchor repair at N4");

    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(adaptive, 2);
    CHECK(ConnectionAdaptiveTestAccess::burstFrameBudget(adaptive) == 8 &&
              ConnectionAdaptiveTestAccess::burstFrameBudget(
                  adaptive, /*force_full_group_start=*/true) == 7,
          "two trusted clean groups must retain light N8 but cap full repair at N7");

    const auto n5 = frames(5);
    const auto n8 = frames(8);
    CHECK(ConnectionAdaptiveTestAccess::physicalRoundKeyedSamples(
              adaptive, n5, false) == 374080 &&
              ConnectionAdaptiveTestAccess::physicalRoundKeyedSamples(
                  adaptive, n5, true) == 431680,
          "N5 light/full keyed durations must match emitted 48-kHz sample geometry");
    CHECK(ConnectionAdaptiveTestAccess::physicalRoundKeyedSamples(
              adaptive, n8, false) == 552160 &&
              ConnectionAdaptiveTestAccess::physicalRoundKeyedSamples(
                  adaptive, n8, true) == 609760,
          "N8 light/full keyed durations must match emitted 48-kHz sample geometry");
    CHECK(ConnectionAdaptiveTestAccess::physicalRoundTimeout(
              adaptive, n5, false) ==
              ConnectionAdaptiveTestAccess::physicalRoundTimeout(
                  adaptive, n5, true),
          "full-anchor airtime must replace the normal reliability reserve, not "
          "double-charge the ACK response deadline");

    Connection pinned;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        pinned, kRate, 20.0f, 0.30f, kMod);
    ConnectionAdaptiveTestAccess::setDataGeometry(pinned, kMod, kRate, kCW);
    ConnectionAdaptiveTestAccess::setBurstCleanGroupStreak(pinned, 2);
    ConnectionAdaptiveTestAccess::setAutomaticRateAllowed(pinned, false);
    CHECK(ConnectionAdaptiveTestAccess::burstFrameBudget(pinned) == 5 &&
              ConnectionAdaptiveTestAccess::burstFrameBudget(
                  pinned, /*force_full_group_start=*/true) == 4,
          "operator-pinned 8PSK must not reinterpret two clean groups as N8 evidence");
}

// A file is burst groups of session-geometry frames on every OFDM channel. Until 2026-12-04 a
// small file (<= 2300 bytes on the wire) started near-AWGN (fading < 0.15, selection SNR >= 25 dB,
// the retired isNearAwgnOFDM)
// with the data rate at R2/3 or above left as ONE variable-length DATA frame (the "single OFDM
// block" route): no gate ever ran it, a block of more than 16 codewords needed its own sequential
// LDPC decode on the receiver, and a block of 16 or fewer went on the compact turbo path at its own
// codeword count while the receiver decodes at the session's.
void test_small_near_awgn_file_goes_in_burst_groups() {
    constexpr float kFading = 0.0f;
    constexpr float kSnrDb = 30.0f;
    CHECK(kFading < kFadingAwgnMax && kSnrDb >= 25.0f,
          "fixture must sit on a near-AWGN OFDM channel (AWGN class, >= 25 dB)");
    // One file whose old single block fit in one fixed frame's codewords, one that did not.
    for (const size_t file_bytes : {size_t{64}, size_t{2048}}) {
        for (const CodeRate rate : {CodeRate::R2_3, CodeRate::R3_4}) {
            Connection c;
            std::vector<Bytes> standalone;
            std::vector<std::vector<Bytes>> bursts;
            c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
            c.setTransmitBurstCallback(
                [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
                    bursts.push_back(frames);
                });
            ConnectionAdaptiveTestAccess::makeConnectedOFDM(
                c, rate, kSnrDb, kFading, Modulation::QPSK);
            ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

            // Incompressible bytes, so the file's wire size is its size.
            ultra::test::TempDir dir("near_awgn_small_file");
            CHECK(dir.valid(), "temp directory must be created");
            const auto path = dir.path() / "small.bin";
            {
                std::ofstream out(path, std::ios::binary);
                uint32_t x = 0x2545F491u;
                for (size_t i = 0; i < file_bytes; ++i) {
                    x = x * 1664525u + 1013904223u;
                    out.put(static_cast<char>(x >> 24));
                }
            }
            CHECK(c.sendFile(path.string()), "the small file must enter the sender");

            for (const auto& frame : standalone) {
                const auto header = v2::parseHeader(frame);
                CHECK(!(header.valid && !header.is_control),
                      "a file's DATA must never leave as one standalone frame");
            }
            CHECK(!bursts.empty(), "the small file must leave as a burst group");
            const int session_cw = ConnectionAdaptiveTestAccess::dataFrameCWCount(c);
            bool first_data = true;
            for (const auto& group : bursts) {
                CHECK(group.size() >= 2, "a burst group carries a descriptor and two or more frames");
                for (const auto& frame : group) {
                    const auto header = v2::parseHeader(frame);
                    if (!header.valid || header.is_control) continue;
                    CHECK(header.total_cw == session_cw,
                          "every DATA frame of the file is a session-geometry fixed frame");
                    if (first_data) {
                        const auto data = v2::DataFrame::deserialize(frame);
                        CHECK(data && !data->payload.empty() &&
                                  data->payload[0] ==
                                      static_cast<uint8_t>(PayloadType::FILE_START),
                              "the file opens with FILE_START, not a single block");
                        first_data = false;
                    }
                }
            }
        }
    }
}

void test_narrow_ofdm_keeps_its_waveform_specific_timeout() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<uint32_t> ack_monitor_windows;
    c.setTransmitCallback(
        [&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { ack_monitor_windows.push_back(window_ms); });
    ConnectionAdaptiveTestAccess::makeConnectedNarrowOFDM(c);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const uint32_t narrow_timeout =
        ConnectionAdaptiveTestAccess::arqAckTimeout(c);
    // This is the erroneous deadline the wide-only exact-round path used to install.
    const uint32_t wrong_wide_timeout =
        ConnectionAdaptiveTestAccess::unifiedBurstTimeout(c, 1);
    CHECK(wrong_wide_timeout < narrow_timeout,
          "fixture must expose the premature wide-vs-narrow timeout gap");

    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              c, Bytes{0x4E, 0x42}, v2::Flags::FINAL),
          "narrow DATA should enter the ARQ sender");
    CHECK(transmitted.size() == 1,
          "narrow singleton should produce one physical frame");
    CHECK(ConnectionAdaptiveTestAccess::physicalRoundTimeout(c, transmitted) == 0,
          "wide physical-round timing must be out of scope for OFDM_NARROW");
    CHECK(ack_monitor_windows.size() == 1 &&
              ack_monitor_windows.front() ==
                  std::max<uint32_t>(8000u, narrow_timeout),
          "narrow singleton monitor must retain the narrow policy timeout");

    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    c.tick(wrong_wide_timeout);
    CHECK(transmitted.size() == 1 && c.getStats().arq.timeouts == 0,
          "narrow DATA must not retry at the shorter wide-only deadline");
    c.tick(narrow_timeout - wrong_wide_timeout - 1);
    CHECK(transmitted.size() == 1 && c.getStats().arq.timeouts == 0,
          "narrow DATA must remain live until its waveform-specific deadline");
    c.tick(1);
    CHECK(transmitted.size() == 2 && c.getStats().arq.timeouts == 1,
          "narrow DATA should retry exactly at its own policy deadline");
}

void test_mcdpsk_data_arms_one_waveform_specific_monitor_per_physical_turn() {
    Connection grouped;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<uint32_t> grouped_monitor_windows;
    grouped.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    grouped.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { grouped_monitor_windows.push_back(window_ms); });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(grouped);
    const uint32_t grouped_timeout =
        ConnectionAdaptiveTestAccess::arqAckTimeout(grouped);

    TempPayloadFile payload("mcdpsk_group_monitor", 64);
    CHECK(payload.dir.valid() && !payload.path.empty(),
          "MC-DPSK monitor fixture should be created");
    CHECK(grouped.sendFile(payload.path),
          "MC-DPSK file should enter the grouped sender");
    CHECK(bursts.size() == 1 && bursts.front().size() >= 2,
          "MC-DPSK fixture should emit one multi-frame physical group");
    CHECK(grouped_monitor_windows.size() == 1 &&
              grouped_monitor_windows.front() ==
                  std::max<uint32_t>(8000u, grouped_timeout),
          "MC-DPSK group must arm exactly once for its waveform-specific RTT");

    Connection singleton;
    std::vector<Bytes> standalone;
    std::vector<uint32_t> singleton_monitor_windows;
    singleton.setTransmitCallback(
        [&](const Bytes& frame) { standalone.push_back(frame); });
    singleton.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { singleton_monitor_windows.push_back(window_ms); });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(singleton);
    const uint32_t singleton_timeout =
        ConnectionAdaptiveTestAccess::arqAckTimeout(singleton);
    CHECK(ConnectionAdaptiveTestAccess::sendMcDpskData(
              singleton, Bytes{0x4D, 0x43}, v2::Flags::FINAL),
          "MC-DPSK singleton DATA should enter the ARQ sender");
    CHECK(standalone.size() == 1 && singleton_monitor_windows.size() == 1,
          "MC-DPSK singleton should transmit and arm exactly once");
    CHECK(singleton_monitor_windows.front() ==
              std::max<uint32_t>(8000u, singleton_timeout),
          "MC-DPSK singleton monitor must retain the waveform-specific RTT");
}

// BUG-MCDPSK-TAIL-LOST-NO-ACK, sender side: an MC-DPSK tone ACK that answers the last round (it
// acknowledges a frame that round carried for the first time) shows the round's unacknowledged
// frames lost - the next turn resends them ahead of new data, as OFDM does, instead of waiting out
// their RTO. A repeat of that ACK answers no round on the air and repairs nothing (no storm).
void test_mcdpsk_ack_answering_the_round_repairs_its_lost_tail() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone;
    c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) { bursts.push_back(frames); });
    c.setTransmitToneBurstAckCallback([](const ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);

    TempPayloadFile payload("mcdpsk_tail_repair", 4096);
    CHECK(payload.dir.valid() && !payload.path.empty(), "tail repair fixture: file created");
    CHECK(c.sendFile(payload.path) && bursts.size() == 1 && bursts.front().size() >= 2,
          "tail repair fixture: the file's first MC-DPSK round is a multi-frame group");
    if (bursts.size() != 1 || bursts.front().size() < 2) return;
    auto seqs_of = [](const std::vector<Bytes>& frames) {
        std::vector<uint16_t> s;
        for (const auto& f : frames) {
            const auto h = v2::parseHeader(f);
            if (h.valid && !h.is_control) s.push_back(h.seq);
        }
        return s;
    };
    const auto round1 = seqs_of(bursts.front());
    const uint16_t lost_tail = round1.back();

    // The receiver decoded every frame but the last: cumulative ACK through the one before it.
    ToneBurstAckDetection ack;
    ack.payload.group_seq = static_cast<uint8_t>((lost_tail - 1) & 0x3F);
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 0;
    ack.payload.type = AckType::Ack;
    ack.payload.rung_cmd = kRungCmdNone;
    ack.payload.move_epoch = ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c);
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack), "tail repair: the round's ACK is accepted");
    // The turn's round: a group, or one frame alone (a window of two leaves room for one).
    std::vector<uint16_t> round2;
    for (size_t i = 1; i < bursts.size(); ++i) {
        const auto s = seqs_of(bursts[i]);
        round2.insert(round2.end(), s.begin(), s.end());
    }
    for (uint16_t s : seqs_of(standalone)) round2.push_back(s);
    CHECK(!round2.empty(), "tail repair: the ACK's turn sends the next round");
    CHECK(!round2.empty() && round2.front() == lost_tail,
          "tail repair: the lost tail leads the next round instead of waiting for its RTO");
    CHECK(std::count(round2.begin(), round2.end(), lost_tail) == 1,
          "tail repair: the lost tail is resent once");
    for (uint16_t s : round1) {
        if (s != lost_tail) {
            CHECK(std::find(round2.begin(), round2.end(), s) == round2.end(),
                  "tail repair: no frame the receiver acknowledged is resent");
        }
    }
    const size_t bursts_after_repair = bursts.size();
    const size_t standalone_after_repair = standalone.size();

    // A repeat of the same ACK (a diversity copy, or a keepalive re-confirm) acknowledges nothing
    // the round on the air carried: it repairs nothing.
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    c.onToneBurstAck(ack);
    size_t resent_again = 0;
    auto count_resent = [&](const std::vector<uint16_t>& s) {
        for (uint16_t q : s) {
            if (std::find(round2.begin(), round2.end(), q) != round2.end()) ++resent_again;
        }
    };
    for (size_t i = bursts_after_repair; i < bursts.size(); ++i) count_resent(seqs_of(bursts[i]));
    count_resent(seqs_of(std::vector<Bytes>(standalone.begin() +
                                                static_cast<std::ptrdiff_t>(standalone_after_repair),
                                            standalone.end())));
    CHECK(resent_again == 0,
          "tail repair: a repeated ACK of the previous round resends nothing of the round on the air");
}

// BUG-TNC-ANSWERS-WHILE-NOT-LISTENING: a station that takes no calls must not key up to answer a
// CONNECT (since 2026-12-10 the CONNECT opens the call; it was the PING); the GUI default (answer)
// is unchanged.
void test_connect_answered_only_when_taking_calls() {
    const Bytes call = v2::ConnectFrame::makeConnect(
        "K2DEF", "W1ABC", ModeCapabilities::ALL, static_cast<uint8_t>(WaveformMode::AUTO)).serialize();
    auto answered = [](const std::vector<Bytes>& sent) {
        for (const auto& f : sent) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::CONNECT_ACK) return true;
        }
        return false;
    };
    {
        Connection c;
        c.setLocalCallsign("W1ABC");
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setAnswerCalls(false);
        c.onFrameReceived(call);
        CHECK(sent.empty() && c.getState() == ConnectionState::DISCONNECTED,
              "a station not taking calls must not answer a CONNECT");
        c.setAnswerCalls(true);
        c.onFrameReceived(call);
        CHECK(answered(sent) && c.getState() == ConnectionState::CONNECTED,
              "answering resumes when the station takes calls again");
    }
    {
        Connection c;
        c.setLocalCallsign("W1ABC");
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.onFrameReceived(call);
        CHECK(answered(sent), "by default an idle station answers a CONNECT to it");
    }
    {
        // A CONNECT to another station keys nothing (a PING was answered by every idle station,
        // BUG-PING-ANSWERED-BY-ANY-STATION).
        Connection c;
        c.setLocalCallsign("N0XYZ");
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.onFrameReceived(call);
        CHECK(sent.empty() && c.getState() == ConnectionState::DISCONNECTED,
              "a CONNECT to another station is not answered");
    }
}

// BUG-IRS-NEVER-NOTICES-LOST-PEER: a receiver owed more of a transfer by a peer it no longer hears
// declares the link lost once the sender's whole retry budget has passed - never sooner (a fade
// lasts that long) - and an idle session is left alone.
void test_receiver_declares_lost_peer_only_past_the_retry_budget() {
    auto connected_irs = [](Connection& c) {
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R1_2, 15.0f, 0.10f, Modulation::QPSK);
        ConnectionAdaptiveTestAccess::makePeerIss(c);
    };
    {
        Connection c;
        int disconnects = 0;
        c.setDisconnectedCallback([&](const std::string&) { ++disconnects; });
        connected_irs(c);
        auto first = v2::makeFixedDataFrame("K2DEF", "W1ABC", 0, Bytes{0x41, 0x42}, CodeRate::R1_2);
        first.flags |= v2::Flags::MORE_FRAG;
        c.onFrameReceived(first.serialize(), /*physical_turn_complete=*/true);
        const uint32_t horizon = ConnectionAdaptiveTestAccess::peerSilentLinkLostMs(c);
        CHECK(horizon >= 16u * 8000u, "the horizon must cover the sender's whole retry budget");
        uint32_t t = 0;
        while (t + 1000 < horizon) {
            c.tick(1000);
            t += 1000;
        }
        CHECK(c.getState() == ConnectionState::CONNECTED && disconnects == 0,
              "a receiver must not give up inside the sender's retry budget");
        c.tick(2000);
        CHECK(c.getState() == ConnectionState::DISCONNECTED && disconnects == 1,
              "a receiver owed data must declare the link lost past the sender's retry budget");
    }
    {
        Connection c;
        connected_irs(c);
        auto whole = v2::makeFixedDataFrame("K2DEF", "W1ABC", 0, Bytes{0x41}, CodeRate::R1_2);
        whole.flags |= v2::Flags::FINAL;
        c.onFrameReceived(whole.serialize(), /*physical_turn_complete=*/true);
        const uint32_t horizon = ConnectionAdaptiveTestAccess::peerSilentLinkLostMs(c);
        for (uint32_t t = 0; t < 2 * horizon; t += 1000) {
            c.tick(1000);
        }
        CHECK(c.getState() == ConnectionState::CONNECTED,
              "an idle session (nothing owed) is left to the hosts");
    }
}

// BUG-ABORT-PEER-NOTICE-SLOW: a SENDER whose peer vanished (its host's ABORT) retried every frame
// max_retries times - ~12 min on MC-DPSK - and with move-epoch stayed CONNECTED for the next
// message. Hearing nothing at all while awaiting an ACK, it declares the link lost at
// peerSilentLinkLostMs(): no sooner than 3 min (a total outage a session rides out lasts less),
// and well inside the 16-round retry budget on MC-DPSK.
void test_sender_declares_lost_peer_on_total_silence() {
    Connection c;
    int disconnects = 0;
    c.setDisconnectedCallback([&](const std::string&) { ++disconnects; });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    CHECK(c.sendBinary(Bytes(40, 0x42)), "a block should be accepted on MC-DPSK");
    const uint32_t bound = ConnectionAdaptiveTestAccess::peerSilentLinkLostMs(c);
    CHECK(bound >= 180000u, "the silence bound must outlast a 3-minute total outage");
    CHECK(bound < 400000u, "an MC-DPSK sender must not wait out its whole ~12-minute retry budget");
    uint32_t t = 0;
    while (t + 1000 < bound) {
        c.tick(1000);
        t += 1000;
    }
    CHECK(c.getState() == ConnectionState::CONNECTED && disconnects == 0,
          "a sender must not give up inside the silence bound");
    c.tick(2000);
    CHECK(c.getState() == ConnectionState::DISCONNECTED && disconnects == 1,
          "a sender hearing nothing past the bound must declare the link lost");
}

// BUG-RESPONDER-NEVER-ASKS-TURN: an unconfirmed responder with data waited for the initiator's first
// frame forever; when that frame (its TURNOVER) was lost, both sides waited until the 240 s half-open
// release. After one CONNECT retry interval with no duplicate CONNECT it asks for the turn; a
// duplicate CONNECT (the initiator still lacks the ACK) restarts the wait.
void test_unconfirmed_responder_asks_for_turn() {
    Connection c;
    int requests = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::TURN_REQUEST) ++requests;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                    Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeUnconfirmedResponder(c);
    CHECK(c.sendBinary(Bytes(40, 0x41)), "the block should queue for the turn");
    const uint32_t window = ConnectionAdaptiveTestAccess::connectRetryIntervalMs(c);
    for (uint32_t t = 0; t + 1000 < window; t += 1000) c.tick(1000);
    CHECK(requests == 0, "no TURN_REQUEST while the initiator may still retry its CONNECT");
    auto dup = v2::ConnectFrame::makeConnect("K2DEF", "W1ABC", ModeCapabilities::ALL,
                                             static_cast<uint8_t>(WaveformMode::AUTO));
    c.onFrameReceived(dup.serialize());
    for (uint32_t t = 0; t + 1000 < window; t += 1000) c.tick(1000);
    CHECK(requests == 0, "a duplicate CONNECT restarts the wait");
    for (int i = 0; i < 20 && requests == 0; ++i) c.tick(1000);
    CHECK(requests >= 1, "past a quiet retry interval the responder asks for the turn");
}

// BUG-RTO-SHORTER-THAN-PEER-ACK (receiver side): a one-frame OFDM round leaves the sender an ~8.4 s
// deadline from key-up; the ACK the receiver keys must end inside it. The 6.8 s rung does not fit
// after a 2.4 s frame, the 3.4 s rung does.
// BUG-SIMULTANEOUS-CALL-FADING: a CONNECT retry waits while the channel is busy (the peer's own
// CONNECT on the air), without spending a retry, and keys anyway after one retry interval of busy.
void test_connect_retry_listens_before_talking() {
    Connection c;
    c.setLocalCallsign("W1ABC");
    int connects = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        if (!f.empty()) ++connects;
    });
    bool busy = false;
    c.setChannelBusyQuery([&] { return busy; });
    c.connect("K2DEF");  // the CONNECT opens the call: CONNECTING, first CONNECT sent
    CHECK(c.getState() == ConnectionState::CONNECTING && connects == 1,
          "connect() sends the first CONNECT on an idle channel");
    const int first = connects;
    const uint32_t interval = ConnectionAdaptiveTestAccess::connectRetryIntervalMs(c);
    ConnectionAdaptiveTestAccess::makeRetryDueNow(c);
    busy = true;
    for (uint32_t t = 0; t < interval / 2; t += 250) c.tick(250);
    const int during_busy = connects - first;
    CHECK(during_busy == 0, "a due CONNECT retry is held while the channel is busy");
    busy = false;
    for (int i = 0; i < 8 && connects - first == during_busy; ++i) c.tick(250);
    CHECK(connects - first > during_busy, "the retry goes out once the channel clears");
}

// The handshake's carrier sense must hear the peer through the DECODER (a chirp lock), not only
// energy: the energy query is OFDM-only and reads idle for every handshake frame.
void test_connect_retry_hears_the_peer_through_the_decoder() {
    Connection c;
    c.setLocalCallsign("W1ABC");
    int connects = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        if (!f.empty()) ++connects;
    });
    c.setChannelBusyQuery([] { return false; });  // energy: idle, as in MC-DPSK
    bool chirp_recent = false;
    uint32_t asked_window = 0;
    c.setRxActivityQuery([&](uint32_t within_ms) {
        asked_window = within_ms;
        return chirp_recent;
    });
    c.connect("K2DEF");
    const int first = connects;
    const uint32_t interval = ConnectionAdaptiveTestAccess::connectRetryIntervalMs(c);
    ConnectionAdaptiveTestAccess::makeRetryDueNow(c);
    chirp_recent = true;
    for (uint32_t t = 0; t < interval / 2; t += 250) c.tick(250);
    CHECK(connects == first, "a chirp the decoder just locked holds the CONNECT retry");
    CHECK(asked_window > 0 && asked_window < interval,
          "the evidence window is one CONNECT airtime (" << asked_window << " ms)");
    chirp_recent = false;
    for (int i = 0; i < 8 && connects == first; ++i) c.tick(250);
    CHECK(connects > first, "the retry goes out once the peer's frame is over");
}

void test_tone_ack_capped_to_sender_deadline() {
    namespace tba = ultra::waveform::tone_burst_ack;
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 3.0f, 0.10f,
                                                    Modulation::QPSK);
    const uint32_t cap = ConnectionAdaptiveTestAccess::publishToneAckCap(c, 1);
    const uint32_t chosen = tba::capSymbolMsToRung(tba::kSymbolMsWeakSNR, cap);
    CHECK(chosen < tba::kSymbolMsWeakSNR, "a 6.8 s ACK must not be keyed into a one-frame round");
    CHECK(chosen >= tba::kSymbolMsLowSNR, "the cap must still allow a long (low-SNR) rung");
    CHECK(tba::capSymbolMsToRung(tba::kSymbolMsHighSNR, cap) == tba::kSymbolMsHighSNR,
          "a short pick is never lengthened");
    CHECK(tba::capSymbolMsToRung(tba::kSymbolMsWeakSNR, 1) == tba::kSymbolMsHighSNR,
          "nothing fits: the shortest rung");
}

// BUG-TNC-BUFFER-WIRE-BYTES: the backlog counts the caller's bytes, not the object prefix and
// markers on the wire, and still reads 0 only once everything is acknowledged.
void test_tx_backlog_counts_caller_bytes() {
    for (size_t n : {size_t{1}, size_t{40}, size_t{900}}) {
        Connection c;
        c.setTransmitCallback([](const Bytes&) {});
        c.setTransmitBurstCallback([](const std::vector<Bytes>&, uint16_t, uint8_t) {});
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                        Modulation::QPSK);
        CHECK(c.sendBinary(Bytes(n, 0x33)), "the block should be accepted");
        CHECK(c.getTxBacklogBytes() == n, "a fresh block's backlog must be exactly its size");
        for (int i = 0; i < 20; ++i) c.tick(100);
        CHECK(c.getTxBacklogBytes() > 0 && c.getTxBacklogBytes() <= n,
              "an unacknowledged block reads between 1 and its size");
    }
}

// BUG-TNC-PEER-DISCONNECTED-LATE: the station that receives DISCONNECT reports it at once (the
// peer-closed callback), not after its ~24 s re-ACK grace; the grace still answers a duplicate.
void test_peer_closed_reported_at_grace_start() {
    Connection c;
    int closed = 0;
    std::vector<Bytes> sent;
    c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
    c.setPeerClosedCallback([&]() { ++closed; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                    Modulation::QPSK);
    const Bytes disc = v2::ControlFrame::makeDisconnect("K2DEF", "W1ABC").serialize();
    c.onFrameReceived(disc, /*physical_turn_complete=*/true);
    CHECK(closed == 1, "the peer's DISCONNECT must be reported when it arrives");
    CHECK(c.peerClosedGraceActive(), "the re-ACK grace must still run");
    c.onFrameReceived(disc, /*physical_turn_complete=*/true);
    CHECK(closed == 1, "a retransmitted DISCONNECT must not report the close twice");
    for (int i = 0; i < 60 && c.getState() != ConnectionState::DISCONNECTED; ++i) c.tick(1000);
    CHECK(c.getState() == ConnectionState::DISCONNECTED && !c.peerClosedGraceActive(),
          "the grace must still end the session");

    // BUG-REDIAL-WAITS-OUT-GRACE: the peer hangs up and calls straight back; its CONNECT ends
    // the grace and is answered as a new call (it was dropped by the teardown gate).
    Connection d;
    int disconnected = 0;
    std::vector<Bytes> d_sent;
    d.setTransmitCallback([&](const Bytes& f) { d_sent.push_back(f); });
    d.setDisconnectedCallback([&](const std::string&) { ++disconnected; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(d, CodeRate::R1_2, 15.0f, 0.10f,
                                                    Modulation::QPSK);
    d.onFrameReceived(disc, /*physical_turn_complete=*/true);
    CHECK(d.peerClosedGraceActive(), "the second station should be in its grace");
    auto redial = v2::ConnectFrame::makeConnect(
        "K2DEF", "W1ABC", ModeCapabilities::ALL, static_cast<uint8_t>(WaveformMode::AUTO));
    d_sent.clear();
    d.onFrameReceived(redial.serialize());
    CHECK(disconnected == 1, "the old session must end once");
    CHECK(d.getState() == ConnectionState::CONNECTED && !d.peerClosedGraceActive(),
          "the redial must be answered as a new session");
    bool acked = false;
    for (const auto& f : d_sent) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::CONNECT_ACK) acked = true;
    }
    CHECK(acked, "the redial must get a CONNECT_ACK");
}

// BUG-DISCONNECT-GRACE-DEAF-TO-PING (INV-CLOSE-GRACE-CALL-001): a CONNECT to this station heard during
// the close grace ends it - its sender is idle; a peer still owed the DISCONNECT ACK repeats its
// DISCONNECT - and is answered as by an idle station. A repeated DISCONNECT is still re-acknowledged,
// and a CONNECT to another station changes nothing. On every waveform; a closer that holds no
// DISCONNECT of the peer's keeps waiting.
void test_call_ends_close_grace() {
    const Bytes disc = v2::ControlFrame::makeDisconnect("K2DEF", "W1ABC").serialize();
    const uint32_t us = v2::hashCallsign("W1ABC");
    const uint32_t other = v2::hashCallsign("N0XYZ");
    const Bytes redial = v2::ConnectFrame::makeConnect(
        "K2DEF", "W1ABC", ModeCapabilities::ALL, static_cast<uint8_t>(WaveformMode::AUTO)).serialize();
    auto count = [](const std::vector<Bytes>& sent, v2::FrameType type, bool disconnect_seq) {
        size_t n = 0;
        for (const auto& f : sent) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == type && (!disconnect_seq || h.seq == v2::DISCONNECT_SEQ)) ++n;
        }
        return n;
    };
    auto acks = [&](const std::vector<Bytes>& sent) { return count(sent, v2::FrameType::ACK, true); };
    enum class Fixture { WideOFDM, NarrowOFDM, MCDPSK };
    for (const Fixture fixture : {Fixture::WideOFDM, Fixture::NarrowOFDM, Fixture::MCDPSK}) {
        const std::string name = fixture == Fixture::WideOFDM     ? "wide OFDM"
                                 : fixture == Fixture::NarrowOFDM ? "narrow OFDM"
                                                                  : "MC-DPSK";
        Connection c;
        std::vector<Bytes> sent;
        std::string reason;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setDisconnectedCallback([&](const std::string& r) { reason = r; });
        if (fixture == Fixture::WideOFDM) {
            ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                            Modulation::QPSK);
        } else if (fixture == Fixture::NarrowOFDM) {
            ConnectionAdaptiveTestAccess::makeConnectedNarrowOFDM(c);
        } else {
            ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
        }
        CHECK(!c.closeGraceActive() && !c.endCloseGraceForCall(us) &&
                  c.getState() == ConnectionState::CONNECTED,
              name + ": a call in a live session (no close grace) must not end it");

        c.onFrameReceived(disc, /*physical_turn_complete=*/true);
        CHECK(c.closeGraceActive() && c.peerClosedGraceActive() && acks(sent) == 1,
              name + ": the peer's DISCONNECT is acknowledged and the grace starts");
        c.tick(500);
        c.onFrameReceived(disc, /*physical_turn_complete=*/true);
        CHECK(c.closeGraceActive() && acks(sent) == 2,
              name + ": a repeated DISCONNECT in the grace is still re-acknowledged");
        CHECK(!c.endCloseGraceForCall(other) && c.closeGraceActive(),
              name + ": a CONNECT to another station must not end the grace");

        CHECK(c.endCloseGraceForCall(us), name + ": a CONNECT to us in the grace leaves the station idle");
        CHECK(c.getState() == ConnectionState::DISCONNECTED && !c.closeGraceActive() &&
                  reason == "Remote disconnected",
              name + ": the grace ends at once, as its timeout would end it");
        const size_t acks_at_end = acks(sent);
        c.tick(10000);
        CHECK(acks(sent) == acks_at_end && c.getState() == ConnectionState::DISCONNECTED,
              name + ": nothing of the old close is keyed afterwards");
        c.onFrameReceived(redial);
        CHECK(count(sent, v2::FrameType::CONNECT_ACK, false) == 1,
              name + ": the CONNECT is then answered like any idle CONNECT");
    }

    // A station that does not take calls has nothing to answer: its grace runs on.
    {
        Connection c;
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                        Modulation::QPSK);
        c.setAnswerCalls(false);
        c.onFrameReceived(disc, /*physical_turn_complete=*/true);
        CHECK(!c.endCloseGraceForCall(us) && c.closeGraceActive(),
              "not taking calls: a CONNECT must not end the grace");
    }

    // A crossed close holds the peer's DISCONNECT too: its grace ends on a CONNECT to us.
    {
        Connection c;
        std::vector<Bytes> sent;
        std::string reason;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setDisconnectedCallback([&](const std::string& r) { reason = r; });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                        Modulation::QPSK);
        c.disconnect();
        CHECK(c.getState() == ConnectionState::DISCONNECTING && !c.closeGraceActive(),
              "a closer is not in a grace before the peer's DISCONNECT");
        CHECK(!c.endCloseGraceForCall(us) && c.getState() == ConnectionState::DISCONNECTING,
              "a closer without the peer's DISCONNECT keeps waiting for its ACK on a call");
        c.onFrameReceived(disc, /*physical_turn_complete=*/true);
        CHECK(c.closeGraceActive() && c.getState() == ConnectionState::DISCONNECTING,
              "the peer's crossed DISCONNECT starts the mutual-close grace");
        CHECK(c.endCloseGraceForCall(us) && c.getState() == ConnectionState::DISCONNECTED &&
                  reason == "Mutual disconnect complete",
              "a CONNECT to us ends the mutual-close grace");
    }
}

// INV-CONNECT-LBT-001: a call's first CONNECT listens before it keys, as its retries do. A redial
// straight after a session keyed its first frame over the peer's proactive DISCONNECT ACK copy, and
// the peer - half duplex - never heard it (BUG-DISCONNECT-GRACE-DEAF-TO-PING).
void test_first_connect_listens_before_keying() {
    auto connectsIn = [](const std::vector<Bytes>& sent) {
        int n = 0;
        for (const auto& f : sent) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::CONNECT) ++n;
        }
        return n;
    };
    {
        Connection c;
        c.setLocalCallsign("W1ABC");
        std::vector<Bytes> sent;
        bool busy = true;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setChannelBusyQuery([&] { return busy; });
        CHECK(c.connect("K2DEF") && c.getState() == ConnectionState::CONNECTING && connectsIn(sent) == 0,
              "a busy channel holds the call's first CONNECT");
        for (int i = 0; i < 20; ++i) c.tick(100);
        CHECK(connectsIn(sent) == 0 && c.getState() == ConnectionState::CONNECTING,
              "the first CONNECT stays held while the channel is busy");
        busy = false;
        c.tick(100);
        c.tick(100);
        CHECK(connectsIn(sent) == 1, "the first CONNECT is keyed as soon as the channel clears");
        CHECK(ConnectionAdaptiveTestAccess::connectRetryCount(c) == 0,
              "the held first CONNECT spends no retry");
    }
    {
        // A channel that never reads clear is keyed over after one retry interval.
        Connection c;
        c.setLocalCallsign("W1ABC");
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setChannelBusyQuery([] { return true; });
        CHECK(c.connect("K2DEF") && connectsIn(sent) == 0, "an always-busy channel holds the first CONNECT");
        const uint32_t interval = ConnectionAdaptiveTestAccess::connectRetryIntervalMs(c);
        uint32_t held_ms = 0;
        while (connectsIn(sent) == 0 && held_ms < 120000) {
            c.tick(100);
            held_ms += 100;
        }
        CHECK(connectsIn(sent) == 1 && held_ms + 200 >= interval && held_ms <= interval + 300,
              "the hold is bounded by one retry interval (" + std::to_string(held_ms) + " of " +
                  std::to_string(interval) + " ms)");
    }
    {
        // An idle channel: the CONNECT goes at once.
        Connection c;
        c.setLocalCallsign("W1ABC");
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        c.setChannelBusyQuery([] { return false; });
        CHECK(c.connect("K2DEF") && connectsIn(sent) == 1, "an idle channel keys the first CONNECT at once");
    }
}

// BUG-MCDPSK-MESSAGE-STOP-AND-WAIT: a multi-frame message or TNC block on MC-DPSK went out one
// fragment per turn; it now bursts like an MC-DPSK file, up to the timing-derived window.
void test_mcdpsk_message_fragments_burst() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone;
    c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
    c.setTransmitBurstCallback([&](const std::vector<Bytes>& group, uint16_t, uint8_t) {
        bursts.push_back(group);
    });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    Bytes block(400);
    for (size_t i = 0; i < block.size(); ++i) block[i] = static_cast<uint8_t>(i);
    CHECK(c.sendBinary(block), "a 400-byte block should be accepted on MC-DPSK");
    for (int i = 0; i < 20 && bursts.empty() && standalone.empty(); ++i) {
        c.tick(100);
    }
    const size_t window = ConnectionAdaptiveTestAccess::arqWindowSize(c);
    CHECK(window >= 2, "the MC-DPSK fixture should allow more than one frame in flight");
    CHECK(bursts.size() == 1 && standalone.empty(),
          "the first turn of a multi-frame block must be one burst");
    CHECK(!bursts.empty() && bursts.front().size() == window,
          "the burst must fill the timing-derived window");
}

// BUG-ORPHANED-DATA-TURN: a TURNOVER lost on fading left both stations without the turn, each
// waiting for the other. A TURN_REQUEST received while not holding the turn proves it is orphaned:
// grant it, unless both want it and we are the initiator (the responder grants then).
void test_orphaned_data_turn_is_granted() {
    auto turnovers = [](const std::vector<Bytes>& sent) {
        size_t n = 0;
        for (const auto& f : sent) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::TURNOVER) ++n;
        }
        return n;
    };
    const Bytes request = v2::ControlFrame::makeTurnRequest("K2DEF", "W1ABC").serialize();
    {
        Connection c;
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R1_2, 15.0f, 0.10f, Modulation::QPSK);
        ConnectionAdaptiveTestAccess::makePeerIss(c);  // we believe the peer holds the turn
        c.onFrameReceived(request, /*physical_turn_complete=*/true);
        CHECK(turnovers(sent) == 1, "an orphaned turn must be granted to the requester");
    }
    {
        Connection c;
        std::vector<Bytes> sent;
        c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R1_2, 15.0f, 0.10f, Modulation::QPSK);
        ConnectionAdaptiveTestAccess::makePeerIss(c);
        CHECK(c.sendBinary(Bytes{0x00, 0x41}), "the initiator has data waiting for the turn");
        sent.clear();
        c.onFrameReceived(request, /*physical_turn_complete=*/true);
        CHECK(turnovers(sent) == 0,
              "when both want an orphaned turn the initiator keeps its claim");
    }
}

// BUG-SINGLE-FRAME-MESSAGE-UNMARKED: a message that fits one OFDM frame goes from the ARQ straight
// to the transmit callback. It is the whole physical turn, so it must carry PHYSICAL_BURST_END, or
// the receiver holds its ACK past the sender's ACK window and every short message is resent.
void test_single_frame_message_carries_turn_end_marker() {
    for (const bool binary : {false, true}) {
        Connection c;
        std::vector<Bytes> standalone;
        c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(
            c, CodeRate::R1_2, 20.0f, 0.10f, Modulation::QPSK);
        const bool sent = binary ? c.sendBinary(Bytes{0x01, 0x51, 0x53, 0x4C})
                                 : c.sendMessage("QSL TNX 73");
        CHECK(sent, "short payload should be accepted");
        for (int i = 0; i < 20 && standalone.empty(); ++i) {
            c.tick(100);
        }
        CHECK(standalone.size() == 1, "short payload should go out as one standalone frame");
        if (standalone.empty()) continue;
        const auto wire = v2::DataFrame::deserialize(standalone.front());
        CHECK(wire && v2::isDataFrame(wire->type),
              "the standalone egress should be a DATA frame");
        CHECK(wire && (wire->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
              (binary ? "single-frame binary block must carry the turn-end marker"
                      : "single-frame message must carry the turn-end marker"));
    }
    {
        Connection c;
        std::vector<Bytes> standalone;
        c.setTransmitCallback([&](const Bytes& frame) { standalone.push_back(frame); });
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
        CHECK(c.sendMessage("QSL"), "MC-DPSK short message should be accepted");
        for (int i = 0; i < 20 && standalone.empty(); ++i) {
            c.tick(100);
        }
        CHECK(standalone.size() == 1, "MC-DPSK short message should go out as one frame");
        if (!standalone.empty()) {
            const auto wire = v2::DataFrame::deserialize(standalone.front());
            CHECK(wire && (wire->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
                  "MC-DPSK single-frame message must carry the turn-end marker");
        }
    }
}

void test_synchronous_burst_ack_cannot_overwrite_outer_committed_frames() {
    Connection c;
    std::vector<Bytes> nested_standalone_frames;
    size_t outer_size_before_ack = 0;
    size_t outer_size_after_ack = 0;
    int burst_callback_count = 0;

    c.setTransmitCallback(
        [&](const Bytes& frame) { nested_standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            ++burst_callback_count;
            if (burst_callback_count != 1) {
                return;
            }
            outer_size_before_ack = frames.size();

            ToneBurstAckDetection complete_ack;
            complete_ack.payload.group_seq = static_cast<uint8_t>(
                (frames.size() - 1) & 0x3F);
            complete_ack.payload.frame_mask = 0;
            complete_ack.payload.rate_hint = 7;
            complete_ack.payload.type = AckType::Ack;
            complete_ack.payload.move_epoch = 0;
            complete_ack.payload.rung_cmd = kRungCmdNone;
            ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
            CHECK(c.onToneBurstAck(complete_ack),
                  "synchronous burst callback ACK should be consumed");
            outer_size_after_ack = frames.size();
        });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 2 && capacity > 0,
          "fixture needs a full group plus one nested-refill frame");
    // Size the TEXT so the WIRE object (text + message-object identity prefix)
    // lands on an exact fragment boundary.
    CHECK(c.sendMessage(std::string(
              (frame_count + 1) * capacity - kMessageObjectPrefixBytes, 'r')),
          "message should enter the synchronous burst transport");

    CHECK(burst_callback_count == 1,
          "first physical turn should use one multi-frame burst callback");
    CHECK(outer_size_before_ack == frame_count &&
              outer_size_after_ack == frame_count,
          "nested ACK/refill must not clear or overwrite the outer committed vector");
    CHECK(nested_standalone_frames.size() == 1,
          "synchronous ACK should refill the one-frame message tail exactly once");
    auto nested_tail = v2::DataFrame::deserialize(nested_standalone_frames[0]);
    CHECK(nested_tail && nested_tail->seq == frame_count,
          "nested refill should carry the next logical sequence identity");
}

void test_ack_revealed_hole_refill_is_a_warm_group() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<uint8_t> anchor_reasons;
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t anchor_reason) {
            bursts.push_back(frames);
            anchor_reasons.push_back(anchor_reason);
        });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 3 && frame_count <= 16 && capacity > 0,
          "fixture needs two repair holes plus a queued tail member");
    CHECK(c.sendMessage(std::string((frame_count + 1) * capacity, 'a')),
          "fragmented message should enter the unified sender");
    CHECK(bursts.size() == 1 && bursts.front().size() == frame_count,
          "initial turn should fill one normal burst");
    CHECK(anchor_reasons.front() == Connection::kAnchorReasonNone,
          "a first-attempt burst should retain its normal anchor policy");

    // Keep seq 0 and 1 as holes while positively SACKing the rest.  The next
    // physical turn coalesces those two repairs with the queued tail, so it is a
    // multi-frame burst rather than the standalone-singleton special case.
    ToneBurstAckDetection partial_ack;
    partial_ack.payload.group_seq = 0x3F;
    partial_ack.payload.frame_mask = static_cast<uint16_t>(
        ((1u << frame_count) - 1u) & ~0x3u);
    partial_ack.payload.rate_hint = 7;
    partial_ack.payload.type = AckType::Ack;
    partial_ack.payload.move_epoch = 0;
    partial_ack.payload.rung_cmd = kRungCmdNone;
    // A newer receiver may stamp exact-group provenance even when this older/default
    // sender keeps the experiment disabled. Reserved advisory=3 is HOLD-compatible,
    // so the default path must remain the established double/full repair anchor.
    partial_ack.payload.drive_advisory = kDriveAdvisoryReserved;

    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(partial_ack),
          "partial tone SACK should be accepted as a fresh turn boundary");
    CHECK(bursts.size() == 2 && bursts.back().size() >= 3,
          "repair turn should coalesce both holes with queued new data");
    CHECK(anchor_reasons.back() == Connection::kAnchorReasonNone,
          "an ACK-revealed hole refill goes as a warm group: the ACK proves the receiver is "
          "acquiring (only the RTO resend, with no ACK evidence, re-anchors on a chirp)");
}

// An ACK-revealed repair turn is a warm group (no group-start anchor), so it fills the same
// key-down as any other group. Until 2026-12-04 prepareUnifiedBurstWindow reserved a second
// 1.2 s chirp for every repair turn (the deleted chirp-per-group rule) and the repair group
// went out a frame short.
void test_ack_revealed_repair_turn_fills_the_normal_budget() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) { bursts.push_back(frames); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    CHECK(ConnectionAdaptiveTestAccess::burstFrameBudget(c, /*force_full_group_start=*/true) <
              frame_count,
          "fixture: at this rung a 1.2 s anchor reserve costs a frame");
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(c.sendMessage(std::string((3 * frame_count) * capacity, 'r')),
          "a message of three groups enters the sender");
    CHECK(bursts.size() == 1 && bursts.front().size() == frame_count,
          "the first group fills the budget");

    ToneBurstAckDetection partial_ack;
    partial_ack.payload.group_seq = 0x3F;
    // The group's LAST two frames are the holes, so the selective-repeat window (based at the
    // oldest hole) does not bound the next group: only the key-down budget does.
    partial_ack.payload.frame_mask = static_cast<uint16_t>(
        ((1u << frame_count) - 1u) & ~(0x3u << (frame_count - 2)));
    partial_ack.payload.rate_hint = 7;
    partial_ack.payload.type = AckType::Ack;
    partial_ack.payload.move_epoch = 0;
    partial_ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(partial_ack), "the partial ACK is a fresh turn boundary");
    CHECK(bursts.size() == 2 && bursts.back().size() == frame_count,
          "the repair turn (two holes + new data) fills the same budget as a normal group (got "
              << (bursts.size() == 2 ? bursts.back().size() : 0) << " of " << frame_count << ")");
}

void test_fragment_tail_hole_repairs_immediately_and_uses_one_frame_rto() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<bool> message_results;
    std::vector<uint32_t> ack_monitor_windows;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            recordTerminalOutcome(event, message_results);
        });
    c.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { ack_monitor_windows.push_back(window_ms); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count =
        ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity =
        ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 2 && frame_count <= 16,
          "fixture needs one multi-frame group addressable by the tone bitmap");
    CHECK(capacity > 0, "fixture needs a nonzero fixed-frame payload capacity");

    const uint32_t full_round_timeout =
        ConnectionAdaptiveTestAccess::unifiedBurstTimeout(c, frame_count);
    const uint32_t one_frame_timeout =
        ConnectionAdaptiveTestAccess::unifiedBurstTimeout(c, 1);
    CHECK(one_frame_timeout < full_round_timeout,
          "one-frame repair deadline must be shorter than the full group deadline");

    // Text sized so the WIRE object (text + message-object identity prefix) is an
    // exact frame_count-fragment group.
    CHECK(c.sendMessage(
              std::string(frame_count * capacity - kMessageObjectPrefixBytes, 'x')),
          "fragmented message should enter the unified sender");
    CHECK(bursts.size() == 1 && bursts[0].size() == frame_count,
          "message should leave as one exact budget-sized initial group");
    CHECK(standalone_frames.empty(),
          "initial multi-frame message must not leak standalone DATA");
    CHECK(ack_monitor_windows.size() == 1 &&
              ack_monitor_windows[0] == full_round_timeout,
          "initial group should arm one exact full-round monitor window");

    for (size_t i = 0; i < frame_count; ++i) {
        auto frame = v2::DataFrame::deserialize(bursts[0][i]);
        CHECK(frame && frame->seq == i,
              "initial group should carry contiguous seq identities");
    }

    // Receiver has every frame except seq0. base remains -1 and bits 1..N-1 are
    // positive SACK evidence. This is the message equivalent of the rig's file tail.
    ToneBurstAckDetection hole_ack;
    hole_ack.payload.group_seq = 0x3F;
    hole_ack.payload.frame_mask = static_cast<uint16_t>(
        ((1u << frame_count) - 1u) & ~1u);
    hole_ack.payload.rate_hint = 7;
    hole_ack.payload.type = AckType::Ack;
    hole_ack.payload.move_epoch = 0;
    hole_ack.payload.rung_cmd = kRungCmdNone;

    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(hole_ack), "fresh tail-hole tone SACK should be consumed");
    CHECK(standalone_frames.size() == 1,
          "tail hole should trigger one immediate standalone repair");
    auto repair = v2::DataFrame::deserialize(standalone_frames.back());
    CHECK(repair && repair->seq == 0,
          "immediate repair must carry only the missing base frame");
    CHECK(c.getStats().arq.retransmissions_nack == 1,
          "tone turn should account exactly one NACK-driven repair");
    CHECK(c.getStats().arq.timeouts == 0,
          "immediate tail repair must not wait for an RTO");
    const uint32_t one_frame_monitor_window =
        std::max<uint32_t>(8000u, one_frame_timeout);
    CHECK(ack_monitor_windows.size() == 2 &&
              ack_monitor_windows[1] == one_frame_monitor_window,
          "immediate repair should replace the monitor with one-frame geometry");

    // An immediate repeated copy is the same ACK event, not a new transmit turn.
    CHECK(c.onToneBurstAck(hole_ack), "duplicate tone SACK should be consumed");
    CHECK(standalone_frames.size() == 1 &&
              c.getStats().arq.retransmissions_nack == 1,
          "duplicate tone SACK must not launch a duplicate repair");
    CHECK(ack_monitor_windows.size() == 2,
          "duplicate tone SACK must not rearm the ACK monitor");

    // If that repair's ACK is lost, prove the committed slot timer is the one-frame
    // physical deadline rather than the initial cap/full-group deadline.
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    c.tick(one_frame_timeout - 1);
    CHECK(c.getStats().arq.timeouts == 0 && standalone_frames.size() == 1,
          "repair must not time out before its exact one-frame deadline");
    c.tick(1);
    // The retry follows a silent round, so it carries a descriptor: frame + pad
    // (BUG-LATENT-CRATER-ONE-RUNG).
    CHECK(c.getStats().arq.timeouts == 1 && standalone_frames.size() == 1 &&
              bursts.size() == 2 && bursts[1].size() == 2 &&
              v2::isOFDMBurstPadHeader(v2::parseHeader(bursts[1][1])),
          "lost repair ACK should retry exactly at the one-frame deadline");
    // The padded resend is a full-anchor two-frame round: its monitor window is that round's.
    CHECK(ack_monitor_windows.size() == 3 && bursts.size() == 2 &&
              ack_monitor_windows[2] ==
                  std::max<uint32_t>(8000u, ConnectionAdaptiveTestAccess::physicalRoundTimeout(
                                                c, bursts[1], /*force_full_group_start=*/true)),
          "the padded RTO repair should exact-rearm its own round's monitor window");

    ToneBurstAckDetection complete_ack;
    complete_ack.payload.group_seq =
        static_cast<uint8_t>((frame_count - 1) & 0x3F);
    complete_ack.payload.frame_mask = 0;
    complete_ack.payload.rate_hint = 7;
    complete_ack.payload.type = AckType::Ack;
    complete_ack.payload.move_epoch = 0;
    complete_ack.payload.rung_cmd = kRungCmdNone;
    CHECK(c.onToneBurstAck(complete_ack),
          "final cumulative tone ACK should complete the message");
    CHECK(message_results.size() == 1 && message_results[0],
          "fragmented message should report one successful completion");
    CHECK(!ConnectionAdaptiveTestAccess::fragmentedMessagePending(c),
          "message state should clear after final cumulative ACK");
}

void test_file_tail_identical_keepalive_sack_retries_hole() {
    Connection c;
    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<uint32_t> ack_monitor_windows;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setArmToneBurstAckMonitorCallback(
        [&](uint32_t window_ms) { ack_monitor_windows.push_back(window_ms); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    // Fading=0.30 keeps this off the near-AWGN single-block shortcut. A tiny file
    // produces FILE_START + final FILE_DATA in one initial fixed-frame turn, leaving
    // no unsent chunks to hide whether the tail-hole repair was duplicated.
    TempPayloadFile payload("identical_keepalive_file_tail_sack", 64);
    CHECK(payload.dir.valid() && !payload.path.empty(),
          "file-tail fixture should be created");
    CHECK(c.sendFile(payload.path), "file-tail fixture should enter the sender");
    CHECK(bursts.size() == 1 && bursts.front().size() >= 2 &&
              bursts.front().size() <= 16,
          "tiny file should emit one tone-addressable multi-frame turn");
    CHECK(standalone_frames.empty(),
          "initial tiny-file turn should not leak standalone DATA");

    const size_t frame_count = bursts.front().size();
    ToneBurstAckDetection hole_ack;
    hole_ack.payload.group_seq = 0x3F;
    hole_ack.payload.frame_mask = static_cast<uint16_t>(
        ((1u << frame_count) - 1u) & ~1u);
    hole_ack.payload.rate_hint = 7;
    hole_ack.payload.type = AckType::Ack;
    hole_ack.payload.move_epoch = 0;
    hole_ack.payload.rung_cmd = kRungCmdNone;

    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(hole_ack), "fresh file-tail hole SACK should be consumed");
    CHECK(standalone_frames.size() == 1,
          "fresh file-tail hole SACK should emit exactly one singleton repair");
    auto repair = v2::DataFrame::deserialize(standalone_frames.back());
    CHECK(repair && repair->seq == 0,
          "file-tail singleton repair must carry only the missing base identity");
    CHECK(c.getStats().arq.retransmissions_nack == 1,
          "fresh file-tail turn should account one NACK-driven repair");
    CHECK(ack_monitor_windows.size() == 2,
          "initial file turn plus singleton repair should arm two monitor windows");

    // Model the receiver's keepalive response after that repair/ACK exchange was lost.
    // Its cumulative payload is necessarily identical, so ARQ reports no new SACK
    // progress.  It is nevertheless a fresh physical turn and must wake the hole before
    // the long RTO.  The real ToneBurstAckMonitor permits one detection per arm; direct
    // Connection calls here intentionally model detections from two successive arms.
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(hole_ack),
          "identical keepalive file-tail SACK should be consumed");
    CHECK(bursts.size() == 1 && standalone_frames.size() == 2,
          "identical keepalive SACK should emit one new singleton repair turn");
    auto keepalive_repair = v2::DataFrame::deserialize(standalone_frames.back());
    CHECK(keepalive_repair && keepalive_repair->seq == 0,
          "keepalive-triggered repair must retain the missing base identity");
    CHECK(c.getStats().arq.retransmissions_nack == 2,
          "keepalive-triggered repair should be accounted as a second NACK resend");
    CHECK(ack_monitor_windows.size() == 3,
          "keepalive-triggered repair should replace the monitor for its new turn");
}

void test_terminal_tail_failure_aborts_suspended_window_and_rebases_next_payload() {
    Connection c;

    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<bool> message_results;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            recordTerminalOutcome(event, message_results);
        });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 3 && capacity > 0,
          "fixture needs a multi-frame physical round");
    CHECK(c.sendMessage(std::string(frame_count * capacity, 't')),
          "fragmented message should enter the sender");
    CHECK(bursts.size() == 1 && bursts[0].size() == frame_count,
          "fixture should emit one complete initial burst");

    // Model a cap-shrunk tail round where only seq0..1 actually went on air. Exact
    // physical re-arming must suspend every other live hole until this round ends.
    // Both current identities share the same deadline: the first terminal failure
    // must stop the scan before seq1 produces a second callback/failure.
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              c, std::vector<Bytes>{bursts[0][0], bursts[0][1]}, 100) == 2,
          "two exact tail identities should be re-armed");
    ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 1);
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    c.tick(100);

    CHECK(message_results.size() == 1 && !message_results[0],
          "terminal tail failure should report one logical message failure");
    CHECK(c.getStats().arq.failed == 1,
          "one timeout scan must stop after its first terminal frame failure");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "terminal failure must abort all suspended residual holes");
    CHECK(bursts.size() == 1 && standalone_frames.empty(),
          "failure unwind must not key a doomed residual retry batch");
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) == 1,
          "terminal abandonment must force a fresh move epoch");

    CHECK(c.sendMessage("after-failure"),
          "a later operator payload should be accepted after the atomic abort");
    CHECK(standalone_frames.size() == 1,
          "later payload should leave on a clean standalone physical round");
    auto recovery = v2::DataFrame::deserialize(standalone_frames.back());
    CHECK(recovery && v2::epochFromFlags(recovery->flags) == 1 &&
              (recovery->flags & v2::Flags::EPOCH_REBASE) != 0,
          "first post-failure DATA must carry the new epoch rebase anchor");
}

void test_turn_refill_terminal_failure_discards_open_burst() {
    Connection c;

    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<bool> message_results;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            recordTerminalOutcome(event, message_results);
        });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 2 && capacity > 0,
          "fixture needs multiple turn-refill holes");
    CHECK(c.sendMessage(std::string(frame_count * capacity, 'u')),
          "fragmented message should emit its initial group");
    CHECK(bursts.size() == 1 && bursts[0].size() == frame_count,
          "fixture should start with exactly one physical group");
    ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 1);

    ToneBurstAckDetection no_progress_ack;
    no_progress_ack.payload.group_seq = 0x3F;  // cumulative base = -1
    no_progress_ack.payload.frame_mask = 0;    // every original frame is a hole
    no_progress_ack.payload.rate_hint = 7;
    no_progress_ack.payload.type = AckType::Ack;
    no_progress_ack.payload.move_epoch = 0;
    no_progress_ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(no_progress_ack),
          "fresh no-progress tone ACK should drive the turn refill");

    CHECK(message_results.size() == 1 && !message_results[0],
          "turn-driven max-retry failure should report once");
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "turn-driven failure should atomically drain every remaining hole");
    CHECK(bursts.size() == 1 && standalone_frames.empty(),
          "an open refill burst must be discarded instead of transmitted after failure");
    CHECK(ConnectionAdaptiveTestAccess::arqTxMoveEpoch(c) == 1,
          "turn-driven terminal failure must force the next sequence era");
}

void test_terminal_base_hole_with_sacked_suffix_reports_once_and_reentrant_send_rebases() {
    Connection c;

    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<bool> outcomes;
    std::vector<Connection::MessageTxStatusEvent> status_events;
    bool recovery_started = false;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            status_events.push_back(event);
            recordTerminalOutcome(event, outcomes);
            if (event.status == Connection::MessageTxStatus::FAILED &&
                event.text != "callback-recovery") {
                // This deliberately mutates outbound message tracking from inside the
                // public FAILED callback. It is safe only if the old record was erased
                // and the forced epoch abort completed before callback publication.
                recovery_started = c.sendMessage("callback-recovery");
            }
        });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    const size_t frame_count = ConnectionAdaptiveTestAccess::burstFrameBudget(c);
    const size_t capacity = ConnectionAdaptiveTestAccess::dataPayloadCapacity(c);
    CHECK(frame_count >= 2 && frame_count <= 16 && capacity > 0,
          "fixture needs a tone-addressable multi-frame tail");
    CHECK(c.sendMessage(std::string(frame_count * capacity, 's')),
          "fragmented original message should enter the sender");
    CHECK(bursts.size() == 1 && bursts[0].size() == frame_count,
          "original message should emit one full group");
    ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 1);

    // Exact live-rig tail shape: base seq0 is missing while every later tail frame
    // is already SACKed. The seq0 turn-repair reaches max retries; advanceTXWindow
    // then walks the SACKed suffix, which must NOT publish false successes.
    ToneBurstAckDetection tail_hole_ack;
    tail_hole_ack.payload.group_seq = 0x3F;
    tail_hole_ack.payload.frame_mask = static_cast<uint16_t>(
        ((1u << frame_count) - 1u) & ~1u);
    tail_hole_ack.payload.rate_hint = 7;
    tail_hole_ack.payload.type = AckType::Ack;
    tail_hole_ack.payload.move_epoch = 0;
    tail_hole_ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(tail_hole_ack),
          "fresh SACKed-suffix tail ACK should be consumed");

    CHECK(outcomes.size() == 1 && !outcomes[0],
          "base failure plus SACKed suffix must publish one failure and zero successes");
    size_t original_failed = 0;
    size_t original_delivered = 0;
    for (const auto& event : status_events) {
        if (event.text == std::string(frame_count * capacity, 's')) {
            original_failed +=
                event.status == Connection::MessageTxStatus::FAILED ? 1 : 0;
            original_delivered +=
                event.status == Connection::MessageTxStatus::DELIVERED ? 1 : 0;
        }
    }
    CHECK(original_failed == 1 && original_delivered == 0,
          "original message status must be exactly FAILED, never DELIVERED");
    CHECK(c.getStats().arq.failed == 1,
          "SACKed suffix retirement must not create additional frame failures");
    CHECK(recovery_started && standalone_frames.size() == 1,
          "FAILED callback should safely submit one replacement message post-abort");
    auto recovery = v2::DataFrame::deserialize(standalone_frames.back());
    CHECK(recovery && v2::epochFromFlags(recovery->flags) == 1 &&
              (recovery->flags & v2::Flags::EPOCH_REBASE) != 0,
          "reentrant replacement DATA must already carry the new epoch rebase");
}

void test_delivered_status_callback_can_send_without_corrupting_tracking() {
    Connection c;
    std::vector<Bytes> transmitted;
    std::vector<Connection::MessageTxStatusEvent> status_events;
    bool replacement_started = false;
    c.setTransmitCallback(
        [&](const Bytes& frame) { transmitted.push_back(frame); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    c.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            status_events.push_back(event);
            if (event.status == Connection::MessageTxStatus::DELIVERED &&
                event.text == "delivered-original") {
                replacement_started = c.sendMessage("delivered-replacement");
            }
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    CHECK(c.sendMessage("delivered-original"),
          "original message should enter the ARQ sender");
    CHECK(transmitted.size() == 1,
          "original one-frame message should produce one physical DATA frame");

    ToneBurstAckDetection ack;
    ack.payload.group_seq = 0;
    ack.payload.frame_mask = 0;
    ack.payload.rate_hint = 7;
    ack.payload.type = AckType::Ack;
    ack.payload.move_epoch = 0;
    ack.payload.rung_cmd = kRungCmdNone;
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    CHECK(c.onToneBurstAck(ack), "completion ACK should be consumed");

    CHECK(replacement_started && transmitted.size() == 2,
          "DELIVERED callback should safely submit a replacement message");
    auto replacement = v2::DataFrame::deserialize(transmitted.back());
    CHECK(replacement && replacement->seq == 1,
          "replacement should retain the next live ARQ identity");

    size_t original_delivered = 0;
    size_t replacement_submitted = 0;
    for (const auto& event : status_events) {
        if (event.text == "delivered-original" &&
            event.status == Connection::MessageTxStatus::DELIVERED) {
            ++original_delivered;
        }
        if (event.text == "delivered-replacement" &&
            event.status == Connection::MessageTxStatus::SUBMITTED) {
            ++replacement_submitted;
        }
    }
    CHECK(original_delivered == 1 && replacement_submitted == 1,
          "old delivery should publish once and preserve the new tracking record");
}

void test_terminal_file_failure_disconnects_to_reset_peer_assembler() {
    Connection c;

    std::vector<std::vector<Bytes>> bursts;
    std::vector<Bytes> standalone_frames;
    std::vector<bool> file_results;
    c.setTransmitCallback(
        [&](const Bytes& frame) { standalone_frames.push_back(frame); });
    c.setTransmitBurstCallback(
        [&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            bursts.push_back(frames);
        });
    c.setFileSentCallback(
        [&](bool success, const std::string&) { file_results.push_back(success); });
    c.setTransmitToneBurstAckCallback(
        [](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&) {});
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(c);

    TempPayloadFile payload("terminal_file_failure", 4096);
    CHECK(payload.dir.valid() && !payload.path.empty(),
          "terminal file fixture should be created");
    CHECK(c.sendFile(payload.path), "file transfer should enter the sender");
    CHECK(!bursts.empty() && !bursts[0].empty(),
          "file transfer should emit an initial physical group");
    CHECK(ConnectionAdaptiveTestAccess::rearmExactDataRound(
              c, std::vector<Bytes>{bursts[0][0]}, 100) == 1,
          "one file identity should be armed for terminal failure");
    ConnectionAdaptiveTestAccess::setArqMaxRetries(c, 1);
    ConnectionAdaptiveTestAccess::simulatePreviousBurstAired(c);
    c.tick(100);

    CHECK(file_results.size() == 1 && !file_results[0],
          "terminal file failure should publish exactly one failed result");
    CHECK(c.getState() == ConnectionState::DISCONNECTING,
          "failed file must disconnect even with move-epoch enabled so peer RX resets");
    CHECK(!standalone_frames.empty() &&
              v2::parseHeader(standalone_frames.back()).type == v2::FrameType::DISCONNECT,
          "terminal file failure should send DISCONNECT to reset peer assembler state");
}

void test_waiting_rebase_voice_has_per_outcome_event_identity() {
    Connection receiver;
    Connection sender;

    std::vector<ToneBurstAckPayload> voices;
    receiver.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& payload, bool inbound_group_complete) {
            if (payload.type == AckType::Nack &&
                payload.rung_cmd ==
                    ultra::waveform::tone_burst_ack::kRungCmdReserved) {
                CHECK(inbound_group_complete,
                      "WAITING-REBASE voice must retain completed-group provenance");
                voices.push_back(payload);
            }
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        receiver, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    auto unanchoredMember = [](uint16_t seq, uint8_t value) {
        auto frame = v2::makeFixedDataFrame(
            "K2DEF", "W1ABC", seq, Bytes{value}, CodeRate::R2_3);
        frame.flags = static_cast<uint8_t>(
            frame.flags | v2::epochToFlags(1) | v2::Flags::MORE_FRAG);
        return frame.serialize();
    };

    // The unified descriptor currently reports zero for every physical group.
    // Two independently completed group outcomes must still produce two voice
    // event identities while the era-base frame remains missing.
    receiver.onBurstGroupReceived(
        /*descriptor group_seq=*/0, {unanchoredMember(5, 0x55)},
        /*all_ok=*/true, /*quality=*/0.9f, /*frame_mask=*/0x1,
        /*group_size=*/1);
    receiver.onBurstGroupReceived(
        /*descriptor group_seq=*/0, {unanchoredMember(6, 0x66)},
        /*all_ok=*/true, /*quality=*/0.9f, /*frame_mask=*/0x1,
        /*group_size=*/1);

    CHECK(voices.size() == 2,
          "each unanchored physical group outcome must emit one WAITING-REBASE voice");
    CHECK(voices[0].group_seq == 0 && voices[1].group_seq == 1,
          "voice identity must advance mod-64 independently of descriptor group_seq");
    CHECK(voices[0].frame_mask == 0 && voices[1].frame_mask == 0 &&
              voices[0].rate_hint == 0 && voices[1].rate_hint == 0,
          "dedup identity must not alter the reserved voice wire contract");

    // Sender-side behavioral pin: the exact cached copy of event 0 expires the
    // era-base timer only once, while the next physical outcome (event 1) earns a
    // new prompt resend. This is the failure the descriptor's constant zero caused.
    std::vector<Bytes> sender_tx;
    sender.setTransmitCallback(
        [&](const Bytes& frame) { sender_tx.push_back(frame); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        sender, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::disableAdaptiveRate(sender);
    CHECK(ConnectionAdaptiveTestAccess::arqAckTimeout(sender) > 2000,
          "fixture needs a non-imminent era-base timer");
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(
              sender, Bytes(16, 0x42), v2::Flags::MORE_FRAG),
          "fixture era-base DATA must enter the sender ARQ");
    CHECK(sender_tx.size() == 1,
          "fixture must start with exactly one era-base transmission");

    ToneBurstAckDetection heard;
    heard.payload = voices[0];
    CHECK(sender.onToneBurstAck(heard),
          "first voice event must be consumed");
    sender.tick(1);
    CHECK(sender_tx.size() == 2,
          "first voice event must trigger a prompt era-base resend");

    CHECK(sender.onToneBurstAck(heard),
          "cached repeat of the first voice must still be consumed whole");
    sender.tick(1);
    CHECK(sender_tx.size() == 2,
          "cached repeat with the same event identity must not retrigger the resend");

    heard.payload = voices[1];
    CHECK(sender.onToneBurstAck(heard),
          "next physical group's voice must be consumed");
    sender.tick(1);
    CHECK(sender_tx.size() == 3,
          "next voice event identity must retrigger a prompt era-base resend");
}

void test_ofdm_connected_entry_does_not_emit_unsolicited_timing_anchor() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    ConnectionAdaptiveTestAccess::makeConnectedInitiator(c, WaveformMode::OFDM_CHIRP);

    ConnectionAdaptiveTestAccess::enterConnected(c);
    CHECK(tx_frames.empty(),
          "connected OFDM entry should not emit an unsolicited KEEPALIVE anchor");
}

void test_interactive_bootstrap_yield_stops_after_initiator_starts_data() {
    Connection idle;
    std::vector<Bytes> idle_tx;
    idle.setTransmitCallback([&](const Bytes& data) {
        idle_tx.push_back(data);
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        idle, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    idle.setHalfDuplexInteractive(true);
    idle.tick(1500);
    CHECK(idle_tx.size() == 1,
          "an interactive initiator with no DATA must still yield the bootstrap turn");
    auto turnover = v2::ControlFrame::deserialize(idle_tx.front());
    CHECK(turnover && turnover->type == v2::FrameType::TURNOVER,
          "the empty-initiator bootstrap frame must remain TURNOVER");

    Connection active;
    std::vector<Bytes> active_tx;
    active.setTransmitCallback([&](const Bytes& data) {
        active_tx.push_back(data);
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        active, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);
    active.setHalfDuplexInteractive(true);

    // Model a real sendFile/sendBinary start. The TNC can still hold a second
    // accumulated block outside Connection while this first block drains.
    ConnectionAdaptiveTestAccess::noteDataTurnPayloadStarted(active, 4097);
    CHECK(ConnectionAdaptiveTestAccess::interactiveInitiatorYieldDone(active),
          "starting DATA must retire the empty-initiator bootstrap choreography");
    active.tick(1500);
    CHECK(active_tx.empty(),
          "a momentarily empty Connection window after DATA must not emit a blind TURNOVER");

    auto request = v2::ControlFrame::makeTurnRequest("K2DEF", "W1ABC");
    active.onFrameReceived(request.serialize());
    CHECK(active_tx.size() == 1,
          "retiring the bootstrap yield must not block a real peer turn request");
    auto requested_turnover = v2::ControlFrame::deserialize(active_tx.front());
    CHECK(requested_turnover && requested_turnover->type == v2::FrameType::TURNOVER,
          "an explicit peer request must retain the normal fair TURNOVER path");
}

void test_normal_ofdm_ack_arms_full_anchor_expectation() {
    Connection c;
    std::vector<Bytes> tx_frames;
    int full_anchor_expectations = 0;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    c.setFullOFDMAnchorExpectedCallback([&]() {
        ++full_anchor_expectations;
    });
    ConnectionAdaptiveTestAccess::makeConnectedInitiator(c, WaveformMode::OFDM_CHIRP);

    auto ack = v2::ControlFrame::makeAck("W1ABC", "K2DEF", 7);
    ConnectionAdaptiveTestAccess::transmitFrame(c, ack.serialize());
    CHECK(tx_frames.size() == 1, "normal ACK should still transmit through Connection");
    CHECK(full_anchor_expectations == 1,
          "normal connected OFDM ACK should arm full-anchor expectation");

    auto disconnect_ack = v2::ControlFrame::makeAck(
        "W1ABC", "K2DEF", v2::DISCONNECT_SEQ);
    ConnectionAdaptiveTestAccess::transmitFrame(c, disconnect_ack.serialize());
    CHECK(full_anchor_expectations == 2,
          "disconnect sentinel ACK must arm full-anchor expectation for a duplicate request");

    auto turnover = v2::ControlFrame::makeTurnover("W1ABC", "K2DEF");
    ConnectionAdaptiveTestAccess::transmitFrame(c, turnover.serialize());
    CHECK(full_anchor_expectations == 3,
          "connected OFDM TURNOVER should arm full-anchor expectation before listening");

    auto turn_request = v2::ControlFrame::makeTurnRequest("W1ABC", "K2DEF");
    ConnectionAdaptiveTestAccess::transmitFrame(c, turn_request.serialize());
    CHECK(full_anchor_expectations == 4,
          "connected OFDM TURN_REQUEST should arm full-anchor expectation before listening");

    Connection metadata;
    int metadata_expectations = 0;
    int immediate_expectations = 0;
    metadata.setTransmitInfoCallback([&](const Bytes&, bool expect_full_anchor_after_tx) {
        if (expect_full_anchor_after_tx) {
            ++metadata_expectations;
        }
    });
    metadata.setFullOFDMAnchorExpectedCallback([&]() {
        ++immediate_expectations;
    });
    ConnectionAdaptiveTestAccess::makeConnectedInitiator(metadata, WaveformMode::OFDM_CHIRP);
    ConnectionAdaptiveTestAccess::transmitFrame(metadata, ack.serialize());
    CHECK(metadata_expectations == 1,
          "Connection should attach full-anchor expectation metadata to normal OFDM ACK");
    ConnectionAdaptiveTestAccess::transmitFrame(metadata, turnover.serialize());
    CHECK(metadata_expectations == 2,
          "Connection should attach full-anchor expectation metadata to TURNOVER");
    metadata.disconnect();
    CHECK(metadata.getState() == ConnectionState::DISCONNECTING &&
              metadata_expectations == 3,
          "DISCONNECT metadata must arm cold acquisition after the state enters DISCONNECTING");
    CHECK(immediate_expectations == 0,
          "metadata TX callback should defer full-anchor application to the transport TX edge");

    Connection mcdpsk;
    int mcdpsk_expectations = 0;
    mcdpsk.setFullOFDMAnchorExpectedCallback([&]() {
        ++mcdpsk_expectations;
    });
    ConnectionAdaptiveTestAccess::makeConnectedInitiator(mcdpsk, WaveformMode::MC_DPSK);
    ConnectionAdaptiveTestAccess::transmitFrame(mcdpsk, ack.serialize());
    CHECK(mcdpsk_expectations == 0,
          "non-OFDM ACK must not arm full-anchor expectation");
}

void test_normal_message_turn_yield_periodically_rearms_full_anchor() {
    Connection c;
    std::vector<Bytes> tx_frames;
    int full_anchor_expectations = 0;
    c.setTransmitCallback([&](const Bytes& data) {
        tx_frames.push_back(data);
    });
    c.setFullOFDMAnchorExpectedCallback([&]() {
        ++full_anchor_expectations;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    // Normal GUI messages do not enable the stronger half-duplex-interactive
    // B2F policy. A peer request must still yield the ordinary DATA turn.
    auto request = v2::ControlFrame::makeTurnRequest("K2DEF", "W1ABC");
    c.onFrameReceived(request.serialize());
    CHECK(tx_frames.size() == 1 &&
              v2::parseHeader(tx_frames.front()).type == v2::FrameType::TURNOVER,
          "an idle normal GUI sender must yield the DATA turn on peer request");
    CHECK(full_anchor_expectations == 1,
          "TURNOVER transmission must arm the first cold-acquire expectation");

    // The first one-shot may be consumed by a stray detect in the turnaround
    // gap. Periodic rearming must follow the yielded-turn state even though
    // half-duplex-interactive remains disabled.
    c.tick(1);
    CHECK(full_anchor_expectations == 2,
          "normal message turn reversal must immediately refresh cold acquisition");
    c.tick(399);
    CHECK(full_anchor_expectations == 2,
          "cold-acquire refresh must retain its 400 ms cadence");
    c.tick(1);
    CHECK(full_anchor_expectations == 3,
          "normal message turn reversal must keep rearming until peer DATA arrives");
}

void test_tone_ack_callback_marks_only_group_boundary_as_physically_complete() {
    Connection c;
    std::vector<bool> group_complete_contexts;
    c.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload&, bool inbound_group_complete) {
            group_complete_contexts.push_back(inbound_group_complete);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    auto grouped = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 0, Bytes{0x42}, CodeRate::R2_3);
    c.onBurstGroupReceived(/*group_seq=*/0, {grouped.serialize()},
                           /*all_ok=*/true, /*quality=*/0.95f,
                           /*frame_mask=*/0x1,
                           /*group_size=*/1, /*geometry_proven=*/true);
    CHECK(group_complete_contexts.size() == 1 && group_complete_contexts[0],
          "endGroupReceiveAndAck must mark its synchronous tone ACK as physically complete");

    const size_t before_unproven = group_complete_contexts.size();
    c.onBurstGroupReceived(/*group_seq=*/1, {},
                           /*all_ok=*/false, /*quality=*/0.0f,
                           /*frame_mask=*/0x0,
                           /*group_size=*/1, /*geometry_proven=*/false);
    CHECK(group_complete_contexts.size() > before_unproven,
          "an unproven group outcome must still drive normal ARQ feedback");
    for (size_t i = before_unproven; i < group_complete_contexts.size(); ++i) {
        CHECK(!group_complete_contexts[i],
              "unproven geometry must never claim a physically-safe ACK boundary");
    }

    const size_t before_classic = group_complete_contexts.size();
    auto classic = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 1, Bytes{0x43}, CodeRate::R2_3);
    c.onFrameReceived(classic.serialize());
    c.tick(10000);  // drain a delayed SACK if the direct frame did not ACK immediately
    CHECK(group_complete_contexts.size() > before_classic,
          "a classic DATA member must eventually request tone feedback");
    for (size_t i = before_classic; i < group_complete_contexts.size(); ++i) {
        CHECK(!group_complete_contexts[i],
              "timer/standalone tone ACK must retain asynchronous egress provenance");
    }

    const size_t before_physical_singleton = group_complete_contexts.size();
    auto physical_singleton = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 2, Bytes{0x44}, CodeRate::R2_3);
    physical_singleton.flags |= v2::Flags::MORE_FRAG;
    c.onFrameReceived(physical_singleton.serialize(),
                      /*physical_turn_complete=*/true);
    CHECK(group_complete_contexts.size() == before_physical_singleton + 1,
          "a physically-complete non-FINAL singleton must ACK exactly once immediately");
    CHECK(group_complete_contexts.back(),
          "a physically-complete singleton ACK must carry safe egress provenance");

    const size_t before_final_singleton = group_complete_contexts.size();
    auto final_singleton = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 3, Bytes{0x45}, CodeRate::R2_3);
    final_singleton.flags |= v2::Flags::FINAL;
    c.onFrameReceived(final_singleton.serialize(),
                      /*physical_turn_complete=*/true);
    CHECK(group_complete_contexts.size() == before_final_singleton + 1,
          "a physically-complete FINAL singleton must ACK exactly once");
    CHECK(group_complete_contexts.back(),
          "a FINAL singleton ACK must retain physical-boundary provenance");

    const size_t before_duplicate_singleton = group_complete_contexts.size();
    c.onFrameReceived(final_singleton.serialize(),
                      /*physical_turn_complete=*/true);
    CHECK(group_complete_contexts.size() == before_duplicate_singleton + 1,
          "a duplicate physical singleton must re-confirm the window exactly once");
    CHECK(group_complete_contexts.back(),
          "a duplicate singleton re-confirmation is still physically safe");

    const size_t before_final_group = group_complete_contexts.size();
    auto final_grouped = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 4, Bytes{0x46}, CodeRate::R2_3);
    final_grouped.flags |= v2::Flags::FINAL;
    c.onBurstGroupReceived(/*group_seq=*/4, {final_grouped.serialize()},
                           /*all_ok=*/true, /*quality=*/0.95f,
                           /*frame_mask=*/0x1,
                           /*group_size=*/1, /*geometry_proven=*/true);
    CHECK(group_complete_contexts.size() > before_final_group,
          "a FINAL member inside a completed burst must emit tone feedback");
    for (size_t i = before_final_group; i < group_complete_contexts.size(); ++i) {
        CHECK(group_complete_contexts[i],
              "FINAL-immediate and boundary ACKs share completed-burst provenance");
    }

    const size_t before_anchored_backstop = group_complete_contexts.size();
    // A sender whose resend leaves room for the longest re-confirm (anchoredBackstopReconfirmFits):
    // this check is about the ACK's content, not its timing.
    ConnectionAdaptiveTestAccess::setFlatAckTimeout(c, 30000);
    ConnectionAdaptiveTestAccess::makePeerIss(c);
    c.noteAnchoredBurstNoGroup();
    CHECK(group_complete_contexts.size() > before_anchored_backstop,
          "an anchored no-group burst must emit its recovery tone feedback");
    for (size_t i = before_anchored_backstop;
         i < group_complete_contexts.size(); ++i) {
        CHECK(!group_complete_contexts[i],
              "anchored no-group recovery is a timer event, not physical-boundary proof");
    }

    const size_t before_payload_seen_backstop = group_complete_contexts.size();
    c.noteAnchoredBurstNoGroup(/*payload_seen=*/true);
    CHECK(group_complete_contexts.size() > before_payload_seen_backstop,
          "payload-aware backstop must still emit the cumulative recovery ACK");
    for (size_t i = before_payload_seen_backstop;
         i < group_complete_contexts.size(); ++i) {
        CHECK(!group_complete_contexts[i],
              "payload-aware timer ACK remains asynchronous despite selector suppression");
    }
}

// BUG-BACKSTOP-RACES-RTO: the anchored-burst backstop fires 14.6 s after the anchor; a pure
// re-confirm keyed then lands on the sender's resend of a short group (RTO 8-16 s) and is heard by
// nobody, while blanking this end's receive of the resend's head. Withheld when it cannot end
// before the resend; sent when it can; a backstop that decoded payload still acknowledges it.
void test_anchored_backstop_withholds_reconfirm_that_cannot_end_before_resend() {
    // Marginal fading channel: 4-frame QPSK R1/2 groups at 5 dB (the 100 ms ACK rung, 3.4 s).
    Connection marginal;
    std::vector<ToneBurstAckPayload> marginal_acks;
    marginal.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { marginal_acks.push_back(ack); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        marginal, CodeRate::R1_2, 5.0f, 0.45f, Modulation::QPSK);
    std::vector<Bytes> group;
    for (uint16_t seq = 0; seq < 4; ++seq) {
        auto frame = v2::makeFixedDataFrame("K2DEF", "W1ABC", seq,
                                            Bytes{static_cast<uint8_t>(0x30 + seq)},
                                            CodeRate::R1_2);
        frame.flags |= v2::Flags::MORE_FRAG;
        group.push_back(frame.serialize());
    }
    marginal.onBurstGroupReceived(/*group_seq=*/0, group, /*all_ok=*/true, /*quality=*/0.9f,
                                  /*frame_mask=*/0xF,
                                  /*group_size=*/4, /*geometry_proven=*/true);
    const size_t before = marginal_acks.size();
    ConnectionAdaptiveTestAccess::makePeerIss(marginal);
    marginal.noteAnchoredBurstNoGroup();
    CHECK(marginal_acks.size() == before,
          "a re-confirm that would still be on the air at the sender's resend must be withheld");
    marginal.noteAnchoredBurstNoGroup(/*payload_seen=*/true);
    CHECK(marginal_acks.size() == before,
          "a backstop with decoded payload is withheld too when it cannot end before the resend");

    // A sender whose resend comes 24.4 s after key-up (an 8-frame QPSK R1/2 group at the
    // production defaults): even the longest staircase ACK (3.4 s) ends before it.
    Connection strong;
    std::vector<ToneBurstAckPayload> strong_acks;
    strong.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { strong_acks.push_back(ack); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        strong, CodeRate::R1_2, 22.0f, 0.05f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::setFlatAckTimeout(strong, 24398);
    ConnectionAdaptiveTestAccess::makePeerIss(strong);
    strong.noteAnchoredBurstNoGroup();
    CHECK(!strong_acks.empty(), "a re-confirm that fits before the sender's resend must be sent");
    const size_t before_payload = strong_acks.size();
    strong.noteAnchoredBurstNoGroup(/*payload_seen=*/true);
    CHECK(strong_acks.size() > before_payload,
          "a backstop with decoded payload that fits acknowledges it");
}

// BUG-SENDER-BACKSTOP-STEALS-ACK: while this end holds the DATA turn the peer sends no
// group, so an anchored no-group event is a false chirp lock. The station must not answer it: its
// "re-confirm" would key as its own burst ends - on top of the peer's ACK of that burst.
void test_anchored_backstop_ignored_while_holding_the_data_turn() {
    Connection sender;
    std::vector<ToneBurstAckPayload> acks;
    sender.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { acks.push_back(ack); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        sender, CodeRate::R3_4, 20.0f, 0.05f, Modulation::QPSK);  // the ISS: holds the DATA turn
    ConnectionAdaptiveTestAccess::setFlatAckTimeout(sender, 30000);
    sender.noteAnchoredBurstNoGroup();
    sender.noteAnchoredBurstNoGroup(/*payload_seen=*/true);
    CHECK(acks.empty(), "a station holding the DATA turn must not re-confirm on a false anchor");
    // The same event at the receiving station (the peer holds the turn) is answered.
    ConnectionAdaptiveTestAccess::makePeerIss(sender);
    sender.noteAnchoredBurstNoGroup();
    CHECK(!acks.empty(), "the receiving station still re-confirms an anchored no-group burst");
}

void test_software_alc_uses_current_partial_group_delivery_provenance() {
    Connection c;
    std::vector<ToneBurstAckPayload> acks;
    c.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { acks.push_back(ack); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QAM8);

    uint16_t next_seq = 0;
    auto twoDecodedFrames = [&]() {
        std::vector<Bytes> frames;
        for (int i = 0; i < 2; ++i) {
            auto frame = v2::makeFixedDataFrame(
                "K2DEF", "W1ABC", next_seq++, Bytes{static_cast<uint8_t>(0x60 + i)},
                CodeRate::R2_3);
            frame.flags |= v2::Flags::MORE_FRAG;
            frames.push_back(frame.serialize());
        }
        return frames;
    };
    auto deliverPartialLowGroup = [&](uint32_t verdict_seq) {
        c.setRxLevelVerdict(
            static_cast<int>(connection_policy::RxLevelVerdict::LOW), verdict_seq);
        c.onBurstGroupReceived(
            /*group_seq=*/0, twoDecodedFrames(), /*all_ok=*/false,
            /*quality=*/0.0f, /*frame_mask=*/0x3,
            /*group_size=*/8, /*geometry_proven=*/true);
    };

    deliverPartialLowGroup(/*verdict_seq=*/1);
    CHECK(!acks.empty() &&
              acks.back().drive_advisory ==
                  ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
          "first LOW partial group must respect the two-group ALC hysteresis");

    deliverPartialLowGroup(/*verdict_seq=*/2);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryUp,
          "second LOW partial group with decoded DATA must advise UP even though quality is 0");

    // Re-feeding the prior measurement sequence must not turn new decoded DATA
    // into another drive step. The modem binding can do this when a callback has
    // no fresh per-burst level estimate.
    deliverPartialLowGroup(/*stale verdict_seq=*/2);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
          "a new group without a fresh level verdict must not reuse prior ALC evidence");

    // The LOW streak is intentionally still armed, but this timer/backstop ACK has
    // no current decoder callback. It must not turn old evidence into a new UP step.
    const size_t before_async = acks.size();
    // A sender whose resend leaves room for the longest re-confirm (anchoredBackstopReconfirmFits):
    // this check is about the ACK's content, not its timing.
    ConnectionAdaptiveTestAccess::setFlatAckTimeout(c, 30000);
    ConnectionAdaptiveTestAccess::makePeerIss(c);
    c.noteAnchoredBurstNoGroup();
    CHECK(acks.size() > before_async,
          "anchored no-group backstop must emit a cumulative tone ACK");
    for (size_t i = before_async; i < acks.size(); ++i) {
        CHECK(acks[i].drive_advisory ==
                  ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
              "non-group ACK must not inherit a prior group's ALC UP advisory");
    }

    // A fresh LOW measurement on a zero-delivery group is a fade crater, not
    // workable level evidence. It must HOLD and clear the accumulated LOW streak.
    c.setRxLevelVerdict(
        static_cast<int>(connection_policy::RxLevelVerdict::LOW), /*seq=*/3);
    c.onBurstGroupReceived(
        /*group_seq=*/0, {}, /*all_ok=*/false, /*quality=*/0.0f,
        /*frame_mask=*/0, /*group_size=*/8,
        /*geometry_proven=*/true);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
          "zero-delivery LOW crater must fail closed to HOLD");

    deliverPartialLowGroup(/*verdict_seq=*/4);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
          "first workable LOW after a crater must restart hysteresis at one");
    deliverPartialLowGroup(/*verdict_seq=*/5);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryUp,
          "second workable LOW after crater reset must advise UP");

    // Fast-attack CLIPPED remains immediate for a real group, but it is subject
    // to the same no-stale-carry rule as UP on a later asynchronous ACK.
    c.setRxLevelVerdict(
        static_cast<int>(connection_policy::RxLevelVerdict::CLIPPED), /*seq=*/6);
    c.onBurstGroupReceived(
        /*group_seq=*/0, twoDecodedFrames(), /*all_ok=*/false,
        /*quality=*/0.0f, /*frame_mask=*/0x3,
        /*group_size=*/8, /*geometry_proven=*/true);
    CHECK(acks.back().drive_advisory ==
              ultra::waveform::tone_burst_ack::kDriveAdvisoryDown,
          "fresh CLIPPED group must retain immediate ALC DOWN behavior");
    const size_t before_clipped_async = acks.size();
    // A sender whose resend leaves room for the longest re-confirm (anchoredBackstopReconfirmFits):
    // this check is about the ACK's content, not its timing.
    ConnectionAdaptiveTestAccess::setFlatAckTimeout(c, 30000);
    ConnectionAdaptiveTestAccess::makePeerIss(c);
    c.noteAnchoredBurstNoGroup();
    CHECK(acks.size() > before_clipped_async,
          "post-CLIPPED backstop must still emit its cumulative ACK");
    for (size_t i = before_clipped_async; i < acks.size(); ++i) {
        CHECK(acks[i].drive_advisory ==
                  ultra::waveform::tone_burst_ack::kDriveAdvisoryHold,
              "non-group ACK must not inherit a prior group's ALC DOWN advisory");
    }
}

void test_physical_tail_acks_prior_orphan_payload_cumulatively() {
    Connection c;
    std::vector<ToneBurstAckPayload> acks;
    std::vector<bool> physical_contexts;
    c.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool inbound_group_complete) {
            acks.push_back(ack);
            physical_contexts.push_back(inbound_group_complete);
        });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        c, CodeRate::R2_3, 20.0f, 0.30f, Modulation::QPSK);

    // Model descriptor/head loss: seq0 is the hole, while independently-decoded
    // fallback members update the ARQ window without a trustworthy boundary.
    for (uint16_t seq = 1; seq <= 3; ++seq) {
        auto orphan = v2::makeFixedDataFrame(
            "K2DEF", "W1ABC", seq, Bytes{static_cast<uint8_t>(0x40 + seq)},
            CodeRate::R2_3);
        orphan.flags |= v2::Flags::MORE_FRAG;
        c.onFrameReceived(orphan.serialize(), /*physical_turn_complete=*/false);
    }
    CHECK(acks.empty(),
          "unmarked orphan DATA must not authorize reverse egress mid-burst");

    auto tail = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 4, Bytes{0x44}, CodeRate::R2_3);
    tail.flags |= static_cast<uint8_t>(v2::Flags::MORE_FRAG |
                                      v2::Flags::PHYSICAL_BURST_END);
    c.onFrameReceived(tail.serialize(), /*physical_turn_complete=*/true);

    CHECK(acks.size() == 1 && physical_contexts.size() == 1,
          "decoded physical tail must emit exactly one immediate cumulative ACK");
    CHECK(physical_contexts[0],
          "tail-triggered cumulative ACK must carry safe physical-boundary provenance");
    CHECK(acks[0].frame_mask == 0x001E,
          "tail ACK must preserve all decoded survivors and select only the missing head");
}

void test_latent_candidate_geometry_matches_receiver_configured_wire_profile() {
    // Candidate pricing is the production wire profile: the compact turbo frame's payload
    // (ofdmSessionPayloadCapacity) less the FILE_DATA header, at the default cw per rung.
    Connection baseline_rx;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(
        baseline_rx, CodeRate::R3_4, 20.0f, 0.30f, Modulation::QPSK);
    const auto baseline_qpsk = ConnectionAdaptiveTestAccess::latentCandidateGeometry(
        baseline_rx, Modulation::QPSK, CodeRate::R3_4,
        /*force_full_group_start=*/false);
    const auto baseline_8psk = ConnectionAdaptiveTestAccess::latentCandidateGeometry(
        baseline_rx, Modulation::QAM8, CodeRate::R2_3,
        /*force_full_group_start=*/true);
    // QPSK R3/4 cw8: 8 x 60 - 8 - 5 = 467 B; 8PSK R2/3 cw12: 12 x 54 - 8 - 5 = 635 B.
    const auto useful = [](CodeRate rate, int cw) {
        return static_cast<long>(v2::ofdmSessionPayloadCapacity(rate, cw) -
                                 FileTransferController::FILE_DATA_OVERHEAD);
    };
    CHECK(baseline_qpsk.cw_count == 8 &&
              std::lround(baseline_qpsk.value.useful_bytes_per_frame) ==
                  useful(CodeRate::R3_4, 8),
          "default selector candidate must remain QPSK R3/4 cw8 at the compact frame's "
          "useful bytes");
    CHECK(baseline_8psk.cw_count == 12 &&
              std::lround(baseline_8psk.value.useful_bytes_per_frame) ==
                  useful(CodeRate::R2_3, 12),
          "default selector candidate must remain 8PSK R2/3 cw12 at the compact frame's "
          "useful bytes");
}

} // namespace

// A data-mode change re-queues the file's pending chunks exactly when the ARQ abandons the frames
// that carry them. A modulation-only move (32QAM R2/3 -> 16QAM R2/3, both 16 codewords) keeps the
// ARQ's in-flight frames; a file layer rewound anyway re-sent their bytes as new frames, its
// sent/acked ledger fell behind the ARQ's, the next real abort re-queued nothing and a chunk was
// lost while the sender reported the file complete (GUI, ITU Good dip, seed 47).
void test_mod_only_move_keeps_the_file_ledger_with_the_arq() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 22.0f, 0.10f,
                                                    Modulation::QAM32);
    ConnectionAdaptiveTestAccess::applyDataMode(c, Modulation::QAM32, CodeRate::R2_3, 16);
    TempPayloadFile payload("mod_only_ledger", 20000);
    CHECK(payload.dir.valid() && !payload.path.empty(), "temp payload file should be created");
    ConnectionAdaptiveTestAccess::startFile(c, payload.path);
    ConnectionAdaptiveTestAccess::pumpFile(c);
    const uint32_t pending = ConnectionAdaptiveTestAccess::filePendingChunks(c);
    const size_t in_flight = ConnectionAdaptiveTestAccess::arqInFlightBytes(c);
    const size_t remaining = ConnectionAdaptiveTestAccess::fileRemainingBytes(c);
    CHECK(pending > 0 && in_flight > 0, "fixture: file chunks are in flight in the ARQ");

    ConnectionAdaptiveTestAccess::applyDataMode(c, Modulation::QAM16, CodeRate::R2_3, 16);
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == in_flight,
          "a modulation-only move keeps the ARQ's in-flight frames (same payload capacity)");
    CHECK(ConnectionAdaptiveTestAccess::filePendingChunks(c) == pending &&
              ConnectionAdaptiveTestAccess::fileRemainingBytes(c) == remaining,
          "so the file layer keeps them pending: no rewind, no second copy of their bytes");

    ConnectionAdaptiveTestAccess::applyDataMode(c, Modulation::QAM16, CodeRate::R3_4, 16);
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(c) == 0,
          "a rate change abandons the in-flight frames");
    CHECK(ConnectionAdaptiveTestAccess::filePendingChunks(c) == 0 &&
              ConnectionAdaptiveTestAccess::fileRemainingBytes(c) > remaining,
          "and the file layer re-queues exactly their chunks");
}

// BUG-TEARDOWN-ACK-SEQ-ONLY: a SACK typed ACK at base 0xFFFF (SelectiveRepeatARQ::sendSack while its
// receiver has nothing in order) carries the close's seq. It neither completes this station's close nor
// passes the teardown quarantine either way; the close's ACK (makeAck at the sentinel) does.
void test_sack_at_sentinel_base_is_not_the_close_ack() {
    auto sackAtSentinel = [](const char* from, const char* to) {
        auto f = v2::ControlFrame::makeNack(from, to, v2::DISCONNECT_SEQ, 0x2);
        f.type = v2::FrameType::ACK;
        return f.serialize();
    };
    // The close's ACK names its sender (INV-STATION-ID-001); a bare ACK at the sentinel is not one.
    const Bytes close_ack = v2::ControlFrame::makeCloseAck("K2DEF", "W1ABC").serialize();
    CHECK(!v2::isDisconnectTeardownFrame(
              v2::ControlFrame::makeAck("K2DEF", "W1ABC", v2::DISCONNECT_SEQ).serialize()),
          "a bare ACK at DISCONNECT_SEQ (no station ID) is not the close's ACK");
    CHECK(v2::isDisconnectTeardownFrame(close_ack) &&
              v2::isDisconnectTeardownFrame(v2::ControlFrame::makeDisconnect("K2DEF", "W1ABC").serialize()) &&
              !v2::isDisconnectTeardownFrame(sackAtSentinel("K2DEF", "W1ABC")) &&
              !v2::isDisconnectTeardownFrame(v2::ControlFrame::makeAck("K2DEF", "W1ABC", 7).serialize()),
          "isDisconnectTeardownFrame: the DISCONNECT and its ACK, never a SACK at base 0xFFFF");

    Connection c;
    std::vector<Bytes> tx;
    c.setTransmitCallback([&](const Bytes& d) { tx.push_back(d); });
    ConnectionAdaptiveTestAccess::makeConnectedInitiator(c, WaveformMode::OFDM_CHIRP);
    c.disconnect();
    CHECK(c.getState() == ConnectionState::DISCONNECTING, "the close starts");
    c.onFrameReceived(sackAtSentinel("K2DEF", "W1ABC"), false);
    CHECK(c.getState() == ConnectionState::DISCONNECTING,
          "a SACK at base 0xFFFF does not complete the close");
    const size_t before = tx.size();
    ConnectionAdaptiveTestAccess::transmitFrame(c, sackAtSentinel("W1ABC", "K2DEF"));
    CHECK(tx.size() == before, "nor does one leave through the teardown quarantine");
    c.onFrameReceived(close_ack, false);
    CHECK(c.getState() == ConnectionState::DISCONNECTED, "the close's ACK completes it");
}

// Station identification (INV-STATION-ID-001): once the interval has passed, the sender's IDENT is
// handed to the frontend just before the data burst it heads (one per interval), names this
// station, and nothing is handed over before the interval.
void test_station_id_leads_the_data_burst() {
    // not due (8 min not passed); due (interval 0); first-early (8 min, but the station named itself
    // at the connect only in a tone CONNECT_ACK: its first ID is due at once).
    for (const int arm : {0, 1, 2}) {
        const bool due = arm != 0;
        Connection c;
        std::vector<std::string> order;
        std::vector<Bytes> idents;
        c.setTransmitCallback([](const Bytes&) {});
        c.setTransmitBurstCallback([&](const std::vector<Bytes>&, uint16_t, uint8_t) {
            order.push_back("burst");
        });
        c.setStationIdLeadCallback([&](const Bytes& ident) -> uint32_t {
            if (ident.empty()) return 0;
            idents.push_back(ident);
            order.push_back("ident");
            return 400;
        });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 20.0f, 0.30f,
                                                        Modulation::QPSK);
        if (arm == 1) c.setStationIdIntervalMs(0);
        if (arm == 2) ConnectionAdaptiveTestAccess::setStationIdFirstEarly(c, true);
        TempPayloadFile payload(arm == 0 ? "station_id_not_due"
                                         : (arm == 1 ? "station_id_due" : "station_id_first_early"),
                                8 * 1024);
        CHECK(payload.dir.valid() && !payload.path.empty(), "temp payload file should be created");
        ConnectionAdaptiveTestAccess::startFile(c, payload.path);
        ConnectionAdaptiveTestAccess::pumpFile(c);
        CHECK(!order.empty() && order.back() == "burst", "a data burst goes out");
        if (!due) {
            CHECK(idents.empty() && c.stationIdsSent() == 0,
                  "before the interval no IDENT is handed over");
            continue;
        }
        CHECK(idents.size() == 1 && c.stationIdsSent() == 1, "one IDENT for the burst");
        CHECK(order.size() >= 2 && order[0] == "ident" && order[1] == "burst",
              "the IDENT is handed over before the burst it heads");
        const auto frame = v2::ControlFrame::deserialize(idents[0]);
        CHECK(frame && frame->type == v2::FrameType::IDENT &&
                  v2::stationIdOf(*frame) == std::optional<std::string>("W1ABC"),
              "the IDENT names this station");
    }
}

int main() {
    // The receiver-side ALC provenance regression below exercises the production
    // default deterministically even when the invoking shell carries an opt-out.
    setenv("ULTRA_SOFTWARE_ALC", "1", 1);
    // Candidate-geometry tests pin the production base ceiling before its
    // function-local static is first read.
    unsetenv("ULTRA_MAX_BURST_AIRTIME_MS");

    test_local_mode_change_ack_reconfigures_arq();
    test_local_mode_change_timeout_keeps_current_arq_mode();
    test_mode_change_retry_waits_for_clear_channel_without_spending_budget();
    test_remote_mode_change_reconfigures_arq();
    test_remote_mode_change_ack_is_single_by_default();
    test_mode_change_retry_holds_while_tx_keyed();
    test_mode_change_fading_byte_is_one_value();
    test_fading_reading_is_per_session();
    test_lost_descriptor_prior_matches_the_unmeasured_sender();
    test_pacing_doppler_is_the_design_point_without_a_verdict();
    test_duplicate_mode_change_single_reack_no_reapply();
    test_wide_ofdm_prices_the_receiver_ack_hold();
    test_control_ack_frame_does_not_retire_data();
    test_accepted_ofdm_data_sync_keeps_reactive_ack_without_proactive_tx();
    test_accepted_ofdm_data_sync_does_not_clear_non_ofdm_cache();
    test_all_failed_burst_group_is_not_handshake_evidence();
    test_only_established_peer_burst_frame_confirms_handshake();
    test_only_established_peer_classic_frame_confirms_handshake();
    test_duplicate_connect_replays_cached_connect_ack_without_confirming();
    test_stop_tx_keeps_cached_connect_ack_replay();
    test_duplicate_connect_replays_once_per_peer_transmission();
    test_connect_retry_interval_is_control_airtime_derived();
    test_narrowband_connect_airtime_is_narrowband_profile();
    test_disconnect_lost_ack_recovers_without_retry_grace_phase_lock();
    test_disconnect_timing_scope_and_timeout_budget();
    test_disconnect_retries_and_ack_copies_obey_half_duplex_gates();
    test_disconnect_grace_is_egress_exclusive_and_crossed_close_is_reactive();
    test_local_close_fires_before_teardown_and_disconnect();
    test_disconnect_teardown_phase_quarantines_rx_and_all_non_close_egress();
    test_sack_at_sentinel_base_is_not_the_close_ack();
    test_disconnect_responder_grace_covers_long_cca_deferred_retry();
    test_disconnect_supports_synchronous_host_loopback();
    test_responder_handshake_timer_does_not_false_confirm();
    test_zero_progress_round_counter_g42_protective();
    test_descriptor_switch_commits_locally_at_clean_boundary();
    test_station_id_leads_the_data_burst();
    test_silent_escape_never_unilaterally_descriptor_switches();
    test_descriptor_adopt_reconfigures_receiver_without_ack();
    test_stale_epoch_tone_ack_has_no_connection_side_effects();
    test_file_cancel_keeps_the_move_epoch();
    test_latent_rate_consumes_exact_group_geometry_and_resets_per_qso();
    test_latent_startup_probe_is_one_group_and_fails_closed();
    test_latent_unproven_verdict_keeps_the_last_command();
    test_anchored_backstop_ignored_while_holding_the_data_turn();
    test_forced_connect_ack_conflict_fails_closed();
    test_startup_probe_sender_guards_and_timeout_rollback();
    test_authority_climb_prices_the_real_file_tail();
    test_smallest_geometry_carries_file_start_and_fragments_messages();
    test_queued_file_start_failure_reports_terminal_result();
    test_empty_message_requests_are_rejected_atomically();
    test_deferred_queue_refuses_newest_and_abort_fails_every_accepted_message();
    test_reset_terminal_fails_accepted_queued_message();
    test_accepted_queued_start_failure_reports_terminal_status();
    test_deferred_payload_fifo_survives_failed_head_and_new_submission();
    test_midwindow_message_geometry_change_regrids_object_and_delivers_once();
    test_message_geometry_regrid_recuts_fragments_at_new_capacity();
    test_message_geometry_regrid_is_bounded_then_fails_closed();
    test_receiver_suppresses_duplicate_message_object();
    test_commanded_rate_move_keeps_the_message();
    test_submitted_status_reset_runs_after_physical_handoff();
    test_failure_batch_precedes_reentrant_replacement_submission();
    test_delivered_status_reset_runs_after_ack_unwind();
    test_file_and_payload_queues_preserve_cross_class_fifo();
    test_file_start_respects_reversed_data_turn_without_prior_local_backlog();
    test_queued_file_dropped_reports_failure();
    test_file_cancel_acts_only_on_the_transfer_it_names();
    test_same_epoch_rebase_preserves_multiwindow_message_prefix();
    test_move_epoch_rebase_drops_stale_message_prefix();
    test_timeout_batch_waits_for_post_tick_flush_and_discards_obsolete_geometry();
    test_timeout_repair_batch_is_capped_before_retry_commit();
    test_silent_singleton_resend_carries_descriptor();
    test_arq_control_feedback_does_not_arm_data_ack_monitor();
    test_data_ack_monitor_arms_before_synchronous_transport_callback();
    test_full_repair_timing_uses_encoder_samples_and_respects_ceiling();
    test_small_near_awgn_file_goes_in_burst_groups();
    test_narrow_ofdm_keeps_its_waveform_specific_timeout();
    test_mcdpsk_data_arms_one_waveform_specific_monitor_per_physical_turn();
    test_mcdpsk_ack_answering_the_round_repairs_its_lost_tail();
    test_synchronous_burst_ack_cannot_overwrite_outer_committed_frames();
    test_single_frame_message_carries_turn_end_marker();
    test_connect_answered_only_when_taking_calls();
    test_midwindow_binary_geometry_change_regrids_block();
    test_binary_geometry_regrid_resumes_from_confirmed_prefix();
    test_object_after_abandoned_file_is_delivered_whole();
    test_object_size_bound_on_both_ends();
    test_salvaged_file_frame_never_completes_a_stale_object();
    test_mcdpsk_message_fragments_burst();
    test_orphaned_data_turn_is_granted();
    test_receiver_declares_lost_peer_only_past_the_retry_budget();
    test_sender_declares_lost_peer_on_total_silence();
    test_peer_closed_reported_at_grace_start();
    test_call_ends_close_grace();
    test_first_connect_listens_before_keying();
    test_tx_backlog_counts_caller_bytes();
    test_tone_ack_capped_to_sender_deadline();
    test_connect_retry_listens_before_talking();
    test_connect_retry_hears_the_peer_through_the_decoder();
    test_unconfirmed_responder_asks_for_turn();
    test_ack_revealed_hole_refill_is_a_warm_group();
    test_ack_revealed_repair_turn_fills_the_normal_budget();
    test_fragment_tail_hole_repairs_immediately_and_uses_one_frame_rto();
    test_file_tail_identical_keepalive_sack_retries_hole();
    test_terminal_tail_failure_aborts_suspended_window_and_rebases_next_payload();
    test_turn_refill_terminal_failure_discards_open_burst();
    test_terminal_base_hole_with_sacked_suffix_reports_once_and_reentrant_send_rebases();
    test_delivered_status_callback_can_send_without_corrupting_tracking();
    test_terminal_file_failure_disconnects_to_reset_peer_assembler();
    test_waiting_rebase_voice_has_per_outcome_event_identity();
    test_ofdm_connected_entry_does_not_emit_unsolicited_timing_anchor();
    test_interactive_bootstrap_yield_stops_after_initiator_starts_data();
    test_normal_ofdm_ack_arms_full_anchor_expectation();
    test_normal_message_turn_yield_periodically_rearms_full_anchor();
    test_tone_ack_callback_marks_only_group_boundary_as_physically_complete();
    test_anchored_backstop_withholds_reconfirm_that_cannot_end_before_resend();
    test_software_alc_uses_current_partial_group_delivery_provenance();
    test_physical_tail_acks_prior_orphan_payload_cumulatively();
    test_latent_candidate_geometry_matches_receiver_configured_wire_profile();
    test_mod_only_move_keeps_the_file_ledger_with_the_arq();

    if (tests_failed != 0) {
        std::cout << "ConnectionAdaptive: " << tests_failed << "/" << tests_run
                  << " failed\n";
        return 1;
    }

    std::cout << "ConnectionAdaptive: " << tests_run << "/" << tests_run
              << " passed\n";
    return 0;
}
