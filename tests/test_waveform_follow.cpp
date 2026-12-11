// Waveform follow: a session crosses between MC-DPSK and OFDM as the channel
// moves (docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md, INV-FOLLOW-001).
//
// Its own binary because follow rides the receiver-authority ACK word: the commands are the
// authority's rung bits. This binary runs the production defaults
// (authority on, the production stack), the configuration follow ships in.

#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "helpers/temp_dir.hpp"
#include "ultra/logging.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <vector>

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

}  // namespace

namespace ultra {
namespace protocol {

struct ConnectionAdaptiveTestAccess {
    static int physicalDataFrameCWCount(const Connection& c) {
        return c.data_frame_cw_count_;
    }
    static Modulation robustControlModulation(const Connection& c) {
        return c.robustControlModulation();
    }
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

    static void makeConnectedOFDM(Connection& c,
                                  CodeRate rate,
                                  float snr = 15.0f,
                                  float fading = 0.05f,
                                  Modulation modulation = Modulation::DQPSK) {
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

    // The other end of makeConnectedOFDM's session: K2DEF, the responder, not holding the turn.
    static void makeConnectedOFDMPeer(Connection& c, CodeRate rate, Modulation modulation) {
        makeConnectedOFDM(c, rate, 15.0f, 0.4f, modulation);
        c.local_call_ = "K2DEF";
        c.remote_call_ = "W1ABC";
        c.is_initiator_ = false;
        c.turn_.setLocalHolds(false);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }

    static size_t pendingFragments(const Connection& c) { return c.pending_tx_fragments_.size(); }
    static void armTurnGuard(Connection& c, uint32_t ms) { c.armDataTurnTxGuard(ms); }
    static uint32_t noteKeydown(Connection& c, const std::vector<Bytes>& frames) {
        return c.noteDataBurstKeydown(frames, /*force_full_group_start=*/false);
    }
    static uint32_t sinceBurstEndMs(const Connection& c) { return c.elapsedSinceLastDataBurstEndMs(); }
    static uint32_t& msSincePeerHeard(Connection& c) { return c.ms_since_peer_heard_; }
    static size_t nextFragmentIdx(const Connection& c) { return c.next_fragment_idx_; }

    static void makeConnectedNarrowOFDM(Connection& c) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::OFDM_NARROW;
        c.data_modulation_ = Modulation::QPSK;
        c.data_code_rate_ = CodeRate::R1_2;
        c.data_frame_cw_count_ = v2::kDefaultFixedFrameCodewords;
        c.config_.fixed_frame_codewords = v2::kDefaultFixedFrameCodewords;
        c.measured_snr_db_ = 12.0f;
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
        c.data_modulation_ = Modulation::MFSK16_FAST;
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

    // One physical round as the file/message pump builds it: buffered, then flushed.
    static bool sendBufferedSingleFrame(Connection& c, const Bytes& payload) {
        c.burst_mode_active_ = true;
        c.burst_tx_buffer_.clear();
        const bool ok = c.arq_.sendFixedDataWithFlags(payload, 0);
        c.flushBurstBuffer();
        c.burst_mode_active_ = false;
        return ok;
    }

    // ── Waveform follow ──
    static void makeLocalIrsWaitingForTurn(Connection& c) {
        c.turn_.setLocalHolds(false);
        c.turn_.setYieldedWaiting(false);
        c.turn_.setRequestPending(false);
        c.turn_request_holdoff_ms_ = 0;
        c.handshake_confirmed_ = true;
    }
    static uint32_t turnRequestRetransmitMs(const Connection& c) {
        return c.turnRequestRetransmitMs();
    }
    static uint32_t lightTurnRequestRetransmitMs(const Connection& c) {
        return c.lightTurnRequestRetransmitMs();
    }
    static uint32_t robustControlRoundTripMs(const Connection& c, Modulation mod) {
        return c.robustControlRoundTripMs(mod);
    }
    static void setArqWindow(Connection& c, size_t window, uint32_t timeout_ms) {
        c.arq_.setWindowSize(window);
        c.arq_.setAckTimeout(timeout_ms);
    }
    static void notePeerHeard(Connection& c) { c.notePeerHeard(); }
    // A receiver-commanded rung requested by MODE_CHANGE, then applied when its ACK arrives.
    static void commandedModeChangeAcked(Connection& c, Modulation mod, CodeRate rate) {
        c.receiver_commanded_geometry_change_ = true;
        c.requestModeChange(mod, rate, 10.0f, 0);
        c.receiver_commanded_geometry_change_ = false;
        c.commitPendingModeChange("ACKed");
    }
    static void allowWaveformFollow(Connection& c) {
        c.waveform_follow_allowed_ = true;
        c.up_crossing_gate_.reset();
    }
    static WaveformMode negotiatedMode(const Connection& c) { return c.negotiated_mode_; }
    static Modulation dataModulation(const Connection& c) { return c.data_modulation_; }
    static CodeRate dataCodeRate(const Connection& c) { return c.data_code_rate_; }
    static int dataFrameCodewords(const Connection& c) { return c.data_frame_cw_count_; }
    static bool obeyCrossing(Connection& c, uint8_t word) {
        return c.maybeObeyCrossingCommand(word, "test");
    }
    // A receiver-authority (OFDM rung) command read from a tone ACK.
    static void obeyAuthority(Connection& c, uint8_t rung, bool accepted_clean_round) {
        c.maybeObeyAuthorityCommand(rung, accepted_clean_round);
    }
    static bool startFile(Connection& c, const std::string& path) {
        return c.file_transfer_.startSend(path);
    }
    static void pumpFile(Connection& c) { c.sendNextFileChunk(); }
    static bool fileFullyChunked(const Connection& c) {
        const auto p = c.file_transfer_.getProgress();
        return p.total_bytes > 0 && p.transferred_bytes >= p.total_bytes;
    }
    static size_t arqInFlightBytes(const Connection& c) { return c.arq_.getTxInFlightBytes(); }
    static bool modeChangePendingNow(const Connection& c) { return c.mode_change_pending_; }
    // The sender reads the receiver's MC-DPSK rung command from a tone ACK.
    static void obeyMcDpskRung(Connection& c, int rung, uint8_t group_seq) {
        c.maybeObeyMcDpskRungCommand(connection_policy::encodeMcDpskRungCommand(rung), group_seq);
    }
    static size_t txInFlightCap(const Connection& c) { return c.arq_.getTxInFlightCap(); }
    static void setMcDpskRung(Connection& c, Modulation mod, CodeRate rate, int cw) {
        c.data_modulation_ = mod;
        c.data_code_rate_ = rate;
        c.data_frame_cw_count_ = cw;
        c.config_.fixed_frame_codewords = cw;
        c.configureArqForCurrentDataMode();
    }
    static void setDataFrameCodewords(Connection& c, int cw) {
        c.data_frame_cw_count_ = cw;
        c.config_.fixed_frame_codewords = cw;
        c.configureArqForCurrentDataMode();
    }
    // The receiver's word for the ACK that closes one MC-DPSK burst (clean = end of turn, no hole).
    static float sessionPickFading(const Connection& c) { return c.sessionLadderPick().rate_fading; }
    static uint8_t mcDpskAckWord(Connection& c, bool clean) {
        c.rx_mcdpsk_last_modulation_ = c.data_modulation_;
        ++c.rx_mcdpsk_frames_since_command_;
        c.tone_ack_group_complete_context_ = clean;
        const uint8_t word = c.mcDpskRungCommandForAck(0);
        c.tone_ack_group_complete_context_ = false;
        return word;
    }
    // An ACK in the middle of a burst (a duplicate's re-ACK, an out-of-order SACK): it does not
    // close the turn; bitmap != 0 reports a hole.
    static uint8_t mcDpskMidBurstAckWord(Connection& c, uint32_t sack_bitmap) {
        c.rx_mcdpsk_last_modulation_ = c.data_modulation_;
        ++c.rx_mcdpsk_frames_since_command_;
        c.tone_ack_group_complete_context_ = false;
        return c.mcDpskRungCommandForAck(sack_bitmap);
    }
    static void feedMcDpskSnr(Connection& c, float snr_db, float fading) {
        c.setChannelQuality(snr_db, fading, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    }
    // A frame's channel SNR (INV-SNR-SCALE-001), what the binding feeds beside the reading.
    static void feedChannel(Connection& c, float channel_db, ReadingLevel level) {
        snr_scale::ChannelSnr ch;
        ch.db = channel_db;
        ch.lo_db = -20.0f;
        ch.hi_db = 40.0f;
        ch.status = snr_scale::ChannelStatus::Measured;
        c.addChannelSnr(ch, level);
    }
    // A decoded MC-DPSK frame with its physical SNR (its span's power over the burst's noise): the
    // channel SNR the follow reads is that physical measurement on the dial.
    static void feedMcDpskFrame(Connection& c, float snr_db, float fading, float physical_db) {
        c.setChannelQuality(snr_db, fading, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true,
                            physical_db);
        if (std::isfinite(physical_db)) feedChannel(c, physical_db, ReadingLevel::McDpskData);
    }
    // A decoded OFDM frame's reading with the fading its LTS measured (the binding's feed); its LTS
    // reading is its channel SNR.
    static void feedOfdmFrame(Connection& c, float snr_db, float fading) {
        c.setChannelQuality(snr_db, fading, SNRSource::OFDM_BROADBAND, /*data_aided=*/false);
        feedChannel(c, snr_db, ReadingLevel::Ofdm);
    }
    static void noteOfdmGroup(Connection& c, bool delivered_any) {
        c.noteRxOfdmGroupForFollow(delivered_any);
    }
    static uint8_t pendingCrossingWord(const Connection& c) {
        return c.rx_command_.pending() ? c.rx_command_.word() : 0;
    }
    static void tickFollow(Connection& c, uint32_t ms) { c.tickWaveformFollow(ms); }
    static void setRxReassembly(Connection& c, size_t bytes) {
        c.rx_reassembly_buffer_.assign(bytes, 0x5A);
    }
    static void setDataMode(Connection& c, Modulation mod, CodeRate rate) {
        c.data_modulation_ = mod;
        c.data_code_rate_ = rate;
    }
    static bool crossingProbeActive(const Connection& c) { return c.probation_.active(); }
    static int upCrossingRun(const Connection& c) { return c.up_crossing_gate_.run(); }
    static void failUpCrossing(Connection& c) { c.up_crossing_gate_.crossingFailed(); }
    static void noteRxWaveform(Connection& c, WaveformMode mode) { c.noteRxWaveform(mode); }
    static bool dualListen(const Connection& c) { return c.waveformFollowActive(); }
    static uint32_t disconnectRetryIntervalMs(const Connection& c) {
        return c.disconnectRetryIntervalMs();
    }
    static int disconnectUsefulRetryCount(const Connection& c) {
        return c.disconnectUsefulRetryCount();
    }
    // A repeat of the last MC-DPSK ACK (no new frame since the command).
    static uint8_t mcDpskRepeatAckWord(Connection& c) {
        c.tone_ack_group_complete_context_ = false;
        return c.mcDpskRungCommandForAck(0);
    }
    // Down-crossing economics: OFDM deliveries feed the spell meter (busy time comes from ticks).
    // As onBurstGroupReceived does for a delivering group.
    static void deliverOfdm(Connection& c, int frames) {
        c.noteFollowOfdmDelivery(frames);
        c.noteRxOfdmGroupForFollow(true);
    }
    // A group whose descriptor decoded but whose data did not: the group delivers nothing.
    static void emptyOfdmGroup(Connection& c) {
        c.noteRxOfdmGroupForFollow(false);
    }
    static uint64_t downCrossingMs(const Connection& c, bool receiver_side) {
        return c.followDownCrossingMs(receiver_side);
    }
    static uint32_t ackTimeoutMs(const Connection& c) { return c.arq_.getAckTimeout(); }
    static bool putDataInFlight(Connection& c) {
        return c.arq_.sendFixedDataWithFlags(Bytes(64, 0x42), 0);
    }
    // At a round boundary: the retransmission timeout staged its resend (handleArqTimeoutBatch).
    static void senderCollapsePoll(Connection& c, int rounds_without_progress) {
        c.follow_silent_rounds_ = rounds_without_progress;
        c.staged_timeout_batch_.assign(1, Bytes(8, 0x11));
        c.maybeCrossDownOnCollapse();
        c.staged_timeout_batch_.clear();
    }
    // Mid-round: no timeout this tick.
    static void senderCollapsePollMidRound(Connection& c, int rounds_without_progress) {
        c.follow_silent_rounds_ = rounds_without_progress;
        c.staged_timeout_batch_.clear();
        c.maybeCrossDownOnCollapse();
    }
    // The collapse escape consumed the shared counter: follow keeps its own.
    static void escapeConsumesEvidence(Connection& c) { c.zero_progress_rounds_ = 0; }
    // The sender's poll at a round boundary on the evidence the rounds left (no override).
    static void senderPollCrossing(Connection& c) {
        c.staged_timeout_batch_.assign(1, Bytes(8, 0x11));
        c.maybeCrossDownOnCollapse();
        c.staged_timeout_batch_.clear();
    }
    static int followSilentRounds(const Connection& c) { return c.follow_silent_rounds_; }
    static void setPendingModeChange(Connection& c, Modulation mod, CodeRate rate) {
        c.mode_change_pending_ = true;
        c.pending_modulation_ = mod;
        c.pending_code_rate_ = rate;
        c.pending_ladder_rung_id_ = LadderRungId::OFDM_CHIRP;
    }
    static bool modeChangePending(const Connection& c) { return c.mode_change_pending_; }
    static void setStartupProbeAirborne(Connection& c, bool airborne) {
        c.tx_latent_startup_probe_active_ = airborne;
        c.tx_latent_startup_probe_airborne_ = airborne;
    }
    static void allowRateAdaptation(Connection& c) {
        c.adaptive_rate_enabled_ = true;
        c.latent_startup_probe_allowed_ = true;
    }
    static void agePool(Connection& c, uint32_t ms) { c.ageConnectSnrReadings(ms); }
    static size_t arqWindow(const Connection& c) { return c.arq_.getWindowSize(); }
    static size_t txCap(const Connection& c) { return c.arq_.getTxInFlightCap(); }
    static void noteRound(Connection& c, int progress, const char* origin) {
        c.noteArqRoundOutcome(progress, origin);
    }
    static void pollStuckEscape(Connection& c) { c.maybeEscapeStuckFrame(); }
    static bool dualUpCommanded(const Connection& c) { return c.rx_command_.upCommanded(); }
    static void markUpCommanded(Connection& c) { c.rx_command_.markUpCommanded(); }
    static int mcDpskRungCommand(const Connection& c) { return c.mcdpsk_rate_ctl_.command(); }
    static int mcDpskProbeAfter(const Connection& c) { return c.mcdpsk_rate_ctl_.probeAfterCleanBursts(); }
    static void mcDpskFrameLost(Connection& c, int modulation) { c.noteRxMcDpskFrameLost(modulation); }
    static void mcDpskObserveClean(Connection& c, int rung) { c.mcdpsk_rate_ctl_.observe(rung, true); }
    // One retransmission timeout inside the ARQ (no ACK heard).
    static void arqTimeoutRound(Connection& c) { c.arq_.tick(c.arq_.getAckTimeout() + 1); }
    // One heard ACK round in which seq `missing` (the base) did not arrive: an empty ACK.
    static void arqAckWithout(Connection& c, uint16_t missing) {
        // The tone ACK as the sender's monitor delivers it: base = missing-1, nothing past it.
        c.arq_.onToneBurstAck(static_cast<uint8_t>((missing - 1) & 0x3F), 0x0, c.arq_.txMoveEpoch());
        c.arq_.tick(1000);  // past the duplicate-ACK window, short of a timeout
    }
    static int arqRetries(const Connection& c) { return c.arq_.maxInFlightRetryCount(); }
    static int arqHeardMisses(const Connection& c) { return c.arq_.maxInFlightHeardMissCount(); }
    static bool escapeEvidence(Connection& c) { return c.escapeHasPeerEvidence("test"); }
    // The receiver authority on one delivered OFDM group: its frames' EVMs, then the verdict.
    static uint8_t authorityAfterGroup(Connection& c, const std::vector<float>& evm_db) {
        c.burst_obs_frame_evm_db_ = evm_db;
        const auto n = static_cast<uint8_t>(evm_db.size());
        c.updateRxAuthorityCommand(/*all_ok=*/true, /*quality=*/1.0f, /*full_crater=*/false,
                                   /*delivered_fraction=*/1.0f, n, n, /*geometry_proven=*/true);
        return c.rx_authority_cmd_;
    }
    static bool sendFixedData(Connection& c, const Bytes& payload, uint8_t flags) {
        return c.arq_.sendFixedDataWithFlags(payload, flags);
    }
    // The QSO-scoped operator pin (forced CONNECT fields: enterConnected(false)).
    static void pinDataProfile(Connection& c) { c.latent_startup_probe_allowed_ = false; }
    static void fallBackOnTimeout(Connection& c, uint32_t elapsed_ms) {
        c.maybeFallBackMcDpskRungOnTimeout(elapsed_ms);
    }
    // The sender right after obeying an up-crossing launched by the ACK (seq, mask), its first
    // OFDM group on air for another on_air_ms (negative: already off the air).
    static void armCrossingLaunch(Connection& c, uint8_t seq, uint16_t mask, int on_air_ms) {
        c.probation_.beginSender(c.probation_.returnMod());
        c.probation_.markLaunchAck(seq, mask);
        c.last_data_burst_end_valid_ = true;
        c.last_data_burst_end_ =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(on_air_ms);
    }
    static uint64_t fallbackSmallWindowMs(const Connection& c) {
        return c.follow_fallback_small_window_ms_;
    }
    static void applyDataMode(Connection& c, Modulation mod, CodeRate rate, LadderRungId rung) {
        c.applyDataMode(mod, rate, 0, rung);
    }
};

}  // namespace protocol
}  // namespace ultra

namespace {

// ─────────────── Waveform follow ───────────────

// Sender: an OFDM rung in an MC-DPSK session crosses up, an MC-DPSK rung in an OFDM session
// crosses down; the modem hears the waveform switch BEFORE the data mode of the same change.
void test_waveform_follow_sender_crossings_switch_modem_first() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    std::vector<std::string> events;
    int cross_carriers = -1, cross_sps = -1, cross_cw = -1;
    c.setWaveformCrossingCallback([&](WaveformMode mode, Modulation, CodeRate, int cw,
                                      int carriers, int sps) {
        events.push_back(std::string("cross:") + waveformModeToString(mode));
        cross_cw = cw;
        cross_carriers = carriers;
        cross_sps = sps;
    });
    c.setDataModeChangedCallback([&](Modulation, CodeRate, int, float, float, int, int, bool) {
        events.push_back("data");
    });

    CHECK(!ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(1)),
          "an MC-DPSK rung in an MC-DPSK session is no crossing");
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(c, kRungIdxQam8R23),
          "an OFDM rung in an MC-DPSK session crosses up");
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::OFDM_CHIRP &&
              ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::QAM8 &&
              ConnectionAdaptiveTestAccess::dataCodeRate(c) == CodeRate::R2_3,
          "up-crossing lands on the commanded OFDM rung");
    CHECK(events.size() == 2 && events[0] == std::string("cross:") +
                                     waveformModeToString(WaveformMode::OFDM_CHIRP) &&
              events[1] == "data" && cross_carriers == 0 && cross_sps == 0 && cross_cw > 0,
          "modem switches waveform first, then the data mode follows");

    events.clear();
    CHECK(!ConnectionAdaptiveTestAccess::obeyCrossing(c, kRungIdxQpskR12),
          "an OFDM rung in an OFDM session is the ladder's business, not a crossing");
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "an MC-DPSK rung in an OFDM session crosses down");
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK &&
              ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::MFSK16_FAST &&
              ConnectionAdaptiveTestAccess::dataCodeRate(c) == CodeRate::R1_4 &&
              ConnectionAdaptiveTestAccess::dataFrameCodewords(c) == 3,
          "down-crossing lands on the middle rung (16-FSK-F) at the standard 3-codeword geometry");
    CHECK(events.size() == 2 && cross_carriers == 8 && cross_sps == 1024 && cross_cw == 3,
          "the modem gets the MC-DPSK profile with the crossing");
}

// BUG-OFDM-PROBE-PUNISHES-MCDPSK-RUNG: while this receiver has commanded an up-crossing, an MC-DPSK
// frame lost at an unknown rung is the peer's OFDM burst and leaves the MC-DPSK rate controller
// alone; outside that window the same loss still counts.
void test_ofdm_probe_does_not_punish_mcdpsk_rung() {
    for (int commanded = 0; commanded < 2; ++commanded) {
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
        ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
        // Clean 16-FSK-F bursts until the controller probes the rung above (DQPSK).
        const int ffast = connection_policy::mcDpskRungIndexFor(Modulation::MFSK16_FAST);
        for (int i = 0; i < 16 && ConnectionAdaptiveTestAccess::mcDpskRungCommand(c) <= ffast; ++i) {
            ConnectionAdaptiveTestAccess::mcDpskObserveClean(
                c, ConnectionAdaptiveTestAccess::mcDpskRungCommand(c));
        }
        CHECK(ConnectionAdaptiveTestAccess::mcDpskRungCommand(c) > ffast,
              "the fixture's controller probes above 16-FSK-F");
        const int rung_before = ConnectionAdaptiveTestAccess::mcDpskRungCommand(c);
        const int probe_before = ConnectionAdaptiveTestAccess::mcDpskProbeAfter(c);
        if (commanded) ConnectionAdaptiveTestAccess::markUpCommanded(c);
        ConnectionAdaptiveTestAccess::mcDpskFrameLost(c, -1);
        const bool untouched =
            ConnectionAdaptiveTestAccess::mcDpskRungCommand(c) == rung_before &&
            ConnectionAdaptiveTestAccess::mcDpskProbeAfter(c) == probe_before;
        if (commanded) {
            CHECK(untouched, "OFDM commanded: an unattributed loss leaves the MC-DPSK rung and probe");
        } else {
            CHECK(!untouched, "no crossing commanded: an unattributed loss still counts");
        }
    }
}

// Receiver, OFDM session: two empty groups with the second at the floor rung command MC-DPSK;
// above the floor the ladder steps down first; a delivering group resets the count.
void test_waveform_follow_receiver_empty_floor_commands_down() {
    Connection floor_rx;
    Connection upper_rx;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(floor_rx, CodeRate::R1_4, 3.0f, 0.05f,
                                                    Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(floor_rx);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(floor_rx, false);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(floor_rx, true);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(floor_rx, false);
    CHECK(ConnectionAdaptiveTestAccess::pendingCrossingWord(floor_rx) == 0,
          "a delivering group in between resets the count");
    ConnectionAdaptiveTestAccess::noteOfdmGroup(floor_rx, false);
    CHECK(connection_policy::decodeMcDpskRungCommand(
              ConnectionAdaptiveTestAccess::pendingCrossingWord(floor_rx)) == 0,
          "two empty groups at the floor command MC-DPSK DBPSK");
    ConnectionAdaptiveTestAccess::tickFollow(floor_rx, 10);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(floor_rx) == WaveformMode::OFDM_CHIRP,
          "dual-listen: the receiver does not cross on its own command");
    ConnectionAdaptiveTestAccess::noteRxWaveform(floor_rx, WaveformMode::MC_DPSK);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(floor_rx) == WaveformMode::MC_DPSK,
          "it follows when the peer's MC-DPSK frames arrive");

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(upper_rx, CodeRate::R2_3, 3.0f, 0.05f,
                                                    Modulation::QAM16);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(upper_rx);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(upper_rx, false);
    ConnectionAdaptiveTestAccess::setDataMode(upper_rx, Modulation::QPSK, CodeRate::R1_2);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(upper_rx, false);
    CHECK(ConnectionAdaptiveTestAccess::pendingCrossingWord(upper_rx) == 0,
          "while the ladder steps down it keeps its chance");
    ConnectionAdaptiveTestAccess::noteOfdmGroup(upper_rx, false);
    CHECK(connection_policy::decodeMcDpskRungCommand(
              ConnectionAdaptiveTestAccess::pendingCrossingWord(upper_rx)) == 0,
          "an empty group at the same rung: the ladder is stuck, command MC-DPSK");
}

// A fade (BUG-FOLLOW-STALE-EVIDENCE): an OFDM session on a measured 20 dB channel collapses and crosses
// down. Its pre-fade physical measurement must not bound - and so license - the fading boost on the
// readings of the fade: before the fix, two clean bursts read at -1 dB on Good fading were selected
// as 10 dB (-1 + 11, capped at 20 + 2) and commanded OFDM into the fade. Fresh evidence decides.
void test_waveform_follow_down_crossing_forgets_stale_evidence() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    c.setPhysicalChannelStats(20.0f, 1.5f, 16);  // the pre-fade channel, measured
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "the collapse crosses down");
    // The readings below are DPSK data readings (a 16-FSK frame reports on the control scale and
    // its OFDM judgment is carried to this one, Connection::sessionLadderPick).
    ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
    for (int burst = 0; burst < 4; ++burst) {
        ConnectionAdaptiveTestAccess::feedMcDpskSnr(c, -1.0f, 0.6f);  // no physical reading
        const uint8_t word = ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
        CHECK(connection_policy::decodeOfdmRungCommand(word) == kRungIdxNone,
              "a fade read at -1 dB never commands OFDM, whatever the channel was before it");
        ConnectionAdaptiveTestAccess::agePool(c, 19000);  // a 3-frame cycle
    }
    // The fade's own channel SNR keeps it there. (A fade is relative to the fading OFDM floor on the
    // channel SNR, kOfdmChannelFloorFadingDb: the values were set under a 5 dB floor.)
    const float fade_shift = protocol::kOfdmChannelFloorFadingDb - 5.0f;
    c.setPhysicalChannelStats(1.5f + fade_shift, 2.0f, 3);
    for (int burst = 0; burst < 3; ++burst) {
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, -1.0f + fade_shift, 0.6f, 1.5f + fade_shift);
        const uint8_t word = ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
        CHECK(connection_policy::decodeOfdmRungCommand(word) == kRungIdxNone,
              "fresh physical evidence of the fade keeps the session in MC-DPSK");
        ConnectionAdaptiveTestAccess::agePool(c, 19000);
    }
    // The channel comes back: fresh readings and a fresh physical measurement.
    c.setPhysicalChannelStats(20.0f, 1.5f, 4);
    ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 14.0f, 0.6f, 20.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) != kRungIdxNone,
          "the first clean burst of the returned channel commands OFDM");
}

// After a fade the sender resends its window whole (the fade ate the ACKs), and every duplicate
// draws a re-ACK in the middle of the burst. Those ACKs close no turn and report no hole: no burst
// verdict, so they must not reset the up-crossing run. An ACK that reports a hole is a loss.
void test_waveform_follow_mid_burst_acks_are_no_verdict() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::failUpCrossing(c);  // a backed-off run of 2 bursts
    for (int i = 0; i < 4; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) == kRungIdxNone,
          "first clean burst of a run of 2: no command yet");
    for (int dup = 0; dup < 2; ++dup) {
        CHECK(connection_policy::decodeOfdmRungCommand(
                  ConnectionAdaptiveTestAccess::mcDpskMidBurstAckWord(c, 0)) == kRungIdxNone,
              "a duplicate's re-ACK carries no command");
    }
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) != kRungIdxNone,
          "mid-burst re-ACKs did not reset the run: the second clean burst commands OFDM");

    Connection holes_rx;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(holes_rx);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(holes_rx);
    ConnectionAdaptiveTestAccess::failUpCrossing(holes_rx);
    for (int i = 0; i < 4; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(holes_rx, 22.0f, 0.05f, 23.0f);
    (void)ConnectionAdaptiveTestAccess::mcDpskAckWord(holes_rx, true);
    (void)ConnectionAdaptiveTestAccess::mcDpskMidBurstAckWord(holes_rx, 0x2);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(holes_rx, true)) == kRungIdxNone,
          "an ACK reporting a hole is a loss: the run starts over");
}

// The same economics for empty groups (bursts the receiver syncs to but cannot decode): a link that
// was delivering does not leave OFDM on two empty groups; one that never delivered does.
void test_waveform_follow_empty_groups_follow_the_economics() {
    Connection rx;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(rx, CodeRate::R1_4, 10.0f, 0.6f,
                                                    Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(rx);
    ConnectionAdaptiveTestAccess::setRxReassembly(rx, 600);
    const uint32_t rto = ConnectionAdaptiveTestAccess::ackTimeoutMs(rx);
    for (int round = 0; round < 6; ++round) {
        ConnectionAdaptiveTestAccess::tickFollow(rx, rto);
        ConnectionAdaptiveTestAccess::deliverOfdm(rx, 8);
    }
    const uint64_t wait = ConnectionAdaptiveTestAccess::downCrossingMs(rx, /*receiver_side=*/true);
    CHECK(wait > 2ull * rto, "the floor rung that delivered still waits several rounds");
    ConnectionAdaptiveTestAccess::emptyOfdmGroup(rx);
    ConnectionAdaptiveTestAccess::tickFollow(rx, rto);
    ConnectionAdaptiveTestAccess::emptyOfdmGroup(rx);
    CHECK(ConnectionAdaptiveTestAccess::pendingCrossingWord(rx) == 0,
          "two empty groups of a link that was delivering: no command yet");
    for (uint64_t elapsed = rto; elapsed < wait; elapsed += rto) {  // a group per round
        ConnectionAdaptiveTestAccess::tickFollow(rx, rto);
        ConnectionAdaptiveTestAccess::emptyOfdmGroup(rx);
        if (elapsed + rto < wait) {
            CHECK(ConnectionAdaptiveTestAccess::pendingCrossingWord(rx) == 0,
                  "empty groups short of the crossing time: no command");
        }
    }
    ConnectionAdaptiveTestAccess::tickFollow(rx, rto);
    ConnectionAdaptiveTestAccess::emptyOfdmGroup(rx);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(rx) == WaveformMode::MC_DPSK ||
              connection_policy::decodeMcDpskRungCommand(
                  ConnectionAdaptiveTestAccess::pendingCrossingWord(rx)) == 0,
          "empty past the crossing time: MC-DPSK commanded (or already applied)");
}

// Sender: the collapse evidence (two rounds without progress) crosses at once on a link that never
// delivered, waits the ski-rental time on one that did, and crosses regardless when a frame is about
// to be abandoned.
void test_waveform_follow_sender_waits_out_a_fade() {
    Connection fresh;
    Connection delivering;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(fresh, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(fresh);
    CHECK(ConnectionAdaptiveTestAccess::putDataInFlight(fresh), "data in flight");
    ConnectionAdaptiveTestAccess::senderCollapsePoll(fresh, 2);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(fresh) == WaveformMode::MC_DPSK,
          "never delivered: two silent rounds cross");

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(delivering, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(delivering);
    CHECK(ConnectionAdaptiveTestAccess::putDataInFlight(delivering), "data in flight");
    const uint32_t rto = ConnectionAdaptiveTestAccess::ackTimeoutMs(delivering);
    for (int round = 0; round < 6; ++round) {
        ConnectionAdaptiveTestAccess::tickFollow(delivering, rto);
        ConnectionAdaptiveTestAccess::deliverOfdm(delivering, 8);
    }
    ConnectionAdaptiveTestAccess::tickFollow(delivering, 2 * rto);
    ConnectionAdaptiveTestAccess::senderCollapsePoll(delivering, 2);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(delivering) == WaveformMode::OFDM_CHIRP,
          "a delivering link does not leave OFDM on two silent rounds");
    const uint64_t wait = ConnectionAdaptiveTestAccess::downCrossingMs(delivering, false);
    ConnectionAdaptiveTestAccess::tickFollow(delivering, static_cast<uint32_t>(wait));
    ConnectionAdaptiveTestAccess::escapeConsumesEvidence(delivering);
    ConnectionAdaptiveTestAccess::senderCollapsePollMidRound(delivering, 3);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(delivering) == WaveformMode::OFDM_CHIRP,
          "past the crossing time but mid-round (a resend on the air): no crossing yet");
    ConnectionAdaptiveTestAccess::senderCollapsePoll(delivering, 3);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(delivering) == WaveformMode::MC_DPSK,
          "silent past the crossing time: MC-DPSK");
}

// Sender: the down-crossing counts rounds in which the peer was not heard. An ACK of any kind, or
// any CRC-valid frame from the peer, ends that silence: two timeouts, then a MODE_CHANGE ACK, is a
// live link (GUI QSB seed 44 crossed 0.2 s after one); two more timeouts in a row cross.
void test_waveform_follow_sender_silence_ends_when_the_peer_is_heard() {
    Connection framed;
    Connection acked;
    for (Connection* c : {&framed, &acked}) {
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(*c, CodeRate::R2_3, 20.0f, 0.6f,
                                                        Modulation::QAM8);
        ConnectionAdaptiveTestAccess::allowWaveformFollow(*c);
        CHECK(ConnectionAdaptiveTestAccess::putDataInFlight(*c), "data in flight");
        ConnectionAdaptiveTestAccess::noteRound(*c, 0, "rto");
        ConnectionAdaptiveTestAccess::noteRound(*c, 0, "rto");
        CHECK(ConnectionAdaptiveTestAccess::followSilentRounds(*c) == 2,
              "two retransmission timeouts are two silent rounds");
    }
    // The peer's control frame (an ACK of an older request): CRC-valid, from the peer.
    framed.onFrameReceived(v2::ControlFrame::makeAck("K2DEF", "W1ABC", 0x7FF0).serialize(), false);
    CHECK(ConnectionAdaptiveTestAccess::followSilentRounds(framed) == 0,
          "a frame from the peer ends the silence");
    ConnectionAdaptiveTestAccess::senderPollCrossing(framed);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(framed) == WaveformMode::OFDM_CHIRP,
          "a link that just carried the peer's frame does not cross");
    // An empty tone ACK: the peer decoded the descriptor and answered.
    ConnectionAdaptiveTestAccess::noteRound(acked, 0, "toneburst-ack");
    ConnectionAdaptiveTestAccess::senderPollCrossing(acked);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(acked) == WaveformMode::OFDM_CHIRP,
          "an empty ACK is the peer answering: no crossing");
    // Silence again: two timeouts in a row, and the link that never delivered crosses.
    ConnectionAdaptiveTestAccess::noteRound(framed, 0, "rto");
    ConnectionAdaptiveTestAccess::senderPollCrossing(framed);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(framed) == WaveformMode::OFDM_CHIRP,
          "one timeout after the peer was heard: no crossing");
    ConnectionAdaptiveTestAccess::noteRound(framed, 0, "rto");
    ConnectionAdaptiveTestAccess::senderPollCrossing(framed);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(framed) == WaveformMode::MC_DPSK,
          "two timeouts in a row after it: MC-DPSK");
}

// Dual-listen: the receiver hears both waveforms. It commands an
// up-crossing but does not switch; a repeat of that ACK carries the same command; it switches when
// OFDM arrives, to the commanded rung; two delivering groups hold the crossing.
void test_dual_listen_receiver_commands_up_and_follows_the_peer() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    CHECK(ConnectionAdaptiveTestAccess::dualListen(c), "the follow is active (dual-listen)");
    for (int i = 0; i < 4; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    const uint8_t word = ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
    const uint8_t rung = connection_policy::decodeOfdmRungCommand(word);
    CHECK(rung != kRungIdxNone, "a clean burst at 22 dB commands OFDM");
    CHECK(ConnectionAdaptiveTestAccess::mcDpskRepeatAckWord(c) == word,
          "a repeat of that ACK carries the same command (not the constellation word)");
    ConnectionAdaptiveTestAccess::tickFollow(c, 30000);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK &&
              !ConnectionAdaptiveTestAccess::crossingProbeActive(c),
          "the receiver does not switch on its own command");
    ConnectionAdaptiveTestAccess::noteRxWaveform(c, WaveformMode::OFDM_CHIRP);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::OFDM_CHIRP &&
              coherentRungIndexFor(ConnectionAdaptiveTestAccess::dataModulation(c),
                                   ConnectionAdaptiveTestAccess::dataCodeRate(c)) == rung,
          "OFDM arrived: the receiver follows, on the rung it commanded");
    ConnectionAdaptiveTestAccess::noteOfdmGroup(c, true);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(c, true);
    CHECK(ConnectionAdaptiveTestAccess::upCrossingRun(c) == 1, "two delivering groups hold it");
}

// Dual-listen receiver that followed the peer down: the first MC-DPSK ACK has no reading from the
// spell yet (the crossing cleared the pool), and the session's pre-fade scalar SNR must not command
// OFDM (GUI 2-minute dip, seed 42: an 18.6 dB pre-fade reading commanded OFDM at 0 dB, the crossing
// failed and doubled the run). A burst that reads well then does.
void test_dual_listen_up_crossing_needs_a_reading_from_the_burst() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 18.6f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::noteRxWaveform(c, WaveformMode::MC_DPSK);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK,
          "the peer's MC-DPSK frame arrived: the receiver followed it down");
    const uint8_t first = ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
    CHECK(connection_policy::decodeOfdmRungCommand(first) == kRungIdxNone,
          "no reading from this burst: the pre-fade 18.6 dB does not command OFDM");
    CHECK(ConnectionAdaptiveTestAccess::upCrossingRun(c) == 1, "and nothing failed: the run stays 1");
    // The listener's first frame read a data-aided 40.2 dB in a 0 dB dip, with no physical reading:
    // not physically bounded, no command.
    ConnectionAdaptiveTestAccess::feedMcDpskSnr(c, 40.2f, 0.05f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) == kRungIdxNone,
          "a reading with no physical SNR in its burst commands no OFDM");
    for (int i = 0; i < 3; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    const uint8_t next = ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
    CHECK(connection_policy::decodeOfdmRungCommand(next) != kRungIdxNone,
          "a clean burst reading 22 dB commands OFDM at once");
}

// Dual-listen receiver in OFDM: empty groups command MC-DPSK on its ACKs, it does not switch; a
// delivering group withdraws the command; silence never moves it; MC-DPSK arriving does.
void test_dual_listen_receiver_commands_down_and_follows_the_peer() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_4, 3.0f, 0.05f,
                                                    Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::setRxReassembly(c, 600);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(c, false);
    ConnectionAdaptiveTestAccess::noteOfdmGroup(c, false);
    CHECK(connection_policy::decodeMcDpskRungCommand(
              ConnectionAdaptiveTestAccess::pendingCrossingWord(c)) == 0,
          "two empty groups at the floor: the ACK commands MC-DPSK");
    ConnectionAdaptiveTestAccess::tickFollow(c, 120000);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::OFDM_CHIRP,
          "the receiver does not switch on its command, nor on two minutes of silence");
    ConnectionAdaptiveTestAccess::noteOfdmGroup(c, true);
    CHECK(ConnectionAdaptiveTestAccess::pendingCrossingWord(c) == 0,
          "OFDM delivers again: the down command is withdrawn");
    ConnectionAdaptiveTestAccess::noteRxWaveform(c, WaveformMode::MC_DPSK);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK &&
              ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::MFSK16_FAST,
          "MC-DPSK arrived: the receiver follows, 16-FSK-F");
}

// Dual-listen receiver: it commanded OFDM and the peer's next burst is MC-DPSK again - the crossing
// did not happen (missed command, or the OFDM burst failed and the sender fell back): the next
// up-crossing waits twice as long.
void test_dual_listen_missed_up_crossing_backs_off() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    for (int i = 0; i < 4; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) != kRungIdxNone,
          "commanded OFDM");
    ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) == kRungIdxNone &&
              ConnectionAdaptiveTestAccess::upCrossingRun(c) == 2,
          "MC-DPSK came again: backed off to a run of 2, no command on this burst");
    ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) != kRungIdxNone,
          "the second clean burst of the longer run commands again");
}

// BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD: a receiver on the connect pick's MC-DPSK geometry (Robust,
// DQPSK, 4 codewords) commanded OFDM; it never decoded the sender's OFDM burst, and the sender fell
// back to the follow's down target (ROBUST_MID, DBPSK, 3 codewords). Once its decoder hears the peer
// there (3 codewords), the receiver follows: same geometry as the sender, and the failed up-crossing
// makes the next one wait longer.
void test_receiver_follows_the_peer_to_the_fallback_geometry() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::setDataFrameCodewords(c, 4);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    for (int i = 0; i < 4; ++i) ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 22.0f, 0.05f, 23.0f);
    CHECK(connection_policy::decodeOfdmRungCommand(
              ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) != kRungIdxNone &&
              ConnectionAdaptiveTestAccess::dualUpCommanded(c),
          "the receiver commanded OFDM");
    c.noteRxMcDpskGeometry(4);
    CHECK(ConnectionAdaptiveTestAccess::dataFrameCodewords(c) == 4,
          "the session's own geometry changes nothing");
    c.noteRxMcDpskGeometry(3);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK &&
              ConnectionAdaptiveTestAccess::dataFrameCodewords(c) == 3 &&
              ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::MFSK16_FAST,
          "the peer is on the fallback geometry: the receiver follows it (16-FSK-F, 3 codewords)");
    CHECK(!ConnectionAdaptiveTestAccess::dualUpCommanded(c) &&
              ConnectionAdaptiveTestAccess::upCrossingRun(c) == 2,
          "the up-crossing it commanded failed: the next one waits a longer run");
}

// A crossing supersedes a pending MODE_CHANGE (a data mode of the waveform being left): kept, its
// next retry went out on MC-DPSK, the peer acknowledged it and the sender committed it - its
// connection back on OFDM while its modem stayed on MC-DPSK (GUI, dual-listen dip, seed 44).
void test_waveform_follow_crossing_supersedes_mode_change() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::setPendingModeChange(c, Modulation::QPSK, CodeRate::R1_2);
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "the down-crossing applies");
    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(c),
          "the pending MODE_CHANGE is gone with the waveform it described");

    // Belt and braces: a data-mode change that still moves the session across waveforms outside a
    // crossing takes the modem with it.
    int crossings = 0;
    WaveformMode modem_mode = WaveformMode::MC_DPSK;
    c.setWaveformCrossingCallback([&](WaveformMode mode, Modulation, CodeRate, int, int, int) {
        ++crossings;
        modem_mode = mode;
    });
    ConnectionAdaptiveTestAccess::applyDataMode(c, Modulation::QPSK, CodeRate::R1_2,
                                                LadderRungId::OFDM_CHIRP);
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::OFDM_CHIRP &&
              crossings == 1 && modem_mode == WaveformMode::OFDM_CHIRP,
          "a waveform change outside a crossing still reaches the modem");
}

// The way back up reads the burst being acknowledged, not the fade. An MC-DPSK spell's fade
// readings (-5..-1 dB) dragged the returned channel's (14 dB on Good, dial 20) down: every return
// landed on QPSK R1/4..R2/3, below the pre-fade rung (GUI, dual-listen, 6 seeds).
void test_waveform_follow_return_reads_the_latest_burst() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    c.setPhysicalChannelStats(20.0f, 1.5f, 16);
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "the fade crosses down");
    for (float fade : {-3.0f, -5.0f, -1.0f, -4.0f}) {  // the fade, a frame apart
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, fade, 0.6f, fade + 0.5f);
        ConnectionAdaptiveTestAccess::agePool(c, 6000);
    }
    ConnectionAdaptiveTestAccess::agePool(c, 30000);  // the channel is back
    c.setPhysicalChannelStats(18.0f, 2.0f, 6);
    for (int frame = 0; frame < 3; ++frame) {
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 14.0f, 0.6f, 20.0f);  // channel SNR: the dial
    }
    const uint8_t rung = connection_policy::decodeOfdmRungCommand(
        ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true));
    // Dial 20 on Good: QPSK R2/3's data reads 20 + 1.29 - 3.99 = 17.3 dB, over its 15 dB anchor; with
    // the fade's frames pooled in, the channel would read ~16.4 dB and the pick QPSK R1/2.
    CHECK(rung != kRungIdxNone && rung >= kRungIdxQpskR23,
          "the return lands where the returned channel says (QPSK R2/3), not on the fade's floor");
}

// With one-frame bursts the burst being acknowledged is one frame. A full window's span (3 frames +
// ACK + hold, ~24 s) still held the dip's last two one-frame bursts (a cycle is ~8.5 s), and the
// return read the fade again; the readings since this end's previous verdict are the burst's own.
void test_waveform_follow_return_reads_a_one_frame_burst() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    c.setPhysicalChannelStats(20.0f, 1.5f, 16);
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "the fade crosses down");
    bool stayed = true;
    const float fade_shift = protocol::kOfdmChannelFloorFadingDb - 5.0f;  // fades follow the floor
    for (float fade : {-3.0f, -5.0f, -1.0f}) {  // one-frame bursts in the fade, each acknowledged
        fade += fade_shift;
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, fade, 0.6f, fade + 0.5f);
        stayed = stayed && connection_policy::decodeOfdmRungCommand(
                               ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true)) == kRungIdxNone;
        ConnectionAdaptiveTestAccess::agePool(c, 8500);
    }
    CHECK(stayed, "the fade's bursts stay on MC-DPSK");
    c.setPhysicalChannelStats(18.0f, 2.0f, 6);
    ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 14.0f, 0.6f, 20.0f);  // the channel is back
    const uint8_t rung = connection_policy::decodeOfdmRungCommand(
        ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true));
    CHECK(rung != kRungIdxNone && rung >= kRungIdxQpskR23,
          "the first clean one-frame burst commands OFDM where the returned channel says");
}

// The physical cap reads the frames of the burst being acknowledged. The decoder's physical ring
// spans the whole spell: after a dip it held the dip (mean 0.4 dB) and capped every returned burst at
// 2.4 dB (GUI, ITU Good dip, seed 44: two bursts reading 10-15 dB stayed on MC-DPSK, +21 s).
void test_waveform_follow_return_reads_the_burst_physical_evidence() {
    const float fade_shift = protocol::kOfdmChannelFloorFadingDb - 5.0f;  // fades follow the floor
    for (const float burst_physical : {16.0f, 1.0f + fade_shift}) {
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                        Modulation::QAM8);
        ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
        CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
                  c, connection_policy::encodeMcDpskRungCommand(0)),
              "the fade crosses down");
        // DPSK data readings (see test_waveform_follow_down_crossing_forgets_stale_evidence).
        ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
        for (float fade : {-3.0f, -5.0f, -1.0f}) {
            fade += fade_shift;
            ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, fade, 0.6f, fade + 0.5f);
            (void)ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
            ConnectionAdaptiveTestAccess::agePool(c, 8500);
        }
        c.setPhysicalChannelStats(0.4f + fade_shift, 1.5f, 8);  // the decoder's ring: the dip
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 12.0f, 0.6f, burst_physical);
        const uint8_t rung = connection_policy::decodeOfdmRungCommand(
            ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true));
        if (burst_physical > 10.0f) {
            CHECK(rung != kRungIdxNone,
                  "a returned burst commands OFDM on its own physical evidence, not the spell's");
        } else {
            CHECK(rung == kRungIdxNone,
                  "a burst whose own training sat in the fade stays (its physics caps the boost)");
        }
    }
}

// A fallback spell's MC-DPSK frames measure no fading index (dual-listen's MC-DPSK decoder never ran an
// LTS): they carry none, and the pick keeps the session's measured channel class. Read as 0 (AWGN),
// the returned frame at 5.7 dB (physical 17.6) stayed under the AWGN floor (GUI, ITU Good, seed 46;
// the test places it just under whichever AWGN floor is active).
void test_waveform_follow_spell_keeps_the_measured_channel_class() {
    for (const bool read_as_awgn : {false, true}) {
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                        Modulation::QAM8);
        ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
        CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
                  c, connection_policy::encodeMcDpskRungCommand(0)),
              "the fade crosses down");
        // DPSK data readings (see test_waveform_follow_down_crossing_forgets_stale_evidence).
        ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
        const float spell_fading = read_as_awgn ? 0.0f : NAN;
        for (float fade : {-3.0f, -5.0f}) {
            ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, fade, spell_fading, fade + 0.5f);
            (void)ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true);
            ConnectionAdaptiveTestAccess::agePool(c, 8500);
        }
        // The returned frame: the class the pick judges it in sets the OFDM floor (Moderate), the
        // entry rate and the 16-FSK crossover. (Until the floors met at 0.5 dB on 2026-12-11 this test
        // placed the frame between the AWGN and fading floors and read the crossing.)
        const float returned_channel = protocol::kOfdmChannelFloorFadingDb + 5.0f;
        ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 5.7f, spell_fading, returned_channel);
        const protocol::FadingClass cls =
            protocol::classifyFading(ConnectionAdaptiveTestAccess::sessionPickFading(c));
        const uint8_t rung = connection_policy::decodeOfdmRungCommand(
            ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true));
        CHECK(rung != kRungIdxNone, "the returned frame commands OFDM");
        if (!read_as_awgn) {
            CHECK(cls == protocol::FadingClass::GOOD,
                  "a spell whose frames measure no fading keeps the session's measured class (Good)");
        } else {
            CHECK(cls == protocol::FadingClass::AWGN,
                  "control: frames that measured AWGN are judged AWGN");
        }
    }
}

// BUG-FOLLOW-SPELL-CLASS-ONE-FRAME: MC-DPSK frames measure no fading, so a fallback spell keeps a class
// from its OFDM spell - the fading pooled over that spell's readings at the down-crossing, never the
// last frame's single value. ITU Good single-frame fading scatters 0.13-0.54: a last reading of 0.21,
// shrunk by the entry classification to 0.08, read AWGN, and the way back up waited for a lucky
// data-aided reading (GUI drop to 5 dB, seed 45: 586 s, then 745 s to the end, on MC-DPSK).
void test_waveform_follow_spell_class_is_pooled_over_the_ofdm_spell() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.4f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    for (float fade : {0.42f, 0.35f, 0.47f, 0.30f, 0.38f, 0.21f}) {
        ConnectionAdaptiveTestAccess::feedOfdmFrame(c, 18.0f, fade);
        ConnectionAdaptiveTestAccess::agePool(c, 3000);
    }
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              c, connection_policy::encodeMcDpskRungCommand(0)),
          "the fade crosses down");
    // A returned frame: data-aided 5.7 dB (a lower bound on fading). The pick judges it in the pooled
    // class (Good) - the last OFDM frame's 0.21, shrunk to AWGN, would give it the AWGN entry rate.
    ConnectionAdaptiveTestAccess::feedMcDpskFrame(c, 5.7f, NAN,
                                                  protocol::kOfdmChannelFloorFadingDb + 5.0f);
    CHECK(protocol::classifyFading(ConnectionAdaptiveTestAccess::sessionPickFading(c)) ==
              protocol::FadingClass::GOOD,
          "the pick reads the OFDM spell's pooled class (Good), not the last frame's");
    const uint8_t rung = connection_policy::decodeOfdmRungCommand(
        ConnectionAdaptiveTestAccess::mcDpskAckWord(c, true));
    CHECK(rung != kRungIdxNone, "the returned frame commands OFDM");
}

// A fallback spell sends one frame per burst while a return is likely (the burst length is the return
// latency: dips cost 8-27 s waiting for a clean 3-frame burst), the full window once it has lasted; a
// link that delivered nothing in OFDM gets the full window at once.
void test_waveform_follow_fallback_spell_starts_with_single_frames() {
    Connection delivering;
    Connection fresh;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(delivering, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(delivering);
    ConnectionAdaptiveTestAccess::setRxReassembly(delivering, 600);
    const uint32_t rto = ConnectionAdaptiveTestAccess::ackTimeoutMs(delivering);
    for (int round = 0; round < 6; ++round) {
        ConnectionAdaptiveTestAccess::tickFollow(delivering, rto);
        ConnectionAdaptiveTestAccess::deliverOfdm(delivering, 8);
    }
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              delivering, connection_policy::encodeMcDpskRungCommand(0)),
          "the delivering link crosses down");
    const uint64_t span = ConnectionAdaptiveTestAccess::fallbackSmallWindowMs(delivering);
    const size_t window = ConnectionAdaptiveTestAccess::arqWindow(delivering);
    // The break-even ran to tens of minutes here (8PSK R2/3); the operator's patience bounds it
    // (BUG-FOLLOW-SPELL-WINDOW-UNBOUNDED): a drop that outlived a minute is not a fade.
    CHECK(span == connection_policy::kFollowPatienceMs &&
              ConnectionAdaptiveTestAccess::txCap(delivering) == 1 && window > 1,
          "its MC-DPSK spell sends one-frame bursts for the patience; the receive window stays whole");
    ConnectionAdaptiveTestAccess::tickFollow(delivering, static_cast<uint32_t>(span - 1));
    CHECK(ConnectionAdaptiveTestAccess::txCap(delivering) == 1, "still single frames");
    ConnectionAdaptiveTestAccess::tickFollow(delivering, 2);
    CHECK(ConnectionAdaptiveTestAccess::txCap(delivering) == 0 &&
              ConnectionAdaptiveTestAccess::arqWindow(delivering) == window,
          "the drop outlived the patience: the full window");

    ConnectionAdaptiveTestAccess::makeConnectedOFDM(fresh, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(fresh);
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(
              fresh, connection_policy::encodeMcDpskRungCommand(0)),
          "a link that never delivered crosses down");
    CHECK(ConnectionAdaptiveTestAccess::txCap(fresh) == 0,
          "nothing to come back to: the full window at once");
}

// The ACK that launched an up-crossing comes again (MC-DPSK ACKs are repeated). While the first OFDM
// group is on air a copy cannot answer it: read as a turn boundary it queued a second group behind the
// first (GUI, seed 44). It must be rejected as a candidate, not consumed: the monitor disarms on the
// detection it delivers, and the group's own ACK then went unheard (GUI, seed 42: crossing abandoned).
void test_waveform_follow_crossing_ack_copy_is_not_a_candidate() {
    Connection c;
    std::vector<Bytes> sent;
    c.setTransmitCallback([&](const Bytes& frame) { sent.push_back(frame); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.6f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes{0x10}, 0),
          "the first OFDM group's frame is in flight");
    // The launching ACK closed the last MC-DPSK burst: base - 1, no progress for the OFDM frame.
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload copy;
    copy.group_seq = 0x3F;
    copy.frame_mask = 0;
    copy.type = ultra::waveform::tone_burst_ack::AckType::Ack;
    copy.move_epoch = 0;
    const bool arq_verdict = c.isToneBurstAckCandidatePlausible(copy);
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload own = copy;
    own.group_seq = 0;  // the group's own ACK: through the frame on air
    CHECK(arq_verdict && c.isToneBurstAckCandidatePlausible(own),
          "fixture: both are ARQ-plausible candidates");
    ConnectionAdaptiveTestAccess::armCrossingLaunch(c, copy.group_seq, copy.frame_mask, 5000);
    CHECK(!c.isToneBurstAckCandidatePlausible(copy),
          "a copy heard while the group is on air is not a candidate: the monitor keeps listening");
    CHECK(c.isToneBurstAckCandidatePlausible(own),
          "the group's own ACK stays a candidate while the group is on air");
    ConnectionAdaptiveTestAccess::armCrossingLaunch(c, copy.group_seq, copy.frame_mask, -1);
    CHECK(c.isToneBurstAckCandidatePlausible(copy) == arq_verdict,
          "after the group's air end the same ACK is the ARQ's call again (a real report)");
    (void)sent;
}

// A one-frame MC-DPSK resend ends its physical turn and must say so: without PHYSICAL_BURST_END the
// receiver waited for a continuation and sent no ACK until the next RTO (GUI 60 s outage, one-frame
// fallback bursts: two resends lost 22 s each). The burst encoder stamps bursts; the timeout path
// sent single frames unstamped.
void test_mcdpsk_one_frame_resend_ends_its_turn() {
    Connection c;
    std::vector<Bytes> sent;
    c.setTransmitCallback([&](const Bytes& frame) { sent.push_back(frame); });
    // As the GUI and TNC wire it: the burst path owns timeout resends (handleArqTimeoutBatch).
    c.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
        for (const auto& f : frames) sent.push_back(f);
    });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes(40, 0x5A), 0),
          "one MC-DPSK DATA frame in flight");
    const size_t first = sent.size();
    for (int ms = 0; ms < 120000 && sent.size() == first; ms += 100) c.tick(100);
    CHECK(sent.size() > first, "the retransmission timeout resends it");
    if (sent.size() > first) {
        const auto resend = v2::DataFrame::deserialize(sent.back());
        CHECK(resend && (resend->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
              "the one-frame resend carries the end-of-turn marker");
    }
}

// An OFDM single frame is its whole physical turn and must say so, first send and resend alike
// (BUG-OFDM-SINGLETON-UNMARKED): frame-structure acquisition finds every frame, so an anchor no
// longer proves a standalone frame and the receiver held the unmarked frame's ACK to the
// descriptorless air ceiling (~11 s), past the sender's ACK window (GUI ITU Good 5 dB: the file's
// last frame decoded three times, its ACK dropped on each resend). Wide and narrow OFDM alike.
void test_ofdm_single_frame_ends_its_turn() {
    for (int narrow = 0; narrow < 2; ++narrow) {
        Connection c;
        std::vector<Bytes> sent;
        size_t burst_frames = 0;  // frames of the latest burst callback (0 = a single frame)
        c.setTransmitCallback([&](const Bytes& frame) {
            sent.push_back(frame);
            burst_frames = 0;
        });
        c.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
            for (const auto& f : frames) sent.push_back(f);
            burst_frames = frames.size();
        });
        if (narrow) {
            ConnectionAdaptiveTestAccess::makeConnectedNarrowOFDM(c);
        } else {
            ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 8.0f, 0.4f,
                                                            Modulation::QPSK);
        }
        const char* which = narrow ? "narrow" : "wide";
        CHECK(ConnectionAdaptiveTestAccess::sendBufferedSingleFrame(c, Bytes(40, 0x5A)),
              "one OFDM DATA frame in flight");
        if (narrow) {
            // 500 Hz: a lone data frame always leaves as a two-frame group (frame + addressed-away
            // pad) so the descriptor carries it: the warm 500 Hz receiver read a full-anchor singleton
            // as a group-start marker and never answered it (BUG-NARROW-SINGLETON-RESEND-UNANSWERED).
            CHECK(sent.size() == 2 && burst_frames == 2 &&
                      v2::isOFDMBurstPadHeader(v2::parseHeader(sent.back())),
                  "narrow: the single frame leaves as a padded group");
        } else {
            CHECK(sent.size() == 1, "the single frame goes out on its own");
            if (!sent.empty()) {
                const auto first = v2::DataFrame::deserialize(sent.back());
                CHECK(first && (first->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
                      std::string(which) + ": the single frame carries the end-of-turn marker");
            }
        }
        const size_t before = sent.size();
        for (int ms = 0; ms < 120000 && sent.size() == before; ms += 100) c.tick(100);
        CHECK(sent.size() > before, "the retransmission timeout resends it");
        if (sent.size() > before && narrow) {
            CHECK(burst_frames == 2 && v2::isOFDMBurstPadHeader(v2::parseHeader(sent.back())),
                  "narrow: the resend leaves as a padded group too");
        } else if (sent.size() > before && !narrow) {
            // Wide QPSK R1/2 is above the bottom rung: the resend after a silent round is a
            // two-frame group (frame + addressed-away pad) so a descriptor carries it
            // (BUG-LATENT-CRATER-ONE-RUNG); the burst encoder stamps that group's end.
            CHECK(burst_frames == 2 &&
                      v2::isOFDMBurstPadHeader(v2::parseHeader(sent.back())),
                  std::string(which) + ": the one-frame resend leaves as a padded group");
        } else if (sent.size() > before) {
            const auto resend = v2::DataFrame::deserialize(sent.back());
            CHECK(resend && (resend->flags & v2::Flags::PHYSICAL_BURST_END) != 0,
                  std::string(which) + ": the one-frame resend carries the end-of-turn marker");
        }
    }
}

// After a crossing the EVM window starts empty, and one group is one fade realization: it may lift
// the rung by one, not by three. One group certified 8PSK R2/3 -> 32QAM R2/3 and the next 32QAM group
// failed whole (GUI, ITU Good 20 dB, two seeds). A second group that agrees may jump.
void test_first_ofdm_group_climbs_one_rung() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 22.0f, 0.5f,
                                                    Modulation::QAM8);
    c.noteBurstChannelMeasured();
    const uint8_t incumbent = kRungIdxQam8R23;
    const uint8_t one_up = snapRungIndexUpToEnabled(incumbent);
    const std::vector<float> crest(5, 26.0f);
    const uint8_t first = ConnectionAdaptiveTestAccess::authorityAfterGroup(c, crest);
    CHECK(first != kRungIdxNone && first <= one_up,
          "one group of crest frames lifts the rung by one at most");
    const uint8_t second = ConnectionAdaptiveTestAccess::authorityAfterGroup(c, crest);
    CHECK(second > one_up, "a second group that agrees lets the climb go further");
}

// Retransmission timeouts in a row are no evidence against the rung: a dead channel kills every
// rung and the escape's MODE_CHANGE cannot land in it. Queued anyway, it committed at the return
// over a link whose next burst decoded at the old rung and collided with that burst's ACK (GUI,
// follow off, ITU Good dip: 22 s). An escape needs the latest round to have drawn an ACK.
void test_escape_needs_the_peer_heard() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.5f,
                                                    Modulation::QAM8);
    CHECK(ConnectionAdaptiveTestAccess::escapeEvidence(c), "a fresh link has heard its peer");
    ConnectionAdaptiveTestAccess::noteRound(c, 0, "rto");
    CHECK(!ConnectionAdaptiveTestAccess::escapeEvidence(c),
          "a round that drew no ACK: no evidence against the rung");
    ConnectionAdaptiveTestAccess::noteRound(c, 0, "toneburst-ack");
    CHECK(ConnectionAdaptiveTestAccess::escapeEvidence(c),
          "a crater ACK (no progress) is the peer answering: evidence");
    ConnectionAdaptiveTestAccess::noteRound(c, 2, "toneburst-ack");
    ConnectionAdaptiveTestAccess::noteRound(c, 0, "rto");
    ConnectionAdaptiveTestAccess::noteRound(c, 0, "rto");
    CHECK(!ConnectionAdaptiveTestAccess::escapeEvidence(c), "two silent rounds since the last ACK");

}

// The stuck-frame escape counts the ACK rounds a frame was missing from, never retransmissions
// into silence: GUI, follow off, ITU Good dips of 100-145 s - the first ACK after the return carried
// 8-11 silent "retx" and dropped 8PSK R2/3 -> QPSK R3/4, its MODE_CHANGE colliding twice.
void test_stuck_frame_escape_counts_heard_misses() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.5f,
                                                    Modulation::QAM8);
    ConnectionAdaptiveTestAccess::allowRateAdaptation(c);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes(40, 0x21), v2::Flags::MORE_FRAG),
          "a frame in flight (seq 0)");
    // Silent rounds until a frame has been resent six times (the modelled air schedule stretches
    // each deadline behind the queued resends).
    for (int r = 0; r < 60 && ConnectionAdaptiveTestAccess::arqRetries(c) < 6; ++r) {
        ConnectionAdaptiveTestAccess::arqTimeoutRound(c);
    }
    CHECK(ConnectionAdaptiveTestAccess::arqRetries(c) >= 6 &&
              ConnectionAdaptiveTestAccess::arqHeardMisses(c) == 0,
          "six silent resends, no heard miss");
    ConnectionAdaptiveTestAccess::arqAckWithout(c, 0);
    ConnectionAdaptiveTestAccess::noteRound(c, 0, "toneburst-ack");
    ConnectionAdaptiveTestAccess::pollStuckEscape(c);
    CHECK(!ConnectionAdaptiveTestAccess::modeChangePending(c) &&
              c.getDataModulation() == Modulation::QAM8 && c.getDataCodeRate() == CodeRate::R2_3,
          "the first (empty) ACK after the silence: one heard miss, six silent retries do not count");
    for (int r = 0; r < 4; ++r) {
        ConnectionAdaptiveTestAccess::arqAckWithout(c, 0);
        ConnectionAdaptiveTestAccess::noteRound(c, 0, "toneburst-ack");
    }
    CHECK(ConnectionAdaptiveTestAccess::arqHeardMisses(c) >= 5, "five ACKs without seq 0");
    ConnectionAdaptiveTestAccess::pollStuckEscape(c);
    CHECK(ConnectionAdaptiveTestAccess::modeChangePending(c) ||
              c.getDataModulation() != Modulation::QAM8 || c.getDataCodeRate() != CodeRate::R2_3,
          "missing from five ACKs the peer sent: the stuck-frame escape drops a rung");
}

// A copy of the ACK that launched a latent startup probe is not a monitor candidate while the probe
// group is airborne: consumed after delivery, it had already disarmed the monitor, and the probe's
// own verdict would have gone unheard (BUG-STARTUP-PROBE-COPY-DISARMS-MONITOR; the crossing ACK's
// copy showed what follows).
// BUG-TAIL-DEMOTE-VIA-MODE-CHANGE: at the file tail every chunk is out and none acknowledged.
// tryDescriptorModeSwitch counted only the unchunked bytes (0 there) and refused, so the receiver's
// demote fell back to a MODE_CHANGE exchange that retried into the trough it answered (GUI QSB:
// four 10 s retries, 43 s). The commit's move-epoch regrid re-queues the in-flight frames, which the
// new geometry carries in a descriptor-bearing burst: the demote must commit by descriptor.
void test_tail_demote_commits_by_descriptor() {
    Connection c;
    std::vector<Bytes> tx_frames;
    c.setTransmitCallback([&](const Bytes& d) { tx_frames.push_back(d); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.30f,
                                                    Modulation::QAM8);
    ultra::test::TempDir dir("tail_demote");
    CHECK(dir.valid(), "temp dir");
    const auto path = (std::filesystem::path(dir.path()) / "payload.bin").string();
    {
        std::ofstream out(path, std::ios::binary);
        for (size_t i = 0; i < 1100; ++i) out.put(static_cast<char>((i * 37 + 11) & 0xFF));
    }
    CHECK(ConnectionAdaptiveTestAccess::startFile(c, path), "start the file");
    for (int i = 0; i < 4 && !ConnectionAdaptiveTestAccess::fileFullyChunked(c); ++i) {
        ConnectionAdaptiveTestAccess::pumpFile(c);
    }
    CHECK(ConnectionAdaptiveTestAccess::fileFullyChunked(c) &&
              ConnectionAdaptiveTestAccess::arqInFlightBytes(c) > 0,
          "the file tail: every chunk out, none acknowledged");
    size_t mode_changes = 0;
    tx_frames.clear();
    const auto switches_before = c.getStats().descriptor_mode_switches;
    ConnectionAdaptiveTestAccess::obeyAuthority(c, kRungIdxQpskR23, /*accepted_clean_round=*/false);
    for (const auto& f : tx_frames) {
        const auto hdr = v2::parseHeader(f);
        if (hdr.valid && hdr.type == v2::FrameType::MODE_CHANGE) ++mode_changes;
    }
    CHECK(mode_changes == 0 && !ConnectionAdaptiveTestAccess::modeChangePendingNow(c),
          "no MODE_CHANGE exchange for a demote at the file tail");
    CHECK(c.getDataModulation() == Modulation::QPSK && c.getDataCodeRate() == CodeRate::R2_3 &&
              c.getStats().descriptor_mode_switches == switches_before + 1,
          "the demote committed at once, by descriptor");
}

// An MC-DPSK up-step probes with the lower rung's window (mcDpskProbeBurstFrames): with 4 codewords
// per frame DBPSK carries 2 frames per burst and DQPSK 3, so the first DQPSK bursts carry 2 until an
// ACK newer than the commanding one keeps DQPSK (4 codewords: the entry pick's Robust rung). At the
// 3 codewords almost every session uses both windows are 3 and nothing is capped.
void test_mcdpsk_up_step_probes_small() {
    // Rung indices by modulation (16-FSK is the bottom rung).
    const int kDbpsk = connection_policy::mcDpskRungIndexFor(Modulation::MFSK16_FAST);
    const int kDqpsk = connection_policy::mcDpskRungIndexFor(Modulation::DQPSK);
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::setDataFrameCodewords(c, 4);
    CHECK(ConnectionAdaptiveTestAccess::txInFlightCap(c) == 0, "no cap at DBPSK");
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDqpsk, 5);
    CHECK(ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::DQPSK, "steps up to DQPSK");
    CHECK(ConnectionAdaptiveTestAccess::txInFlightCap(c) == 2,
          "the probe carries the DBPSK window (2 frames), not DQPSK's 3");
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDqpsk, 5);
    CHECK(ConnectionAdaptiveTestAccess::txInFlightCap(c) == 2,
          "a repeated copy of the commanding ACK confirms nothing");
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDqpsk, 8);
    CHECK(ConnectionAdaptiveTestAccess::txInFlightCap(c) == 0,
          "the probe's own ACK keeps DQPSK: the full window");
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDbpsk, 11);
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDqpsk, 14);
    CHECK(ConnectionAdaptiveTestAccess::txInFlightCap(c) == 2, "a second up-step probes small again");
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kDbpsk, 17);
    CHECK(ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::MFSK16_FAST &&
              ConnectionAdaptiveTestAccess::txInFlightCap(c) == 0,
          "a failed probe steps down and clears the cap");

    Connection p;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(p);
    ConnectionAdaptiveTestAccess::setDataFrameCodewords(p, 3);  // the production MC-DPSK frame
    ConnectionAdaptiveTestAccess::obeyMcDpskRung(p, kDqpsk, 5);
    CHECK(ConnectionAdaptiveTestAccess::dataModulation(p) == Modulation::DQPSK &&
              ConnectionAdaptiveTestAccess::txInFlightCap(p) == 0,
          "at 3 codewords both windows are 3: no cap (unchanged behaviour)");
}

void test_startup_probe_launch_copy_is_not_a_candidate() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 20.0f, 0.5f,
                                                    Modulation::QPSK);
    CHECK(ConnectionAdaptiveTestAccess::sendFixedData(c, Bytes{0x10}, 0), "a frame in flight");
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload flagged;
    flagged.group_seq = 0x3F;
    flagged.type = ultra::waveform::tone_burst_ack::AckType::Ack;
    const uint8_t word = static_cast<uint8_t>(kRungIdxQpskR23 | kRungAuthorityStartupProbeFlag);
    flagged.rate_hint = word & 0x7;
    flagged.rung_cmd = (word >> 3) & 0x3;
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload plain = flagged;
    plain.rate_hint = kRungIdxQpskR23 & 0x7;
    plain.rung_cmd = (kRungIdxQpskR23 >> 3) & 0x3;
    const bool arq_verdict = c.isToneBurstAckCandidatePlausible(flagged);
    CHECK(arq_verdict, "fixture: the payload is ARQ-plausible");
    ConnectionAdaptiveTestAccess::setStartupProbeAirborne(c, true);
    CHECK(!c.isToneBurstAckCandidatePlausible(flagged),
          "while the probe is airborne a flagged copy is not a candidate");
    CHECK(c.isToneBurstAckCandidatePlausible(plain),
          "an unflagged ACK (the probe's own verdict) still is");
    ConnectionAdaptiveTestAccess::setStartupProbeAirborne(c, false);
    CHECK(c.isToneBurstAckCandidatePlausible(flagged) == arq_verdict,
          "with no probe airborne the flag changes nothing");
}

}  // namespace

// BUG-BINARY-FRAGMENT-OVERSIZE: a binary block (the TNC's data port) was cut to the compact DATA
// frame's capacity but sent in DATA_START/DATA_CONT/DATA_END frames, which keep the smaller v2
// layout, so the encoder truncated every fragment and no block over one frame arrived. Binary blocks
// now ride plain DATA frames behind their BINARY_OBJECT identity: every fragment must be a DATA frame
// the session's compact encoder accepts whole. Here (production defaults) because the compact layout
// exists only with the turbo data FEC.
void test_binary_fragments_fit_the_v2_frame() {
    for (const CodeRate rate : {CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4}) {
        Connection c;
        std::vector<Bytes> frames;
        c.setTransmitCallback([&](const Bytes& frame) { frames.push_back(frame); });
        c.setTransmitBurstCallback([&](const std::vector<Bytes>& group, uint16_t, uint8_t) {
            frames.insert(frames.end(), group.begin(), group.end());
        });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, rate, 20.0f, 0.10f, Modulation::QPSK);
        Bytes block(900);
        for (size_t i = 0; i < block.size(); ++i) block[i] = static_cast<uint8_t>(i * 7 + 3);
        CHECK(c.sendBinary(block), "900-byte binary block should be accepted");
        for (int i = 0; i < 20 && frames.empty(); ++i) {
            c.tick(100);
        }
        CHECK(frames.size() >= 2, "a 900-byte block should go out as several fragments");
        const int cw = ConnectionAdaptiveTestAccess::physicalDataFrameCWCount(c);
        for (const auto& f : frames) {
            const auto header = v2::parseHeader(f);
            CHECK(header.valid && header.type == v2::FrameType::DATA,
                  "a binary fragment must be a plain DATA frame");
            protocol::ofdm_frame::Position position;
            position.index = 0;
            position.count = 1;
            CHECK(protocol::ofdm_frame::encode(f, rate, cw, position).has_value(),
                  "every binary fragment must fit the compact frame the encoder sends it in");
        }
    }
}

// BUG-DISCONNECT-LOST-IN-FADE: the last useful DISCONNECT retry of a dual-listen OFDM session goes
// out on the robust waveform (MC-DPSK), the earlier copies on the session's OFDM.
// BUG-TURN-CONTROL-LOST-AT-OFDM-FLOOR: a TURN_REQUEST retry into an OFDM link silent for a whole
// retry interval rides MC-DPSK; never while the peer is being heard (a healthy peer holding the turn
// is sending, and a robust frame would pull its dual-listen receiver down mid-transfer).
void test_turn_request_retry_rides_robust_waveform_only_into_silence() {
    for (const bool peer_heard : {false, true}) {
        Connection c;
        int robust = 0;
        std::vector<int> robust_at_request;
        c.setTransmitCallback([&](const Bytes& f) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::TURN_REQUEST) robust_at_request.push_back(robust);
        });
        c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
        ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 3.0f, 0.0f,
                                                        Modulation::QPSK);
        ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
        ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
        CHECK(c.sendMessage("after bulk"), "a message queues while the peer holds the turn");
        const uint32_t retry_ms = ConnectionAdaptiveTestAccess::turnRequestRetransmitMs(c);
        for (int i = 0; i < 40 && robust_at_request.size() < 3; ++i) {
            if (peer_heard) ConnectionAdaptiveTestAccess::notePeerHeard(c);
            c.tick(retry_ms / 4 + 1);
        }
        CHECK(robust_at_request.size() >= 3, "the request is retried");
        if (robust_at_request.size() < 3) continue;
        CHECK(robust_at_request[0] == 0, "the first request goes on the session waveform");
        if (peer_heard) {
            CHECK(robust == 0, "no robust retry while the peer is heard");
        } else {
            CHECK(robust_at_request[1] == 1, "the first retry into silence rides MC-DPSK");
        }
    }
}

// BUG-TURN-REQUEST-RETRY-WINDOW-RTO: a wideband OFDM TURN_REQUEST retry waits for the token
// exchange, not the ARQ's whole-window timeout (44.8 s at window 16 after a bulk). A retry on the
// robust waveform waits for the MC-DPSK round trip its answer rides (an 8.4 s retry keyed over every
// 4.9 s MC-DPSK TURNOVER). A first try goes light (its peer is warm); a retry keeps the full anchor.
void test_turn_request_retry_intervals() {
    Connection c;
    int robust = 0;
    int light = 0;
    struct Sent { uint64_t t; int robust; int light; };
    std::vector<Sent> sent;
    uint64_t now = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::TURN_REQUEST) sent.push_back({now, robust, light});
    });
    c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
    c.setLightControlOnceCallback([&]() { ++light; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 15.0f, 0.5f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::setArqWindow(c, 16, 44750);
    ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::turnRequestRetransmitMs(c);
    CHECK(retry_ms < 20000, "the OFDM retry interval is the token exchange, not the window RTO");
    CHECK(c.sendMessage("after bulk"), "a message queues while the peer holds the turn");
    for (int i = 0; i < 2000 && sent.size() < 3; ++i) {
        c.tick(100);
        now += 100;
    }
    CHECK(sent.size() >= 3, "the request is retried");
    if (sent.size() < 3) return;
    CHECK(sent[0].light == 1 && sent[0].robust == 0, "the first try goes light on the session waveform");
    CHECK(sent[1].light == 1, "a retry keeps the full anchor");
    CHECK(sent[1].t - sent[0].t <= retry_ms + 200, "the OFDM retry comes after one token exchange");
    CHECK(sent[1].robust == 1, "the retry into silence rides MC-DPSK");
    const uint32_t robust_rt =
        ConnectionAdaptiveTestAccess::robustControlRoundTripMs(c, Modulation::AUTO);
    CHECK(robust_rt > 2 * 4800, "a robust round trip covers two ~4.9 s 16-FSK-F frames");
    CHECK(sent[2].t - sent[1].t + 200 >= robust_rt,
          "the retry after a robust request waits out the MC-DPSK round trip");
}

// A first-try TURN_REQUEST on the light preamble is retried after the light exchange (the 0.21 s
// request, a full-anchor TURNOVER, each found by frame structure), not after the full-anchor exchange
// with its two 2.5 s chirp-search windows; the retry into silence still rides MC-DPSK, and a VOX
// release lengthens the wait by exactly that release.
void test_light_turn_request_retry_priced_on_its_exchange() {
    Connection c;
    int robust = 0;
    int light = 0;
    struct Sent { uint64_t t; int robust; int light; };
    std::vector<Sent> sent;
    uint64_t now = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::TURN_REQUEST) sent.push_back({now, robust, light});
    });
    c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
    c.setLightControlOnceCallback([&]() { ++light; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 15.0f, 0.5f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::setArqWindow(c, 16, 44750);
    ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
    const uint32_t full_ms = ConnectionAdaptiveTestAccess::turnRequestRetransmitMs(c);
    const uint32_t light_ms = ConnectionAdaptiveTestAccess::lightTurnRequestRetransmitMs(c);
    std::cout << "  light TURN_REQUEST retry " << light_ms << " ms, full-anchor " << full_ms << " ms\n";
    CHECK(light_ms + 3000 < full_ms,
          "the light exchange is seconds shorter than the full-anchor one (no chirp-search windows)");
    // Both tokens on the air with their keying: the request (0.21 s) and a full-anchor TURNOVER
    // (1.41 s), 2 x (150 + 50) ms - and the slowest answer measured (TNC sweep 19: 2.9 s).
    CHECK(light_ms >= 2900 && light_ms >= 210 + 1410 + 2 * 200,
          "never before the answer could have arrived");
    c.setOwnTxReleaseMs(530);
    CHECK(ConnectionAdaptiveTestAccess::lightTurnRequestRetransmitMs(c) == light_ms + 530,
          "the peer waits out this station's VOX release before it answers");
    c.setOwnTxReleaseMs(0);
    CHECK(c.sendMessage("short reply"), "a message queues while the peer holds the turn");
    for (int i = 0; i < 2000 && sent.size() < 2; ++i) {
        c.tick(100);
        now += 100;
    }
    CHECK(sent.size() >= 2, "the request is retried");
    if (sent.size() < 2) return;
    CHECK(sent[0].light == 1 && sent[0].robust == 0, "the first try goes light");
    CHECK(sent[1].t - sent[0].t + 100 >= light_ms && sent[1].t - sent[0].t <= light_ms + 200,
          "the retry comes one light exchange after the first try");
    CHECK(sent[1].robust == 1,
          "a peer silent for the whole light exchange gets the retry on MC-DPSK (R3)");
}

// BUG-TURN-REQUEST-OFDM-AT-FLOOR: a session whose OFDM TURN_REQUEST went unanswered and whose robust
// retry drew an MC-DPSK TURNOVER sends its NEXT first request on MC-DPSK (planControlTx R7).
void test_turn_request_learns_the_faster_waveform() {
    Connection c;
    int robust = 0;
    std::vector<int> robust_at_request;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::TURN_REQUEST) robust_at_request.push_back(robust);
    });
    c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 3.0f, 0.0f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
    CHECK(c.sendMessage("first"), "a message queues while the peer holds the turn");
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::turnRequestRetransmitMs(c);
    for (int i = 0; i < 40 && robust == 0; ++i) c.tick(retry_ms / 4 + 1);
    CHECK(robust_at_request.size() >= 2 && robust_at_request[0] == 0 && robust == 1,
          "the OFDM request goes unanswered, its retry rides MC-DPSK");
    c.tick(1000);  // the robust exchange's round trip
    c.noteRxFrameMcDpsk(true);
    c.onFrameReceived(v2::ControlFrame::makeTurnover("K2DEF", "W1ABC").serialize(), false);
    c.noteRxFrameMcDpsk(false);
    for (int i = 0; i < 8; ++i) c.tick(500);
    ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
    robust_at_request.clear();
    const int robust_before = robust;
    CHECK(c.sendMessage("second"), "the next message queues");
    for (int i = 0; i < 40 && robust_at_request.empty(); ++i) c.tick(250);
    CHECK(!robust_at_request.empty(), "the next request is sent");
    CHECK(!robust_at_request.empty() && robust_at_request[0] == robust_before + 1,
          "the next FIRST request rides MC-DPSK, the waveform that answered");
}

// BUG-REPLY-ON-WRONG-WAVEFORM: in an OFDM session a control frame that arrived on MC-DPSK is
// answered on MC-DPSK (DISCONNECT ack, TURNOVER); one that arrived on OFDM is answered on OFDM.
void test_control_reply_rides_the_arrival_waveform() {
    for (const bool arrived_mcdpsk : {true, false}) {
        for (const v2::FrameType req : {v2::FrameType::DISCONNECT, v2::FrameType::TURN_REQUEST}) {
            Connection c;
            int robust = 0;
            int robust_at_reply = -1;
            const v2::FrameType want = req == v2::FrameType::DISCONNECT ? v2::FrameType::ACK
                                                                        : v2::FrameType::TURNOVER;
            c.setTransmitCallback([&](const Bytes& f) {
                const auto h = v2::parseHeader(f);
                if (h.valid && h.type == want && robust_at_reply < 0) robust_at_reply = robust;
            });
            c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
            ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 3.0f, 0.0f,
                                                            Modulation::QPSK);
            ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
            ConnectionAdaptiveTestAccess::makeLocalIss(c);  // holds the turn, nothing to send
            const Bytes frame = req == v2::FrameType::DISCONNECT
                                    ? v2::ControlFrame::makeDisconnect("K2DEF", "W1ABC").serialize()
                                    : v2::ControlFrame::makeTurnRequest("K2DEF", "W1ABC").serialize();
            c.noteRxFrameMcDpsk(arrived_mcdpsk);
            c.onFrameReceived(frame, false);
            for (int i = 0; i < 20 && robust_at_reply < 0; ++i) c.tick(500);
            const char* name = req == v2::FrameType::DISCONNECT ? "DISCONNECT ack" : "TURNOVER";
            CHECK(robust_at_reply >= 0, std::string(name) + " is sent");
            if (arrived_mcdpsk) {
                CHECK(robust_at_reply == 1,
                      std::string(name) + " to an MC-DPSK request rides MC-DPSK");
            } else {
                CHECK(robust_at_reply == 0, std::string(name) + " to an OFDM request stays on OFDM");
            }
        }
    }
}

// BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP: a message in flight is re-gridded across every crossing the
// receiver commands; only failure-driven geometry changes spend its regrid allowance (TNC pingpong,
// ITU Good 8 dB: the third crossing abandoned a 180-byte message on a delivering link).
void test_message_survives_receiver_commanded_crossings() {
    Connection c;
    int failed = 0;
    c.setMessageTxStatusCallback([&](const Connection::MessageTxStatusEvent& e) {
        if (e.status == Connection::MessageTxStatus::FAILED) ++failed;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 8.0f, 0.4f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    CHECK(c.sendMessage(std::string(180, 'm')), "the message is accepted");
    for (int i = 0; i < 4; ++i) c.tick(250);
    int crossings = 0;
    for (int round = 0; round < 3; ++round) {
        crossings += ConnectionAdaptiveTestAccess::obeyCrossing(
                         c, connection_policy::encodeMcDpskRungCommand(0)) ? 1 : 0;
        for (int i = 0; i < 4; ++i) c.tick(250);
        crossings += ConnectionAdaptiveTestAccess::obeyCrossing(c, kRungIdxQpskR12) ? 1 : 0;
        for (int i = 0; i < 4; ++i) c.tick(250);
    }
    CHECK(crossings == 6, "six receiver-commanded crossings");
    CHECK(failed == 0, "no crossing the receiver commanded abandons the message");
}

// The robust copy goes out at the constellation the peer's MC-DPSK decoder runs: its listener's
// ROBUST_MID normally, the rung the session left while this end's up-crossing is unconfirmed (the
// peer's MC-DPSK decoder is still its primary there). TNC reconnect, AWGN 3 dB seed 301.
void test_robust_control_targets_the_peer_mcdpsk_decoder() {
    Connection c;
    std::vector<Modulation> sent;
    c.setRobustControlOnceCallback([&](Modulation m) { sent.push_back(m); });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(c, kRungIdxQpskR14), "the sender crosses up");
    CHECK(ConnectionAdaptiveTestAccess::robustControlModulation(c) == Modulation::DQPSK,
          "an unconfirmed up-crossing: robust control at the DQPSK rung the peer still runs");
    // BUG-CLOSE-DURING-UNCONFIRMED-UPCROSS: a close in that state returns to the peer's waveform.
    c.disconnect();
    CHECK(ConnectionAdaptiveTestAccess::negotiatedMode(c) == WaveformMode::MC_DPSK &&
              ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::DQPSK,
          "the close goes back to MC-DPSK DQPSK, the waveform the peer's primary runs");
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(c);
    for (int i = 0; i < 4; ++i) c.tick(retry_ms);
    CHECK(sent.empty(), "every copy is MC-DPSK already: no robust-once switch is needed");

    Connection d;
    std::vector<Modulation> sent_d;
    d.setRobustControlOnceCallback([&](Modulation m) { sent_d.push_back(m); });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(d, CodeRate::R1_2, 15.0f, 0.10f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(d);
    d.disconnect();
    for (int i = 0; i < 4; ++i) d.tick(ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(d));
    CHECK(sent_d.size() == 1 &&
              sent_d[0] == connection_policy::ladderRungForId(LadderRungId::ROBUST_MID).modulation,
          "a settled OFDM session: the robust copy at the listener's ROBUST_MID");
}

// BUG-MCDPSK-STEPDOWN-KEEPS-WINDOW: a TURN_REQUEST retry that steps the MC-DPSK rung down (R8)
// re-derives the ARQ geometry from the new rung, as every other rung change does: it kept the old
// rung's window, and the receiver (which derives the window from the rung it decodes) ACKed into the
// sender's burst. Here DQPSK -> 16-FSK-F at 4 codewords (windows 3 and 2).
// BUG-MCDPSK-CONTROL-STEP-SAME-PHY: from 16-FSK-F the retry keeps its rung - 16-FSK sends the same
// request, and its data at twice the length the receiver expects (TNC sweep 5, AWGN 3 dB seed 44
// `pingpong`: 3-frame 16-FSK bursts, every ACK keyed into them, the link timed out).
void test_mcdpsk_turn_request_step_down_rederives_the_window() {
    const auto run = [](Modulation session_mod, int cw) {
        Connection c;
        struct Sent { Modulation mod; size_t window; uint32_t ack_timeout; };
        std::vector<Sent> sent;
        c.setTransmitCallback([&](const Bytes& f) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::TURN_REQUEST) {
                sent.push_back({ConnectionAdaptiveTestAccess::dataModulation(c),
                                ConnectionAdaptiveTestAccess::arqWindow(c),
                                ConnectionAdaptiveTestAccess::ackTimeoutMs(c)});
            }
        });
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
        ConnectionAdaptiveTestAccess::setDataMode(c, session_mod, CodeRate::R1_4);
        ConnectionAdaptiveTestAccess::setDataFrameCodewords(c, cw);  // re-derives the ARQ
        ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(c);
        static_cast<void>(c.sendMessage("after the peer's turn"));
        for (int i = 0; i < 4000 && sent.size() < 2; ++i) c.tick(100);
        return sent;
    };
    const auto window_at = [](Modulation mod, int cw) {
        return connection_policy::mcDpskWindowSizeForTiming(
            connection_policy::mcDpskFrameTiming(mod, 8, 1024, cw));
    };
    CHECK(window_at(Modulation::MFSK16_FAST, 4) < window_at(Modulation::DQPSK, 4),
          "fixture: at 4 codewords 16-FSK-F's window is smaller than DQPSK's");
    const auto dq = run(Modulation::DQPSK, 4);
    CHECK(dq.size() >= 2, "DQPSK: the request is retried into silence");
    CHECK(dq[0].mod == Modulation::DQPSK && dq[0].window == window_at(Modulation::DQPSK, 4),
          "DQPSK: the first request at the session rung and window");
    CHECK(dq[1].mod == Modulation::MFSK16_FAST, "DQPSK: the retry steps down to 16-FSK-F (R8)");
    CHECK(dq[1].window == window_at(Modulation::MFSK16_FAST, 4),
          "DQPSK: the window follows the rung (got " + std::to_string(dq[1].window) + ")");
    CHECK(dq[1].ack_timeout != dq[0].ack_timeout, "DQPSK: so does the ACK timeout");
    const auto fast = run(Modulation::MFSK16_FAST, 3);
    CHECK(fast.size() >= 2, "16-FSK-F: the request is retried into silence");
    CHECK(fast[1].mod == Modulation::MFSK16_FAST && fast[1].window == fast[0].window,
          "16-FSK-F: the retry keeps the rung and its window");
}

// BUG-FORCED-PROFILE-MCDPSK-RUNG-UNPINNED: an operator's forced profile gates every actuator - the OFDM
// ladder and the waveform follow yielded to it, the MC-DPSK rung moves did not. A pinned DQPSK session
// stays DQPSK through the receiver's rung command, a silent retransmission timeout and a TURN_REQUEST
// retry into silence; the same session unpinned takes each step (the control).
void test_forced_mcdpsk_profile_holds_its_rung() {
    const int kMfsk = connection_policy::mcDpskRungIndexFor(Modulation::MFSK16);
    for (bool pinned : {false, true}) {
        const std::string arm = pinned ? "pinned: " : "unpinned: ";
        // The receiver's command.
        Connection c;
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
        ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
        ConnectionAdaptiveTestAccess::setDataFrameCodewords(c, 4);
        if (pinned) ConnectionAdaptiveTestAccess::pinDataProfile(c);
        ConnectionAdaptiveTestAccess::obeyMcDpskRung(c, kMfsk, 5);
        CHECK((ConnectionAdaptiveTestAccess::dataModulation(c) == Modulation::DQPSK) == pinned,
              arm + "the receiver's 16-FSK command " + (pinned ? "is not obeyed" : "is obeyed"));

        // A silent retransmission timeout (DQPSK steps to 16-FSK-F on the first).
        Connection t;
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(t);
        ConnectionAdaptiveTestAccess::setDataMode(t, Modulation::DQPSK, CodeRate::R1_4);
        ConnectionAdaptiveTestAccess::setDataFrameCodewords(t, 4);
        if (pinned) ConnectionAdaptiveTestAccess::pinDataProfile(t);
        CHECK(ConnectionAdaptiveTestAccess::sendFixedData(t, Bytes(40, 0x5A), v2::Flags::MORE_FRAG),
              arm + "a frame in flight");
        ConnectionAdaptiveTestAccess::fallBackOnTimeout(
            t, ConnectionAdaptiveTestAccess::ackTimeoutMs(t) + 1);
        CHECK((ConnectionAdaptiveTestAccess::dataModulation(t) == Modulation::DQPSK) == pinned,
              arm + "a silent timeout " + (pinned ? "keeps DQPSK" : "steps down"));

        // A TURN_REQUEST retry into silence (R8 steps DQPSK to 16-FSK-F).
        Connection r;
        std::vector<Modulation> at_request;
        r.setTransmitCallback([&](const Bytes& f) {
            const auto h = v2::parseHeader(f);
            if (h.valid && h.type == v2::FrameType::TURN_REQUEST) {
                at_request.push_back(ConnectionAdaptiveTestAccess::dataModulation(r));
            }
        });
        ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(r);
        ConnectionAdaptiveTestAccess::setDataMode(r, Modulation::DQPSK, CodeRate::R1_4);
        ConnectionAdaptiveTestAccess::setDataFrameCodewords(r, 4);
        if (pinned) ConnectionAdaptiveTestAccess::pinDataProfile(r);
        ConnectionAdaptiveTestAccess::makeLocalIrsWaitingForTurn(r);
        static_cast<void>(r.sendMessage("after the peer's turn"));
        for (int i = 0; i < 4000 && at_request.size() < 2; ++i) r.tick(100);
        CHECK(at_request.size() >= 2, arm + "the request is retried into silence");
        if (at_request.size() >= 2) {
            CHECK((at_request[1] == Modulation::DQPSK) == pinned,
                  arm + "the retry " + (pinned ? "keeps DQPSK" : "steps down"));
        }
    }
}

// BUG-MCDPSK-CLOSE-STUCK-ON-UNPROVEN-RUNG: an unanswered MC-DPSK close steps one rung down per retry.
void test_mcdpsk_close_retries_step_down() {
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::setDataMode(c, Modulation::DQPSK, CodeRate::R1_4);
    std::vector<Modulation> at_copy;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::DISCONNECT) {
            at_copy.push_back(ConnectionAdaptiveTestAccess::dataModulation(c));
        }
    });
    c.disconnect();
    for (int i = 0; i < 400 && at_copy.size() < 3; ++i) c.tick(500);
    CHECK(at_copy.size() >= 3, "the close is retried");
    if (at_copy.size() >= 3) {
        CHECK(at_copy[0] == Modulation::DQPSK, "the first copy at the session rung");
        CHECK(at_copy[1] == Modulation::MFSK16_FAST, "the first retry one rung down (16-FSK-F)");
        // BUG-MCDPSK-CONTROL-STEP-SAME-PHY: 16-FSK sends the same DISCONNECT as 16-FSK-F.
        CHECK(at_copy[2] == Modulation::MFSK16_FAST,
              "no step from 16-FSK-F: 16-FSK's control frame is the same");
    }
}

// The commanded rung applied at its MODE_CHANGE ACK keeps the receiver-command provenance (TNC short,
// ITU Good 15 dB seed 412: the third such change abandoned a 900-byte message).
void test_message_survives_commanded_mode_changes() {
    Connection c;
    int failed = 0;
    c.setMessageTxStatusCallback([&](const Connection::MessageTxStatusEvent& e) {
        if (e.status == Connection::MessageTxStatus::FAILED) ++failed;
    });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R2_3, 15.0f, 0.4f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    ConnectionAdaptiveTestAccess::makeLocalIss(c);
    CHECK(c.sendMessage(std::string(900, 'm')), "the message is accepted");
    for (int i = 0; i < 4; ++i) c.tick(250);
    const CodeRate rates[] = {CodeRate::R1_2, CodeRate::R2_3, CodeRate::R1_2, CodeRate::R2_3};
    for (const CodeRate r : rates) {
        ConnectionAdaptiveTestAccess::commandedModeChangeAcked(c, Modulation::QPSK, r);
        for (int i = 0; i < 4; ++i) c.tick(250);
    }
    CHECK(failed == 0, "receiver-commanded MODE_CHANGEs never abandon the message");
}

void test_last_disconnect_retry_rides_robust_waveform() {
    Connection c;
    int robust = 0;
    std::vector<int> robust_at_copy;
    int copies = 0;
    c.setTransmitCallback([&](const Bytes& f) {
        const auto h = v2::parseHeader(f);
        if (h.valid && h.type == v2::FrameType::DISCONNECT) {
            ++copies;
            robust_at_copy.push_back(robust);
        }
    });
    c.setRobustControlOnceCallback([&](Modulation) { ++robust; });
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.10f,
                                                    Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);  // an automatic-rate session
    CHECK(ConnectionAdaptiveTestAccess::dualListen(c), "the fixture runs dual-listen");
    c.disconnect();
    const uint32_t retry_ms = ConnectionAdaptiveTestAccess::disconnectRetryIntervalMs(c);
    for (int i = 0; i < 4; ++i) c.tick(retry_ms);
    const int useful = ConnectionAdaptiveTestAccess::disconnectUsefulRetryCount(c);
    CHECK(copies == 1 + useful, "the initial DISCONNECT plus every useful retry is sent");
    CHECK(robust == 1, "exactly one copy rides the robust waveform");
    CHECK(!robust_at_copy.empty() && robust_at_copy.back() == 1 &&
              (robust_at_copy.size() < 2 || robust_at_copy[robust_at_copy.size() - 2] == 0),
          "it is the last useful retry");
}

// An up-crossing from MC-DPSK to OFDM at the same code rate and codeword count must not carry frames
// cut at the MC-DPSK compact capacity into OFDM frames that cannot hold them (DQPSK R1/4 cw4 carries
// 73 bytes, an OFDM QPSK R1/4 cw4 compact frame 72): every DATA frame sent after the crossing fits the
// OFDM frame it goes out in.
void test_up_crossing_frames_fit_the_ofdm_frame() {
    Connection c;
    std::vector<Bytes> sent;
    c.setTransmitCallback([&](const Bytes& f) { sent.push_back(f); });
    c.setTransmitBurstCallback([&](const std::vector<Bytes>& fs, uint16_t, uint8_t) {
        sent.insert(sent.end(), fs.begin(), fs.end());
    });
    ConnectionAdaptiveTestAccess::makeConnectedMCDPSK(c);
    ConnectionAdaptiveTestAccess::setMcDpskRung(c, Modulation::DQPSK, CodeRate::R1_4, 4);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(c);
    CHECK(c.sendMessage(std::string(700, 'x')), "a multi-frame message enters the sender");
    for (int i = 0; i < 8; ++i) c.tick(250);
    const size_t before = sent.size();
    size_t largest_before = 0;
    for (const auto& f : sent) {
        const auto h = v2::parseHeader(f);
        if (h.valid && !h.is_control && h.type == v2::FrameType::DATA) {
            largest_before = std::max(
                largest_before, f.size() - v2::DataFrame::HEADER_SIZE - v2::DataFrame::CRC_SIZE);
        }
    }
    CHECK(largest_before > v2::ofdmSessionPayloadCapacity(CodeRate::R1_4, 4),
          "fixture: frames cut at the MC-DPSK capacity exceed the OFDM frame (" << largest_before
                                                                             << " B)");
    CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(c, kRungIdxQpskR14), "the up-crossing is obeyed");
    const CodeRate rate = ConnectionAdaptiveTestAccess::dataCodeRate(c);
    const int cw = ConnectionAdaptiveTestAccess::dataFrameCodewords(c);
    std::cout << "    crossed to " << waveformModeToString(ConnectionAdaptiveTestAccess::negotiatedMode(c))
              << " " << codeRateToString(rate) << " cw=" << cw << "\n";
    for (int i = 0; i < 400; ++i) c.tick(250);  // 100 s: resends and new frames
    const size_t capacity = v2::ofdmSessionPayloadCapacity(rate, cw);
    size_t data_frames = 0, oversized = 0, largest = 0;
    for (size_t i = before; i < sent.size(); ++i) {
        const auto h = v2::parseHeader(sent[i]);
        if (!h.valid || h.is_control || h.type != v2::FrameType::DATA) continue;
        ++data_frames;
        const size_t payload = sent[i].size() - v2::DataFrame::HEADER_SIZE - v2::DataFrame::CRC_SIZE;
        largest = std::max(largest, payload);
        if (payload > capacity) ++oversized;
    }
    std::cout << "    after the crossing: " << data_frames << " DATA frames, largest payload " << largest
              << " B, OFDM capacity " << capacity << " B\n";
    CHECK(data_frames > 0, "the message keeps going after the crossing");
    CHECK(oversized == 0, "every DATA frame after the up-crossing fits its OFDM frame (" << oversized
                                << " of " << data_frames << " exceed " << capacity << " B)");
}

// 81d7a1ae (BUG-SALVAGE-COMPLETES-STALE-OBJECT) made the receiver cut a half-reassembled object on any
// move-epoch change, not only on the EPOCH_REBASE frame. Every sender path that changes the epoch in
// the middle of an object resumes it (OBJECT_RESUME) or fails it. Two stations, real ARQ at both
// ends (frames as bytes, the receiver's tone ACKs handed to the sender's ACK path): a multi-fragment
// message with a receiver-commanded rate change, then a waveform crossing, in its middle, is
// delivered whole and once.
void runTwoStationMessage(bool crossing) {
    Connection a, b;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(a, CodeRate::R1_2, 15.0f, 0.4f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::allowWaveformFollow(a);
    ConnectionAdaptiveTestAccess::makeConnectedOFDMPeer(b, CodeRate::R1_2, Modulation::QPSK);
    std::vector<Bytes> to_b, to_a;
    std::vector<ultra::waveform::tone_burst_ack::ToneBurstAckPayload> acks_to_a;
    a.setTransmitCallback([&](const Bytes& f) { to_b.push_back(f); });
    a.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
        for (const auto& f : frames) to_b.push_back(f);
    });
    b.setTransmitCallback([&](const Bytes& f) { to_a.push_back(f); });
    b.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
        for (const auto& f : frames) to_a.push_back(f);
    });
    b.setTransmitToneBurstAckCallback(
        [&](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& p, bool) { acks_to_a.push_back(p); });
    std::vector<std::string> got;
    b.setMessageReceivedCallback([&](const std::string& t) { got.push_back(t); });
    int failed = 0, delivered = 0;
    a.setMessageTxStatusCallback([&](const Connection::MessageTxStatusEvent& e) {
        if (e.status == Connection::MessageTxStatus::FAILED) ++failed;
        if (e.status == Connection::MessageTxStatus::DELIVERED) ++delivered;
    });
    std::string text;
    for (int i = 0; i < 2400; ++i) text.push_back(static_cast<char>('a' + (i * 7 + i / 26) % 26));
    CHECK(a.sendMessage(text), "the message is accepted");
    size_t frames_seen = 0;
    bool changed = false;
    std::set<uint8_t> epochs;
    size_t inflight_at_change = 0;
    int resumes = 0;
    // Mid-object: the receiver holds the first burst's frames, the sender has not heard their ACK
    // (its frames are in flight) and the object's later fragments are still to be sent.
    auto change = [&]() {
        changed = true;
        inflight_at_change = ConnectionAdaptiveTestAccess::arqInFlightBytes(a);
        if (crossing) {
            CHECK(ConnectionAdaptiveTestAccess::obeyCrossing(a, connection_policy::encodeMcDpskRungCommand(0)),
                  "the receiver-commanded crossing to MC-DPSK is obeyed mid-object");
        } else {
            // A receiver-authority DOWN command obeys at once (a failing window never drains):
            // the regrid path, not a deferral.
            ConnectionAdaptiveTestAccess::obeyAuthority(a, kRungIdxQpskR14, false);
        }
    };
    auto pump = [&]() {
        while (!to_b.empty() || !to_a.empty() || !acks_to_a.empty()) {
            auto fb = std::move(to_b); to_b.clear();
            for (const auto& f : fb) {
                if (auto d = v2::DataFrame::deserialize(f)) {
                    epochs.insert(v2::epochFromFlags(d->flags));
                    if (!d->payload.empty() &&
                        d->payload[0] == static_cast<uint8_t>(PayloadType::OBJECT_RESUME)) {
                        ++resumes;
                    }
                }
                b.onFrameReceived(f);
                ++frames_seen;
            }
            if (!changed && frames_seen >= 2) change();
            auto fa = std::move(to_a); to_a.clear();
            for (const auto& f : fa) a.onFrameReceived(f);
            auto ka = std::move(acks_to_a); acks_to_a.clear();
            for (const auto& k : ka) {
                ultra::waveform::tone_burst_ack::ToneBurstAckDetection d;
                d.payload = k;
                d.noise_ratio = 10.0f;
                d.correlation_peak = 1.0f;
                (void)a.onToneBurstAck(d);
            }
        }
    };
    for (int ms = 0; ms < 3600000 && got.empty() && failed == 0; ms += 100) {
        pump();
        a.tick(100);
        b.tick(100);
    }
    pump();
    const char* what = crossing ? "crossing" : "rate change";
    std::cout << "two stations, " << what << " mid-object: " << frames_seen << " frames, "
              << got.size() << " delivered, sender failed " << failed << ", move epochs "
              << epochs.size() << ", OBJECT_RESUME frames " << resumes << ", " << inflight_at_change
              << " bytes in flight at the change, rate after "
              << codeRateToString(ConnectionAdaptiveTestAccess::dataCodeRate(a)) << " on "
              << waveformModeToString(ConnectionAdaptiveTestAccess::negotiatedMode(a)) << "\n";
    // Resumed (OBJECT_RESUME from the acknowledged prefix) or re-sent from byte 0 when no prefix was
    // acknowledged: either way the receiver cut the old era's partial object and completes once.
    CHECK(got.size() == 1, "the message is delivered once");
    CHECK(got.front() == text, "the message is delivered whole");
    CHECK(failed == 0, "the sender never abandons the message");
    CHECK(changed && epochs.size() >= 2,
          "the move epoch changed inside the object (the case 81d7a1ae cuts on)");
    CHECK(inflight_at_change > 0, "frames of the object were in flight at the change");
}

void test_two_station_message_survives_mid_object_rate_change() { runTwoStationMessage(false); }
void test_two_station_message_survives_mid_object_crossing() { runTwoStationMessage(true); }

// Stop TX between two bursts of an object (the first burst acknowledged, nothing in flight, the
// object's later fragments not yet sent): the sender fails the object, so the receiver's partial
// copy is dead too. The next payload must not be appended to it.

// N3 clock seam: the connection reads its wall time through setSteadyClock, so a harness that runs
// faster than real time keeps the sender's burst-end model (and with it the ARQ deadlines) on its
// own clock. Without the seam every keydown modeled its end in real time.
static void test_injected_clock_drives_burst_end_model() {
    std::printf("\n[injected clock drives the burst-end model]\n");
    Connection c;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(c, CodeRate::R1_2, 15.0f, 0.05f, Modulation::QPSK);
    auto fake = std::chrono::steady_clock::time_point{} + std::chrono::hours(1);
    c.setSteadyClock([&fake]() { return fake; });
    std::vector<Bytes> frames;
    for (uint16_t i = 0; i < 4; ++i) {
        frames.push_back(v2::DataFrame::makeData("W1ABC", "K2DEF", i, Bytes(40, 0x55)).serialize());
    }
    CHECK(ConnectionAdaptiveTestAccess::noteKeydown(c, frames) == 0, "first burst queues behind nothing");
    // A second burst submitted at the same instant queues behind the whole first one: its delay is
    // the first burst's modeled airtime, read on the injected clock.
    const uint32_t airtime = ConnectionAdaptiveTestAccess::noteKeydown(c, frames);
    CHECK(airtime > 100, "the second burst queues behind the first (" << airtime << " ms)");
    CHECK(ConnectionAdaptiveTestAccess::sinceBurstEndMs(c) == 0, "still keyed down on the injected clock");
    // Hours of real time could pass here: only the injected clock counts.
    fake += std::chrono::milliseconds(2 * airtime + 750);
    const uint32_t since = ConnectionAdaptiveTestAccess::sinceBurstEndMs(c);
    CHECK(since == 750, "listening time follows the injected clock (" << since << " ms, want 750)");
}

// A1 (ARCHITECTURE_PLAN): a connected station handles only its peer's frames. A frame addressed to
// it by a third station - a DISCONNECT retry from a station it worked before, another QSO's DATA
// for the same callsign - must not end the session or enter its ARQ window. Each case is run from
// the peer too, so the fixture is shown to act on the frame when the sender is right.
static Bytes messageObjectFrame(const std::string& src, const std::string& dst, const std::string& text) {
    Bytes payload{static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 0x11};
    payload.insert(payload.end(), text.begin(), text.end());
    return v2::DataFrame::makeData(src, dst, 0, payload).serialize();
}

void test_session_handles_only_its_peers_frames() {
    std::printf("\n[A1: a session handles only its peer's frames]\n");
    for (const char* sender : {"N3XYZ", "W1ABC"}) {
        const bool peer = std::string(sender) == "W1ABC";
        // DISCONNECT addressed to K2DEF.
        {
            Connection b;
            ConnectionAdaptiveTestAccess::makeConnectedOFDMPeer(b, CodeRate::R1_2, Modulation::QPSK);
            b.onFrameReceived(v2::ControlFrame::makeDisconnect(sender, "K2DEF").serialize());
            if (peer) {
                CHECK(b.isDisconnectTeardownActive(), "control: the peer's DISCONNECT closes the session");
            } else {
                CHECK(!b.isDisconnectTeardownActive() && b.getState() == ConnectionState::CONNECTED,
                      "a third station's DISCONNECT must not close the session");
            }
        }
        // A one-frame text message addressed to K2DEF, classic path and burst path.
        for (const bool burst : {false, true}) {
            Connection b;
            ConnectionAdaptiveTestAccess::makeConnectedOFDMPeer(b, CodeRate::R1_2, Modulation::QPSK);
            std::vector<std::string> delivered;
            b.setMessageReceivedCallback([&](const std::string& t) { delivered.push_back(t); });
            const Bytes frame = messageObjectFrame(sender, "K2DEF", "not yours");
            if (burst) {
                b.onBurstGroupReceived(1, {frame}, true, 1.0f, 0x0001, 1, true);
            } else {
                b.onFrameReceived(frame, true);
            }
            if (peer) {
                CHECK(delivered.size() == 1, "control: the peer's message is delivered");
            } else {
                CHECK(delivered.empty(), "a third station's DATA must not reach the session's window");
            }
        }
    }
}

// A4: what measures this station's link. An SNR reading or a liveness reset comes only from a frame
// of the link: a compact frame (its CRC is seeded by the session pair), or a v2 frame addressed to
// this station that the session's sender filter keeps (A1). A stranger's frames, heard while a
// session is up or not, must neither enter the connect SNR pool nor keep a dead link alive.
void test_only_our_link_measures_it() {
    std::printf("\n[A4: only our link's frames measure it]\n");
    const Bytes compact{0x12, 0x34, 0x56, 0x78};  // no v2 magic: a compact session frame
    const auto ctrl = [](const char* src, const char* dst) {
        return v2::ControlFrame::makeAck(src, dst, 1).serialize();
    };
    {
        Connection idle;
        idle.setLocalCallsign("K2DEF");
        CHECK(idle.rxFrameMeasuresOurLink(ctrl("N3XYZ", "K2DEF")), "idle: a caller's frame to us measures the link to it");
        CHECK(!idle.rxFrameMeasuresOurLink(ctrl("N3XYZ", "W1ABC")), "idle: another QSO's frame does not");
    }
    Connection b;
    ConnectionAdaptiveTestAccess::makeConnectedOFDMPeer(b, CodeRate::R1_2, Modulation::QPSK);
    CHECK(b.rxFrameMeasuresOurLink(ctrl("W1ABC", "K2DEF")), "session: the peer's frame to us does");
    CHECK(b.rxFrameMeasuresOurLink(compact), "session: a compact frame does");
    CHECK(!b.rxFrameMeasuresOurLink(ctrl("N3XYZ", "K2DEF")), "session: a third station's frame to us does not");
    CHECK(!b.rxFrameMeasuresOurLink(ctrl("W1ABC", "N3XYZ")), "session: the peer's frame to someone else does not");

    // Liveness: a stranger's frames do not reset the silence that ends a dead link.
    auto& silent = ConnectionAdaptiveTestAccess::msSincePeerHeard(b);
    silent = 50000;
    b.onFrameReceived(ctrl("N3XYZ", "K2DEF"));
    CHECK(silent == 50000, "a third station's frame must not reset the peer's silence");
    b.onFrameReceived(ctrl("N3XYZ", "W1ABC"));
    CHECK(silent == 50000, "a frame for another station must not reset the peer's silence");
    b.onBurstGroupReceived(2, {messageObjectFrame("N3XYZ", "K2DEF", "x")}, true, 1.0f, 0x0001, 1, true);
    CHECK(silent == 50000, "a burst of a third station's frames must not reset the peer's silence");
    b.onFrameReceived(ctrl("W1ABC", "K2DEF"));
    CHECK(silent == 0, "control: the peer's frame resets it");
}

void test_stop_tx_between_bursts_never_stitches_objects() {
    Connection a, b;
    ConnectionAdaptiveTestAccess::makeConnectedOFDM(a, CodeRate::R1_2, 15.0f, 0.4f, Modulation::QPSK);
    ConnectionAdaptiveTestAccess::makeConnectedOFDMPeer(b, CodeRate::R1_2, Modulation::QPSK);
    std::vector<Bytes> to_b, to_a;
    std::vector<ultra::waveform::tone_burst_ack::ToneBurstAckPayload> acks_to_a;
    a.setTransmitCallback([&](const Bytes& f) { to_b.push_back(f); });
    a.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
        for (const auto& f : frames) to_b.push_back(f);
    });
    b.setTransmitCallback([&](const Bytes& f) { to_a.push_back(f); });
    b.setTransmitBurstCallback([&](const std::vector<Bytes>& frames, uint16_t, uint8_t) {
        for (const auto& f : frames) to_a.push_back(f);
    });
    b.setTransmitToneBurstAckCallback(
        [&](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& p, bool) { acks_to_a.push_back(p); });
    std::vector<std::string> got;
    b.setMessageReceivedCallback([&](const std::string& t) { got.push_back(t); });
    auto pump = [&]() {
        while (!to_b.empty() || !to_a.empty() || !acks_to_a.empty()) {
            auto fb = std::move(to_b); to_b.clear();
            for (const auto& f : fb) b.onFrameReceived(f);
            auto fa = std::move(to_a); to_a.clear();
            for (const auto& f : fa) a.onFrameReceived(f);
            auto ka = std::move(acks_to_a); acks_to_a.clear();
            for (const auto& k : ka) {
                ultra::waveform::tone_burst_ack::ToneBurstAckDetection d;
                d.payload = k;
                d.noise_ratio = 10.0f;
                d.correlation_peak = 1.0f;
                (void)a.onToneBurstAck(d);
            }
        }
    };
    std::string first;  // incompressible: a text message is compressed before it is cut
    uint32_t lcg = 12345u;
    for (int i = 0; i < 9000; ++i) {
        lcg = lcg * 1664525u + 1013904223u;
        first.push_back(static_cast<char>('!' + (lcg >> 24) % 90));
    }
    CHECK(a.sendMessage(first), "the first message is accepted");
    for (int ms = 0; ms < 10000 && to_b.empty(); ms += 100) {
        a.tick(100);
        b.tick(100);
    }
    CHECK(!to_b.empty(), "fixture: the object's first burst is on the air");
    // The refill after its ACK is held (as by a control exchange's turn guard): the object's later
    // fragments wait, nothing is in flight once the ACK lands.
    ConnectionAdaptiveTestAccess::armTurnGuard(a, 30000);
    pump();
    const size_t sent_fragments = ConnectionAdaptiveTestAccess::nextFragmentIdx(a);
    std::cout << "Stop TX fixture: " << sent_fragments << " of "
              << ConnectionAdaptiveTestAccess::pendingFragments(a) << " fragments sent, "
              << ConnectionAdaptiveTestAccess::arqInFlightBytes(a) << " bytes in flight, receiver "
              << got.size() << " message(s)\n";
    CHECK(ConnectionAdaptiveTestAccess::arqInFlightBytes(a) == 0 && sent_fragments > 0 &&
              sent_fragments < ConnectionAdaptiveTestAccess::pendingFragments(a),
          "fixture: the first burst acknowledged, the object's later fragments not yet sent");
    a.abortTxNow();  // the operator's Stop TX
    const std::string second = "second message";
    CHECK(a.sendMessage(second), "the second message is accepted");
    for (int ms = 0; ms < 120000 && got.empty(); ms += 100) {
        pump();
        a.tick(100);
        b.tick(100);
    }
    pump();
    std::cout << "Stop TX between bursts: " << sent_fragments << " fragment(s) of the first object delivered "
              << "before the stop; the receiver delivered " << got.size() << " message(s)";
    if (!got.empty()) std::cout << ", the first " << got.front().size() << " bytes";
    std::cout << "\n";
    CHECK(got.size() == 1 && got.front() == second,
          "after Stop TX the next message is delivered alone, never appended to the stopped object");
}

int main() {
    if (std::getenv("TEST_LOG")) ultra::setLogLevel(ultra::LogLevel::INFO);
    // Production defaults on purpose (see the header).
    test_waveform_follow_sender_crossings_switch_modem_first();
    test_ofdm_probe_does_not_punish_mcdpsk_rung();
    test_last_disconnect_retry_rides_robust_waveform();
    test_turn_request_retry_rides_robust_waveform_only_into_silence();
    test_turn_request_learns_the_faster_waveform();
    test_turn_request_retry_intervals();
    test_light_turn_request_retry_priced_on_its_exchange();
    test_control_reply_rides_the_arrival_waveform();
    test_message_survives_receiver_commanded_crossings();
    test_message_survives_commanded_mode_changes();
    test_two_station_message_survives_mid_object_rate_change();
    test_two_station_message_survives_mid_object_crossing();
    test_stop_tx_between_bursts_never_stitches_objects();
    test_injected_clock_drives_burst_end_model();
    test_session_handles_only_its_peers_frames();
    test_only_our_link_measures_it();
    test_up_crossing_frames_fit_the_ofdm_frame();
    test_robust_control_targets_the_peer_mcdpsk_decoder();
    test_mcdpsk_turn_request_step_down_rederives_the_window();
    test_mcdpsk_close_retries_step_down();
    test_forced_mcdpsk_profile_holds_its_rung();
    test_waveform_follow_receiver_empty_floor_commands_down();
    test_waveform_follow_down_crossing_forgets_stale_evidence();
    test_waveform_follow_mid_burst_acks_are_no_verdict();
    test_waveform_follow_empty_groups_follow_the_economics();
    test_waveform_follow_sender_waits_out_a_fade();
    test_waveform_follow_sender_silence_ends_when_the_peer_is_heard();
    test_dual_listen_up_crossing_needs_a_reading_from_the_burst();
    test_stuck_frame_escape_counts_heard_misses();
    test_dual_listen_receiver_commands_up_and_follows_the_peer();
    test_dual_listen_receiver_commands_down_and_follows_the_peer();
    test_dual_listen_missed_up_crossing_backs_off();
    test_waveform_follow_crossing_supersedes_mode_change();
    test_waveform_follow_return_reads_the_latest_burst();
    test_waveform_follow_return_reads_a_one_frame_burst();
    test_waveform_follow_return_reads_the_burst_physical_evidence();
    test_waveform_follow_spell_keeps_the_measured_channel_class();
    test_waveform_follow_spell_class_is_pooled_over_the_ofdm_spell();
    test_waveform_follow_fallback_spell_starts_with_single_frames();
    test_waveform_follow_crossing_ack_copy_is_not_a_candidate();
    test_mcdpsk_one_frame_resend_ends_its_turn();
    test_ofdm_single_frame_ends_its_turn();
    test_receiver_follows_the_peer_to_the_fallback_geometry();
    test_first_ofdm_group_climbs_one_rung();
    test_escape_needs_the_peer_heard();
    test_startup_probe_launch_copy_is_not_a_candidate();
    test_mcdpsk_up_step_probes_small();
    test_tail_demote_commits_by_descriptor();
    test_binary_fragments_fit_the_v2_frame();

    if (tests_failed != 0) {
        std::cout << "WaveformFollow: " << tests_failed << "/" << tests_run << " failed\n";
        return 1;
    }
    std::cout << "WaveformFollow: " << tests_run << "/" << tests_run << " passed\n";
    return 0;
}
