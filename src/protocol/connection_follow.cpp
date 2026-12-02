// Connection - MC-DPSK rung changes and waveform follow (crossings, dual-listen)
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

// ─────────────── MC-DPSK rate change (connection_policy::McDpskRateController) ───────────────

bool Connection::applyMcDpskTxModulation(Modulation mod, const char* reason) {
    if (negotiated_mode_ != WaveformMode::MC_DPSK || state_ != ConnectionState::CONNECTED ||
        mod == data_modulation_ || connection_policy::mcDpskRungIndexFor(mod) < 0) {
        return false;
    }
    LOG_MODEM(INFO, "Connection: MC-DPSK RATE tx: %s -> %s (%s)",
              modulationToString(data_modulation_), modulationToString(mod), reason);
    // Constellation only. The code rate and codewords per frame are shared by every MC-DPSK
    // rung, so the ARQ geometry is unchanged and frames already cut resend as they are (their
    // codeword count rides in each frame's header); configureArqForCurrentDataMode only
    // re-derives the window and timeouts from the new frame airtime.
    const int from_rung = connection_policy::mcDpskRungIndexFor(data_modulation_);
    const int to_rung = connection_policy::mcDpskRungIndexFor(mod);
    mcdpsk_probe_cap_active_ = false;
    if (to_rung > from_rung) {
        const auto lo = connection_policy::mcDpskFrameTiming(
            data_modulation_, config_.mc_dpsk_num_carriers, config_.mc_dpsk_samples_per_symbol,
            data_frame_cw_count_);
        const auto hi = connection_policy::mcDpskFrameTiming(
            mod, config_.mc_dpsk_num_carriers, config_.mc_dpsk_samples_per_symbol,
            data_frame_cw_count_);
        const size_t w_lo = connection_policy::mcDpskWindowSizeForTiming(lo);
        const size_t w_probe = connection_policy::mcDpskProbeBurstFrames(lo, hi);
        if (w_probe < connection_policy::mcDpskWindowSizeForTiming(hi)) {
            mcdpsk_probe_cap_active_ = true;
            mcdpsk_probe_cap_frames_ = std::min(w_probe, w_lo);
            mcdpsk_probe_command_group_seq_ = mcdpsk_last_command_group_seq_;
            LOG_MODEM(INFO, "Connection: MC-DPSK RATE tx: probing %s with %zu-frame bursts until "
                      "confirmed", modulationToString(mod), mcdpsk_probe_cap_frames_);
        }
    }
    data_modulation_ = mod;
    configureArqForCurrentDataMode();
    notifyDataModeChanged(measured_snr_db_, wireFadingIndex(), /*snr_is_wire=*/false);
    return true;
}

size_t Connection::mcDpskTxInFlightCap() const {
    if (followFallbackSmallWindowActive()) {
        return 1;
    }
    return mcdpsk_probe_cap_active_ ? mcdpsk_probe_cap_frames_ : 0;
}

void Connection::maybeFallBackMcDpskRungOnTimeout(uint32_t elapsed_ms) {
    if (negotiated_mode_ != WaveformMode::MC_DPSK || state_ != ConnectionState::CONNECTED) {
        return;
    }
    const int rung = connection_policy::mcDpskRungIndexFor(data_modulation_);
    if (rung <= 0 || !arq_.timeoutRetransmitDue(elapsed_ms)) {
        return;
    }
    // Nothing came back for the burst, so no receiver command can either: the resend goes one
    // rung down (the receiver's first-frame retry decodes either constellation). An older copy of
    // the ACK that would have carried the previous command must not lift it back.
    // Into 16-FSK only on the second silent timeout in a row: one fade takes about one
    // burst, and the step costs two or more clean 16-FSK bursts to climb back. A channel that
    // needs 16-FSK times out again.
    if (connection_policy::kMcDpskRungModulations[rung - 1] == Modulation::MFSK16 &&
        ++mcdpsk_silent_timeouts_above_mfsk_ < 2) {
        LOG_MODEM(INFO, "Connection: MC-DPSK RATE tx: retransmit timeout at %s, no ACK - holding "
                  "(16-FSK on the next one)", modulationToString(data_modulation_));
        return;
    }
    mcdpsk_silent_timeouts_above_mfsk_ = 0;
    if (applyMcDpskTxModulation(connection_policy::kMcDpskRungModulations[rung - 1],
                                "retransmit timeout, no ACK") &&
        mcdpsk_last_command_group_seq_ >= 0) {
        mcdpsk_last_command_group_seq_ = (mcdpsk_last_command_group_seq_ + 1) & 0x3F;
    }
}

uint8_t Connection::mcDpskRungCommandForAck(uint32_t sack_bitmap) {
    // A burst verdict comes from the ACK that closes the physical turn (clean when no hole is
    // left) or from an ACK that reports a hole (a frame of the window is missing). The other ACKs
    // a burst raises - re-ACKs of duplicates, out-of-order SACKs - are ARQ bookkeeping in the
    // middle of a burst and carry no verdict. Scored as losses, they reset both burst controllers
    // after every fade: the fade eats the ACKs, the sender resends its window whole, and each
    // duplicate's re-ACK would be a "loss" although the frames decoded fine, delaying the
    // up-crossing by a whole MC-DPSK cycle.
    const bool closes_turn = tone_ack_group_complete_context_;
    const bool reports_hole = sack_bitmap != 0;
    if (rx_mcdpsk_frames_since_command_ > 0 && (closes_turn || reports_hole)) {
        const int rung = connection_policy::mcDpskRungIndexFor(rx_mcdpsk_last_modulation_);
        // Clean: the synchronous end-of-turn ACK (the burst's last frame decoded) with no hole.
        const bool clean = closes_turn && !reports_hole;
        // -1: no margin test ran (v2 frames): the up-step falls back to the clean run alone.
        const bool upper_margin = rx_mcdpsk_margin_ != 0;
        // A loss steps into 16-FSK only when this spell's readings name it (the connect pick on
        // them): otherwise the channel carries the middle rung and the loss was a fade.
        const int dbpsk_rung = connection_policy::mcDpskRungIndexFor(Modulation::MFSK16_FAST);
        const bool readings_name_mfsk =
            sessionLadderPick().rung.modulation == Modulation::MFSK16;
        const int lowest_allowed = readings_name_mfsk ? 0 : dbpsk_rung;
        const bool changed =
            mcdpsk_rate_ctl_.observe(rung, clean, upper_margin, lowest_allowed);
        rx_mcdpsk_frames_since_command_ = 0;
        rx_mcdpsk_margin_ = -1;
        LOG_MODEM(INFO,
                  "Connection: MC-DPSK RATE rx: burst at %s %s%s -> command %s%s "
                  "(probe after %d clean bursts)",
                  modulationToString(rx_mcdpsk_last_modulation_), clean ? "clean" : "loss",
                  upper_margin ? "" : " (no margin for the next rung)",
                  modulationToString(
                      connection_policy::kMcDpskRungModulations[mcdpsk_rate_ctl_.command()]),
                  changed ? " (changed)" : "", mcdpsk_rate_ctl_.probeAfterCleanBursts());
        // Waveform follow: the same burst may say the channel now carries OFDM.
        const uint8_t up = upCrossingWordForAck(clean);
        // The peer's next burst starts after this ACK: its readings are the ones younger than
        // this verdict (mcDpskBurstSpanMs).
        ms_since_rx_burst_verdict_ = 0;
        if (up != 0) {
            return up;
        }
    } else if (rx_command_.pending() || rx_command_.upCommanded()) {
        // A repeat of the ACK that carries an up-crossing: the same command, or a sender that
        // crossed on the first copy would read the constellation word as a command back down.
        return rx_command_.word();
    }
    return connection_policy::encodeMcDpskRungCommand(mcdpsk_rate_ctl_.command());
}

void Connection::noteRxMcDpskFrameLost(int modulation) {
    if (negotiated_mode_ != WaveformMode::MC_DPSK || state_ != ConnectionState::CONNECTED) {
        return;
    }
    const int rung = (modulation >= 0)
        ? connection_policy::mcDpskRungIndexFor(static_cast<Modulation>(modulation))
        : -1;
    if (rung < 0 && rx_command_.upCommanded()) {
        // BUG-OFDM-PROBE-PUNISHES-MCDPSK-RUNG: this end commanded OFDM, so the chirp-anchored burst
        // its MC-DPSK decoder could not attribute to any rung is the peer's OFDM burst (the
        // dual-listen OFDM decoder locked the same chirp). It says nothing about the MC-DPSK rungs.
        // Counted, every failed up-crossing probe would also drop the rung and double the next rung
        // probe's wait, so a session could sit on 16-FSK-F for minutes and never land the DQPSK
        // probe.
        LOG_MODEM(INFO, "Connection: MC-DPSK RATE rx: unattributed frame while OFDM is commanded - "
                        "the peer's OFDM burst, no rung evidence");
        return;
    }
    // The same floor as a burst verdict (mcDpskRungCommandForAck): into 16-FSK only when this
    // spell's readings name it.
    const bool readings_name_mfsk = sessionLadderPick().rung.modulation == Modulation::MFSK16;
    const int lowest_allowed =
        readings_name_mfsk ? 0 : connection_policy::mcDpskRungIndexFor(Modulation::MFSK16_FAST);
    const bool changed = mcdpsk_rate_ctl_.observe(rung, /*clean=*/false, true, lowest_allowed);
    LOG_MODEM(INFO, "Connection: MC-DPSK RATE rx: frame lost at %s -> command %s%s "
              "(probe after %d clean bursts)",
              rung >= 0 ? modulationToString(static_cast<Modulation>(modulation)) : "unknown",
              modulationToString(
                  connection_policy::kMcDpskRungModulations[mcdpsk_rate_ctl_.command()]),
              changed ? " (changed)" : "", mcdpsk_rate_ctl_.probeAfterCleanBursts());
}

void Connection::maybeObeyMcDpskRungCommand(uint8_t command_word, uint8_t group_seq) {
    if (connection_policy::decodeOfdmRungCommand(command_word) != kRungIdxNone) {
        // An up-crossing: older ACKs (by group_seq) cannot carry it back.
        if (mcdpsk_last_command_group_seq_ >= 0 &&
            ((static_cast<int>(group_seq) - mcdpsk_last_command_group_seq_) & 0x3F) >= 32) {
            return;
        }
        mcdpsk_last_command_group_seq_ = group_seq;
        maybeObeyCrossingCommand(command_word, "receiver command");
        return;
    }
    const int rung = connection_policy::decodeMcDpskRungCommand(command_word);
    if (rung < 0) {
        return;  // no command (an older peer, or an ACK with nothing to say)
    }
    mcdpsk_silent_timeouts_above_mfsk_ = 0;  // an ACK came back
    // A late copy of an older ACK must not undo a newer command: accept group_seq values at or
    // after the last applied one (6-bit sequence, half-space comparison).
    if (mcdpsk_last_command_group_seq_ >= 0 &&
        ((static_cast<int>(group_seq) - mcdpsk_last_command_group_seq_) & 0x3F) >= 32) {
        return;
    }
    mcdpsk_last_command_group_seq_ = group_seq;
    if (mcdpsk_probe_cap_active_ &&
        connection_policy::kMcDpskRungModulations[rung] == data_modulation_ &&
        static_cast<int>(group_seq) != mcdpsk_probe_command_group_seq_) {
        // The probe burst's own ACK keeps the rung: it holds, carry the full window.
        mcdpsk_probe_cap_active_ = false;
        arq_.setTxInFlightCap(mcDpskTxInFlightCap());
        LOG_MODEM(INFO, "Connection: MC-DPSK RATE tx: %s confirmed -> full window",
                  modulationToString(data_modulation_));
    }
    applyMcDpskTxModulation(connection_policy::kMcDpskRungModulations[rung], "receiver command");
}

// ─────────────── Waveform follow (ULTRA_WAVEFORM_FOLLOW) ───────────────
// One session crosses between MC-DPSK and wideband OFDM as the channel changes, the way the
// MC-DPSK constellation changes: the receiver decides (it measures the forward channel) and puts
// the target rung in its tone ACK, then switches itself; the sender switches when it reads the
// command. No exchange, no extra airtime. A crossing that does not take is caught by probation:
// see the state block in connection.hpp. docs/WAVEFORM_FOLLOW_DESIGN_2026_11_11.md.

bool Connection::waveformFollowActive() const {
    const uint8_t mc = connection_policy::modeToCapabilityBit(WaveformMode::MC_DPSK);
    const uint8_t ofdm = connection_policy::modeToCapabilityBit(WaveformMode::OFDM_CHIRP);
    const char* lock = std::getenv("ULTRA_LOCK_RATE");
    // The crossing commands are the receiver authority's rung word.
    return waveform_follow_enabled_ && waveform_follow_allowed_ &&
           state_ == ConnectionState::CONNECTED && !disconnect_teardown_active_ &&
           (negotiated_mode_ == WaveformMode::MC_DPSK ||
            negotiated_mode_ == WaveformMode::OFDM_CHIRP) &&
           // This end's own capabilities only: the initiator never learns the responder's (they
           // are not in CONNECT_ACK), and a peer that cannot follow does not obey - the probation
           // then returns the end that commanded.
           (config_.mode_capabilities & mc) != 0 && (config_.mode_capabilities & ofdm) != 0 &&
           !environmentForcesDataProfile() && !(lock != nullptr && std::atoi(lock) != 0);
}

Connection::SessionPick Connection::sessionLadderPick() const {
    // The connect-time chain (handleConnect) on the readings of the burst this ACK closes: the
    // question is what the channel carries NOW. The whole spell's pool would keep a dip's own
    // readings and drag the fresh ones down, so every return from a fade would land below the
    // pre-fade rung. The
    // one-burst gate and its backoff guard against a burst caught at a fade crest.
    const uint64_t burst_ms = mcDpskBurstSpanMs();
    const float snr_db = rateSelectionSnrDb(burst_ms);
    // The class: the burst's own fading when its frames measured one; MC-DPSK frames measure none,
    // so a fallback spell reads the class its OFDM spell measured, pooled at the down-crossing
    // (follow_spell_fading_, shrunk by ITS cluster count) - the session scalar only without one.
    float entry_fading_raw = rateSelectionFadingIndex(burst_ms);
    int fading_clusters = connect_snr_pool_.effectiveCount(connectSnrPoolTcMs(),
                                                          /*handshake_only=*/true, burst_ms);
    if (!std::isfinite(connect_snr_pool_.clusteredFadingIndex(
            connectSnrPoolTcMs(), /*handshake_only=*/true, burst_ms)) &&
        std::isfinite(follow_spell_fading_)) {
        entry_fading_raw = follow_spell_fading_;
        fading_clusters = follow_spell_fading_clusters_;
    }
    const float entry_fading =
        connection_policy::entryClassificationFadingIndex(entry_fading_raw, fading_clusters);
    const bool data_aided = rateSelectionSnrDataAided(burst_ms);
    // The physical evidence of the same frames: the decoder's ring spans the whole spell, so after
    // a dip it would hold the dip and cap every returned burst, keeping bursts that read 10-15 dB
    // on MC-DPSK.
    SessionPick pick;
    pick.physical_db = connect_snr_pool_.physicalMeanDb(/*handshake_only=*/true, burst_ms,
                                                        pick.physical_n);
    pick.reading_db = snr_db;
    // With no reading from this burst, rateSelectionSnrDb returns the session's scalar, which a
    // down-crossing does not clear: it still holds the last OFDM reading from before the fade.
    pick.burst_reading =
        std::isfinite(connect_snr_pool_.clusteredDbMeanDb(connectSnrPoolTcMs(),
                                                          /*handshake_only=*/true, burst_ms));
    pick.selection_snr_db = connection_policy::connectSelectionSnrDb(
        snr_db, entry_fading, data_aided, pick.physical_n > 0 ? pick.physical_db : 0.0f,
        pick.physical_n);
    const float rate_fading = connection_policy::coherenceAdjustedFadingIndex(
        entry_fading, coherence_score_, coherence_valid_);
    // The OFDM judgment in a session was validated on the session's DBPSK DATA readings, which ride
    // above the control-frame scale (the scale of the PAPR offset's reference) by the data's
    // peak-control gain. A 16-FSK frame reports on the control scale (kMfskOverDbpskReadingDb), so
    // when this burst's readings are 16-FSK the OFDM judgment carries them to the data scale of the
    // rung they replace (16-FSK-F takes DBPSK's); the MC-DPSK rungs keep the control
    // scale their crossovers were set on. Without it a true AWGN 3-4 dB link stays on 16-FSK-F
    // until a DQPSK burst reads high enough.
    // The judgment is made against the FOLLOW's floors (ofdmFollowFloorShiftDb), validated on this
    // data scale; the entry floors were re-measured 2026-12-02 on the CONNECT's control scale. Judged
    // against those, the follow crossed at dial ~0 dB (GUI: 40m power line 0 dB 304 s against 177 s,
    // AWGN 2 dB 214 against 135); put on the control scale with them, it stopped crossing at AWGN 3 dB
    // (212 s against 104). One scale for both needs the follow's crossover measured on it.
    const float mfsk_to_data_db = isMfskModulation(rx_mcdpsk_last_modulation_)
                                      ? peak_control::mcDpskDbpskDataOverControlReadingDb()
                                      : 0.0f;
    const float papr_offset_db = txPaprOffsetDb() - mfsk_to_data_db;
    pick.rate_fading = rate_fading;
    pick.papr_offset_db = papr_offset_db;
    pick.rung = connection_policy::selectLadderRungPaprCorrected(
        pick.selection_snr_db, rate_fading, papr_offset_db,
        ofdmFollowFloorShiftDb(rate_fading));
    pick.mod = pick.rung.modulation;
    pick.rate = pick.rung.code_rate;
    if (pick.rung.waveform == WaveformMode::OFDM_CHIRP) {
        const float ofdm_snr_db = pick.selection_snr_db - papr_offset_db;
        recommendDataMode(ofdm_snr_db, WaveformMode::OFDM_CHIRP, pick.mod, pick.rate, rate_fading);
        pick.rate = capInitialOFDMRate(ofdm_snr_db, rate_fading, pick.rate, pick.mod);
    }
    return pick;
}

bool Connection::dualListenActive() const {
    return waveform_follow_dual_listen_ && waveformFollowActive();
}

void Connection::noteRxWaveform(WaveformMode mode) {
    if (!dualListenActive() || mode == negotiated_mode_) {
        return;
    }
    if ((mode != WaveformMode::MC_DPSK && mode != WaveformMode::OFDM_CHIRP) ||
        (negotiated_mode_ != WaveformMode::MC_DPSK && negotiated_mode_ != WaveformMode::OFDM_CHIRP)) {
        return;
    }
    // The receiver side of the sender's crossing. OFDM: the rung this end commanded (the burst's
    // descriptor confirms it per group), else the floor. MC-DPSK: DBPSK, the down target.
    uint8_t word = 0;
    if (mode == WaveformMode::OFDM_CHIRP) {
        const uint8_t commanded = connection_policy::decodeOfdmRungCommand(rx_command_.word());
        word = (rx_command_.upCommanded() && commanded != kRungIdxNone) ? rx_command_.word()
                                                                     : kRungIdxQpskR14;
    } else {
        word = connection_policy::encodeMcDpskRungCommand(0);
    }
    const WaveformMode from = negotiated_mode_;
    const bool had_up_command = rx_command_.upCommanded();
    rx_command_.reset();
    if (!applyWaveformCrossing(word, "dual-listen: the peer is on it")) {
        return;
    }
    if (mode == WaveformMode::OFDM_CHIRP) {
        // Held once OFDM delivers UpCrossingGate::kHeldGroups groups (noteRxOfdmGroupForFollow).
        up_crossing_held_groups_ = had_up_command ? 0 : -1;
    } else if (from == WaveformMode::OFDM_CHIRP && up_crossing_held_groups_ >= 0) {
        // Back to MC-DPSK before the up-crossing held: it failed, the next one waits longer.
        up_crossing_gate_.crossingFailed();
        up_crossing_held_groups_ = -1;
    }
}

// The span of one MC-DPSK burst at the session's geometry (its window of frames) and a decode/ACK
// margin: the readings a burst's closing ACK can speak for.
uint64_t Connection::mcDpskBurstSpanMs() const {
    const auto timing = connection_policy::mcDpskFrameTiming(
        data_modulation_, config_.mc_dpsk_num_carriers, config_.mc_dpsk_samples_per_symbol,
        data_frame_cw_count_);
    const size_t window = std::max<size_t>(1, arq_.getWindowSize());
    const uint64_t window_span = static_cast<uint64_t>(window) * timing.data_ms + timing.ack_ms +
                                 connection_policy::mcDpskPartialSackHoldMs(timing);
    // Half-duplex: the burst this ACK closes started after this end's previous burst verdict
    // (its ACK), whatever the burst's length - one frame in a young fallback spell. A reading at
    // or before that ACK belongs to an earlier burst; none of the peer's frames decodes within our
    // own ACK's airtime, so readings younger than (verdict age - ACK airtime) are this burst's.
    if (ms_since_rx_burst_verdict_ != UINT64_MAX && ms_since_rx_burst_verdict_ > timing.ack_ms) {
        return std::min(window_span, ms_since_rx_burst_verdict_ - timing.ack_ms);
    }
    return window_span;
}

bool Connection::applyWaveformCrossing(uint8_t session_word, const char* reason) {
    if (!waveformFollowActive()) {
        return false;
    }
    struct CrossingScope {
        bool& flag;
        explicit CrossingScope(bool& f) : flag(f) { flag = true; }
        ~CrossingScope() { flag = false; }
    } crossing_scope(in_waveform_crossing_);
    const double ofdm_delivered_bytes_per_s = followOfdmBytesPerSecond();
    const int mc_rung = connection_policy::decodeMcDpskRungCommand(session_word);
    const uint8_t ofdm_rung = connection_policy::decodeOfdmRungCommand(session_word);
    const WaveformMode from = negotiated_mode_;
    const Modulation from_mod = data_modulation_;
    const CodeRate from_rate = data_code_rate_;
    WaveformMode target = from;
    Modulation mod = from_mod;
    CodeRate rate = from_rate;
    int cw = 0;
    LadderRungId rung_id = LadderRungId::UNKNOWN;
    // An MC-DPSK session not at the down-target geometry re-profiles to it when its peer is seen
    // there (noteRxMcDpskGeometry): the receiver side of a fallback it never saw start.
    const bool mc_to_fallback_geometry =
        from == WaveformMode::MC_DPSK && mc_rung >= 0 &&
        data_frame_cw_count_ !=
            connection_policy::ladderRungForId(LadderRungId::ROBUST_MID).cw_count;
    if ((from == WaveformMode::OFDM_CHIRP || mc_to_fallback_geometry) && mc_rung >= 0) {
        // Down: the standard DBPSK geometry (8 carriers, 1024 samples/symbol, 3 codewords); the
        // in-session constellation change lifts it to DQPSK when the channel allows.
        const auto rung = connection_policy::ladderRungForId(LadderRungId::ROBUST_MID);
        target = WaveformMode::MC_DPSK;
        mod = rung.modulation;
        rate = rung.code_rate;
        cw = rung.cw_count;
        rung_id = rung.id;
    } else if (from == WaveformMode::MC_DPSK && ofdm_rung != kRungIdxNone) {
        const CoherentPick pick = coherentRungFromIndex(ofdm_rung);
        target = WaveformMode::OFDM_CHIRP;
        mod = pick.mod;
        rate = pick.rate;
        rung_id = LadderRungId::OFDM_CHIRP;
        cw = (config_.forced_cw_count != 0)
                 ? v2::sanitizeFixedFrameCodewords(config_.forced_cw_count)
                 : connection_policy::recommendCWCountForChannel(
                       mod, rate, WaveformMode::OFDM_CHIRP,
                       connection_policy::coherenceAdjustedFadingIndex(
                           fading_index_, coherence_score_, coherence_valid_),
                       decisionSnrDb());
    } else {
        return false;
    }
    rx_follow_crater_streak_ = 0;
    rx_follow_silence_ms_ = 0;
    resetFollowOfdmSpell();
    if (mode_change_pending_) {
        // A MODE_CHANGE describes a data mode of the waveform being left: the crossing supersedes
        // it. Kept, its next retry would go out on the new waveform, the peer acknowledge it and
        // this end commit it - back on OFDM while the modem stays on MC-DPSK. Its suspended timeout
        // intents are released as when a MODE_CHANGE is given up; the crossing re-cuts the window.
        LOG_MODEM(INFO,
                  "Connection: WAVEFORM FOLLOW: the crossing supersedes the pending MODE_CHANGE "
                  "to %s %s",
                  modulationToString(pending_modulation_), codeRateToString(pending_code_rate_));
        mode_change_pending_ = false;
        mode_change_timeout_ms_ = 0;
        mode_change_retry_count_ = 0;
        pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
        arq_.resumeDeferredTimeoutRetransmits(/*timeout_ms=*/1);
    }
    LOG_MODEM(INFO, "Connection: WAVEFORM FOLLOW %s %s -> %s %s %s cw=%d (%s)",
              waveformModeToString(from), modulationToString(from_mod),
              waveformModeToString(target), modulationToString(mod), codeRateToString(rate), cw,
              reason);
    // A crossing is a fresh start for the target waveform's controllers (as at connect) and a
    // geometry change for the ARQ: unacked frames are re-cut at the new capacity under a new
    // move-epoch (applyDataMode), the peer's receive window follows the epoch.
    if (target == WaveformMode::OFDM_CHIRP) {
        follow_fallback_spell_ = false;
        follow_spell_fading_ = NAN;  // the OFDM spell measures its own
        follow_spell_fading_clusters_ = 0;
        resetAdaptiveDecisionState();
        resetOfdmLadderState();
    } else {
        // A fallback spell: one-frame bursts while a return is likely (the burst length is the
        // return latency), the full window once the drop has lasted (followFallbackSmallWindowMs).
        {
            const auto fb_rung = connection_policy::ladderRungForId(LadderRungId::ROBUST_MID);
            const auto fb_timing = connection_policy::mcDpskFrameTiming(
                fb_rung.modulation, config_.mc_dpsk_num_carriers,
                config_.mc_dpsk_samples_per_symbol, fb_rung.cw_count);
            const size_t payload =
                mcdpsk_frame::payloadCapacity(fb_rung.cw_count, fb_rung.code_rate);
            // Bounded by the operator's patience, like the down-crossing's own ski rental: the
            // single-frame bet is on a fade that returns, and fades deep enough to take OFDM out
            // last seconds, QSB troughs tens of seconds; a drop that has outlived a minute is a band
            // that changed. Unbounded, T* runs 5-25 min, and a link that stays at MC-DPSK level
            // carries ~70 % of the full window's rate for all of it (BUG-FOLLOW-SPELL-WINDOW-UNBOUNDED).
            follow_fallback_small_window_ms_ = std::min<uint64_t>(
                connection_policy::followFallbackSmallWindowMs(
                    ofdm_delivered_bytes_per_s, fb_timing.data_ms, fb_timing.ack_ms,
                    connection_policy::mcDpskWindowSizeForTiming(fb_timing), payload,
                    2 * static_cast<uint32_t>(connection_policy::kDefaultTxLeadInMs +
                                              connection_policy::kDefaultTxTailMs)),
                connection_policy::kFollowPatienceMs);
            follow_fallback_spell_ = follow_fallback_small_window_ms_ > 0;
            follow_fallback_age_ms_ = 0;
            ms_since_rx_burst_verdict_ = UINT64_MAX;  // no verdict in this spell yet
        }
        // Down: what the session measured describes the channel that just collapsed. The way
        // back up is decided on what this MC-DPSK spell measures (BUG-FOLLOW-STALE-EVIDENCE): the
        // pool's 20 dB handshake reading and a physical cap still made of pre-fade frames lifted a
        // fade read at -5..+1 dB to a 9.5-13 dB selection and crossed up into it. With no fresh
        // physical measurement the reading stands unboosted (boundByPhysicalEvidenceDb). The
        // modem resets the decoder's physical ring with the crossing (crossConnectedWaveform).
        // The channel CLASS is the one thing the spell keeps (MC-DPSK frames measure no fading):
        // the fading the OFDM spell measured over the readings still in the pool, before it
        // clears - never the last frame's single value, which on ITU Good scatters 0.13-0.54
        // (BUG-FOLLOW-SPELL-CLASS-ONE-FRAME: a last reading of 0.21, shrunk by the entry
        // classification, read AWGN, and the way back up waited 586 s for a lucky reading).
        {
            const uint64_t tc = connectSnrPoolTcMs();
            follow_spell_fading_ =
                connect_snr_pool_.clusteredFadingIndex(tc, /*handshake_only=*/false, UINT64_MAX);
            follow_spell_fading_clusters_ =
                std::isfinite(follow_spell_fading_)
                    ? connect_snr_pool_.effectiveCount(tc, /*handshake_only=*/false, UINT64_MAX)
                    : 0;
        }
        connect_snr_pool_.clear();
        physical_channel_mean_db_ = 0.0f;
        physical_channel_spread_db_ = 0.0f;
        physical_channel_n_ = 0;
    }
    applyDataMode(mod, rate, cw, rung_id);
    if (target == WaveformMode::OFDM_CHIRP) {
        // This end's ACKs keep commanding the rung the crossing landed on until the ladder
        // measures otherwise.
        rx_authority_cmd_ = ofdm_rung;
    }
    // The modem switches waveform first, then takes the data mode (the callback order matters:
    // a queued OFDM reconfiguration must not outlive a switch to MC-DPSK).
    const bool mc_target = target == WaveformMode::MC_DPSK;
    if (on_waveform_crossing_) {
        on_waveform_crossing_(target, mod, rate, data_frame_cw_count_,
                              mc_target ? config_.mc_dpsk_num_carriers : 0,
                              mc_target ? config_.mc_dpsk_samples_per_symbol : 0);
    }
    notifyDataModeChanged(measured_snr_db_, wireFadingIndex(), /*snr_is_wire=*/false);
    if (arq_callback_defer_refill_) {
        deferred_file_refill_ = true;
    } else {
        runDeferredArqRefill();
    }
    return true;
}

void Connection::noteBurstWindowAnchor(uint8_t epoch, uint16_t base_low) {
    if (state_ != ConnectionState::CONNECTED || disconnect_teardown_active_) {
        return;
    }
    arq_.adoptPeerWindowAnchor(epoch, base_low);
}

uint16_t Connection::burstWindowAnchorWord() const {
    return descriptor_window_anchor::pack(arq_.txMoveEpoch(), arq_.getTxBaseSeq());
}

void Connection::noteRxMcDpskGeometry(int cw_count) {
    if (state_ != ConnectionState::CONNECTED || negotiated_mode_ != WaveformMode::MC_DPSK ||
        cw_count == data_frame_cw_count_) {
        return;
    }
    const auto fallback = connection_policy::ladderRungForId(LadderRungId::ROBUST_MID);
    if (cw_count != fallback.cw_count || !waveformFollowActive()) {
        LOG_MODEM(WARN,
                  "Connection: the peer's MC-DPSK frames are %d codewords (session %d) - not the "
                  "fallback geometry, the session's stays",
                  cw_count, data_frame_cw_count_);
        return;
    }
    // The peer fell back from OFDM (its burst went unacknowledged) to the follow's down target
    // while this end, which never decoded that burst, kept the session's geometry: an up-crossing
    // this end commanded has failed, so the next one waits longer (as when the peer is seen back
    // on MC-DPSK at the old geometry, upCrossingWordForAck).
    if (rx_command_.upCommanded()) {
        up_crossing_gate_.crossingFailed();
        rx_command_.clearUpCommanded();
    }
    rx_command_.clearPending();
    applyWaveformCrossing(connection_policy::encodeMcDpskRungCommand(0),
                          "the peer fell back to the MC-DPSK down-target geometry");
}

uint8_t Connection::upCrossingWordForAck(bool clean) {
    if (!waveformFollowActive() || negotiated_mode_ != WaveformMode::MC_DPSK) {
        return 0;
    }
    if (rx_command_.pending() && !dualListenActive()) {
        return rx_command_.word();  // a repeat of the ACK that carries the command
    }
    if (dualListenActive() && rx_command_.upCommanded() && clean) {
        // This end commanded OFDM and the peer's next burst is MC-DPSK again: it did not cross
        // (missed the command, or its OFDM burst failed and it fell back). The next run is longer.
        up_crossing_gate_.crossingFailed();
        rx_command_.clearUpCommanded();
    }
    const SessionPick pick = sessionLadderPick();
    // Only this burst's readings speak for the channel now. Without one the pick would run on the
    // session's pre-fade scalar: after following the peer down, the first MC-DPSK ACK would command
    // a high OFDM rung on a reading from before the fade, the crossing fails, and the real return
    // waits one MC-DPSK round longer.
    // And the reading must be physically bounded: a burst with no physical SNR (training-span power
    // over burst-time noise) has nothing to hold its usable reading under the channel (usable <=
    // channel). GUI, ITU Good 2-minute 0 dB dip: the dual-listen listener's first MC-DPSK frame read
    // a data-aided 40.2 dB (three seeds) and 18.4 dB at 0 dB while its own training estimate read
    // -5..+5, with no physical reading in the burst ("physical 0.0 dB x0"); each commanded OFDM
    // into the dip and the failed crossing doubled the run. Every genuine return carried one.
    const uint8_t ofdm_rung =
        (pick.burst_reading && pick.physical_n > 0 &&
         pick.rung.waveform == WaveformMode::OFDM_CHIRP)
            ? coherentRungIndexFor(pick.mod, pick.rate)
            : kRungIdxNone;
    const uint8_t command = up_crossing_gate_.observe(clean, ofdm_rung);
    LOG_MODEM(INFO,
              "Connection: WAVEFORM FOLLOW rx: burst %s, pick %s %s %s (sel %.1f dB, fading %.2f, "
              "papr %.1f dB; reading %.1f%s, physical %.1f dB x%u) -> %s (run %d)",
              clean ? "clean" : "loss", pick.rung.name, modulationToString(pick.mod),
              codeRateToString(pick.rate), pick.selection_snr_db, pick.rate_fading,
              pick.papr_offset_db, pick.reading_db,
              !pick.burst_reading ? " - none from this burst, no evidence"
                                  : (pick.physical_n == 0 ? " - not physically bounded" : ""),
              pick.physical_n > 0 ? pick.physical_db : 0.0f, pick.physical_n,
              command != kRungIdxNone ? "COMMAND OFDM" : "stay", up_crossing_gate_.run());
    if (command == kRungIdxNone) {
        return 0;
    }
    if (dualListenActive()) {
        // Dual-listen: the command rides this ACK; the switch happens when OFDM arrives
        // (noteRxWaveform). Every burst recomputes it.
        rx_command_.setWord(command);
        rx_command_.markUpCommanded();
        return command;
    }
    rx_command_.stampPending(command);
    return command;
}

bool Connection::maybeObeyCrossingCommand(uint8_t command_word, const char* reason) {
    if (!waveformFollowActive()) {
        return false;
    }
    const bool crosses =
        (negotiated_mode_ == WaveformMode::MC_DPSK &&
         connection_policy::decodeOfdmRungCommand(command_word) != kRungIdxNone) ||
        (negotiated_mode_ == WaveformMode::OFDM_CHIRP &&
         connection_policy::decodeMcDpskRungCommand(command_word) >= 0);
    if (!crosses) {
        return false;
    }
    const WaveformMode from = negotiated_mode_;
    const Modulation from_mod = data_modulation_;
    // A crossing the receiver commanded rests on its evidence that the new waveform carries: it is
    // the protocol's decision, not a failed delivery, so re-gridding a message across it does not
    // spend the message's regrid allowance (BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP).
    receiver_commanded_geometry_change_ = true;
    const bool crossed = applyWaveformCrossing(command_word, reason);
    receiver_commanded_geometry_change_ = false;
    if (!crossed) {
        return false;
    }
    if (from == WaveformMode::MC_DPSK) {
        // Sender side of an up-crossing: on probation until an ACK comes back for OFDM data.
        probation_.beginSender(from_mod);
    } else if (probation_.active()) {
        endCrossingProbe(/*held=*/false);  // the receiver called the up-crossing off
    }
    return true;
}

void Connection::noteRxOfdmBurstAfterCrossing(bool decoded_any) {
    if (!probation_.active() || !probation_.receiver() ||
        negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        return;
    }
    if (decoded_any) {
        LOG_MODEM(INFO, "Connection: WAVEFORM FOLLOW rx: first OFDM burst decoded, crossing holds");
        endCrossingProbe(/*held=*/true);
        return;
    }
    // The sender crossed (its burst arrived) but OFDM carries nothing here: call the crossing off
    // in this burst's ACK and return to MC-DPSK.
    LOG_MODEM(INFO,
              "Connection: WAVEFORM FOLLOW rx: first OFDM burst delivered nothing, commanding "
              "MC-DPSK");
    rx_command_.stampPending(connection_policy::encodeMcDpskRungCommand(
        std::max(0, connection_policy::mcDpskRungIndexFor(probation_.returnMod()))));
    endCrossingProbe(/*held=*/false);
}

void Connection::maybeAbandonCrossingOnTimeout(uint32_t elapsed_ms) {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP || !arq_.timeoutRetransmitDue(elapsed_ms)) {
        return;
    }
    if (!probation_.active() || probation_.receiver()) {
        return;  // outside the sender's probation: maybeCrossDownOnCollapse owns timeouts
    }
    // No ACK at all for the first OFDM burst: the receiver either never saw it or could not decode
    // it, and it returns to MC-DPSK by itself either way (revert deadline / its own command).
    const uint8_t word = connection_policy::encodeMcDpskRungCommand(
        std::max(0, connection_policy::mcDpskRungIndexFor(probation_.returnMod())));
    endCrossingProbe(/*held=*/false);
    applyWaveformCrossing(word, "no ACK for the first OFDM burst");
}

// The ACK that launched an up-crossing is repeated (MC-DPSK ACKs go out more than once). A copy heard
// while the first OFDM group is still on air cannot answer that group (half-duplex). Read as an ACK
// it is a turn boundary that queues a second group behind the first, and the receiver ACKs at the
// first group's end over the second's head. Consuming it in onToneBurstAck is worse: the monitor
// disarms on the detection it delivers, so the group's real ACK goes unheard and the crossing is
// abandoned. The acceptance predicate rejects it instead, so
// the monitor keeps listening. A copy after the group's air end is a real report.
bool Connection::isCrossingLaunchAckCopy(
    const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) const {
    return probation_.launchAckValid() && negotiated_mode_ == WaveformMode::OFDM_CHIRP &&
           probation_.sender() &&
           payload.group_seq == probation_.launchAckSeq() &&
           payload.frame_mask == probation_.launchAckMask() && last_data_burst_end_valid_ &&
           std::chrono::steady_clock::now() < last_data_burst_end_;
}

void Connection::endCrossingProbe(bool held) {
    if (!probation_.active()) {
        return;
    }
    const bool receiver_side = probation_.receiver();
    probation_.end();
    if (receiver_side) {
        if (held) {
            // The backoff resets only once OFDM has delivered UpCrossingGate::kHeldGroups groups
            // (noteRxOfdmGroupForFollow): a crossing that holds one group and fails the next is a
            // failed crossing, or a marginal session would cycle at the first run.
            up_crossing_held_groups_ = 0;
        } else {
            up_crossing_gate_.crossingFailed();
            up_crossing_held_groups_ = -1;
        }
        LOG_MODEM(INFO, "Connection: WAVEFORM FOLLOW up-crossing %s (run %d)",
                  held ? "decoded its first OFDM burst" : "failed", up_crossing_gate_.run());
    }
}

void Connection::noteRxOfdmGroupForFollow(bool delivered_any) {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP) {
        return;
    }
    if (delivered_any) {
        rx_follow_crater_streak_ = 0;
        rx_follow_silence_ms_ = 0;
        rx_follow_empty_since_ms_ = 0;
        if (dualListenActive() && rx_command_.pending()) {
            // OFDM delivers again: withdraw the down command this end was stamping on its ACKs.
            rx_command_.clearPending();
        }
        if (up_crossing_held_groups_ >= 0 &&
            ++up_crossing_held_groups_ >= connection_policy::UpCrossingGate::kHeldGroups) {
            up_crossing_gate_.crossingHeld();
            up_crossing_held_groups_ = -1;
            LOG_MODEM(INFO, "Connection: WAVEFORM FOLLOW up-crossing held (run reset to %d)",
                      up_crossing_gate_.run());
        }
        return;
    }
    const uint8_t rung = coherentRungIndexFor(data_modulation_, data_code_rate_);
    const uint8_t previous_rung = rx_follow_crater_rung_;
    rx_follow_crater_rung_ = rung;
    ++rx_follow_crater_streak_;
    if (rx_follow_empty_since_ms_ == 0) {
        rx_follow_empty_since_ms_ = std::max<uint64_t>(1, follow_clock_ms_);
    }
    if (!waveformFollowActive() || probation_.active() ||
        (rx_command_.pending() && !dualListenActive())) {
        return;
    }
    // The economics as for silence: a link that was delivering waits for the empty streak to
    // outlast what returning costs (a fade the receiver still syncs to is still a fade).
    const uint64_t empty_ms = follow_clock_ms_ - rx_follow_empty_since_ms_;
    if (empty_ms < followDownCrossingMs(/*receiver_side=*/true)) {
        return;
    }
    // Two groups in a row delivered nothing, and the ladder has nowhere left to go: the second
    // is at the OFDM floor, or at the same rung or higher than the first (the sender did not step
    // down). While the ladder is still stepping down it keeps its chance. The floor delivering even
    // one frame in eight roughly matches MC-DPSK's best, so only empty groups count.
    if (rx_follow_crater_streak_ >= 2 &&
        (rung == kRungIdxQpskR14 || rung >= previous_rung)) {
        LOG_MODEM(INFO,
                  "Connection: WAVEFORM FOLLOW rx: %d empty groups, the last at %s %s (%s) -> "
                  "commanding MC-DPSK",
                  rx_follow_crater_streak_, modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_),
                  rung == kRungIdxQpskR14 ? "the floor" : "the ladder did not step down");
        rx_command_.stampPending(connection_policy::encodeMcDpskRungCommand(0));
        if (up_crossing_held_groups_ >= 0) {
            // An up-crossing that never held (two delivering groups): the pick was too hopeful
            // for this channel, so the next one waits longer. Losing an OFDM link that held is
            // the channel moving, not a wrong pick: no backoff, so the session comes back up as
            // soon as the readings say so.
            up_crossing_gate_.crossingFailed();
        }
        up_crossing_held_groups_ = -1;
        rx_follow_crater_streak_ = 0;
    }
}

void Connection::crossDownLocally(const char* reason) {
    // An up-crossing that never held - still on probation, or past its first OFDM burst without
    // two delivering groups - failed, and the next one waits longer. Losing an OFDM link that held
    // is the channel moving, not a wrong pick: no backoff.
    if (probation_.active()) {
        endCrossingProbe(/*held=*/false);  // backs off on the receiver side
    } else if (up_crossing_held_groups_ >= 0) {
        up_crossing_gate_.crossingFailed();
    }
    up_crossing_held_groups_ = -1;
    applyWaveformCrossing(connection_policy::encodeMcDpskRungCommand(0), reason);
    rx_follow_crater_streak_ = 0;
    rx_follow_silence_ms_ = 0;
}

void Connection::resetFollowOfdmSpell() {
    follow_silent_rounds_ = 0;
    follow_ofdm_busy_ms_ = 0;
    follow_ofdm_busy_at_delivery_ms_ = 0;
    follow_ofdm_bytes_ = 0.0;
    rx_follow_empty_since_ms_ = 0;
}

void Connection::noteFollowOfdmDelivery(int frames) {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP || frames <= 0) {
        return;
    }
    follow_ofdm_bytes_ += static_cast<double>(frames) *
                          static_cast<double>(currentDataPayloadCapacity());
    follow_ofdm_busy_at_delivery_ms_ = follow_ofdm_busy_ms_;
    rx_follow_empty_since_ms_ = 0;
}

double Connection::followOfdmBytesPerSecond() const {
    if (follow_ofdm_bytes_ <= 0.0) {
        return 0.0;
    }
    // Busy time up to the last delivery, at least one round (the round that produced it).
    const uint64_t span = std::max<uint64_t>(follow_ofdm_busy_at_delivery_ms_,
                                             std::max<uint32_t>(1, arq_.getAckTimeout()));
    return follow_ofdm_bytes_ * 1000.0 / static_cast<double>(span);
}

uint64_t Connection::followOfdmSilentMs() const {
    return follow_ofdm_busy_ms_ - follow_ofdm_busy_at_delivery_ms_;
}

uint64_t Connection::followDownCrossingMs(bool receiver_side) const {
    const uint32_t rto_o = std::max<uint32_t>(1, arq_.getAckTimeout());
    // The MC-DPSK spell a down-crossing would start (applyWaveformCrossing's target).
    const auto target = connection_policy::ladderRungForId(LadderRungId::ROBUST_MID);
    const auto timing = connection_policy::mcDpskFrameTiming(
        target.modulation, config_.mc_dpsk_num_carriers, config_.mc_dpsk_samples_per_symbol,
        target.cw_count);
    const size_t window = connection_policy::mcDpskWindowSizeForTiming(timing);
    const uint32_t rto_m = connection_policy::computeMCDPSKAckTimeoutMs(
        timing, window, connection_policy::mcDpskPartialSackHoldMs(timing),
        connection_policy::kCarrierSenseAckRepeatCount);
    const size_t payload = mcdpsk_frame::payloadCapacity(target.cw_count, target.code_rate);
    const auto cost = connection_policy::followReturnCost(rto_o, window, payload, rto_m,
                                                          timing.data_ms, timing.ack_ms);
    uint64_t wait = std::min(connection_policy::followSkiRentalMs(followOfdmBytesPerSecond(), cost),
                             connection_policy::kFollowPatienceMs);
    // Never past the point where the ARQ abandons a frame (max_retries timeouts), with two rounds
    // to spare: a crossing re-cuts the window, so the transfer survives the outage.
    const int retries = arq_.getMaxRetries();
    const uint64_t horizon = (retries > 2) ? static_cast<uint64_t>(retries - 2) * rto_o : rto_o;
    wait = std::min(wait, horizon);
    if (receiver_side) {
        wait = (wait > rto_o / 2) ? wait - rto_o / 2 : 0;
    }
    return wait;
}

void Connection::maybeCrossDownOnCollapse() {
    // Decided at a round boundary only: this tick's retransmission timeout staged the resend
    // (handleArqTimeoutBatch), i.e. a round just ended with nothing heard. Polled mid-round, the
    // silence clock can run past the patience while a resend is on the air, abandoning for
    // MC-DPSK a resend keyed after the trough ended. The round in flight is evidence still to
    // come; its timeout decides.
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP || probation_.active() ||
        follow_silent_rounds_ < connection_policy::kFollowRoundsWithoutProgressToCross ||
        arq_.getTxInFlightBytes() == 0 || !waveformFollowActive() ||
        staged_timeout_batch_.empty()) {
        return;
    }
    // The evidence says OFDM stopped; the economics say whether to leave it (ski rental): a link
    // that was delivering waits for the outage to outlast what returning costs, never past the
    // point where the ARQ would abandon a frame.
    const uint64_t wait_ms = followDownCrossingMs(/*receiver_side=*/false);
    const bool abandon_close = arq_.maxInFlightRetryCount() >= arq_.getMaxRetries() - 2;
    if (followOfdmSilentMs() < wait_ms && !abandon_close) {
        return;
    }
    // The collapse escape's evidence (rounds without progress at this rung) with the waveform
    // that still works below OFDM: the escape's MODE_CHANGE rides OFDM control frames and does not
    // get through a link this dead (measured: four retries, 40 s, at 0 dB). The staged timeout
    // batch is dropped by the geometry change; the refill sends MC-DPSK.
    LOG_MODEM(INFO,
              "Connection: WAVEFORM FOLLOW tx: %d rounds without progress at %s %s, silent %llu ms "
              "(crossing pays after %llu ms: OFDM delivered %.1f B/s%s) -> MC-DPSK",
              follow_silent_rounds_, modulationToString(data_modulation_),
              codeRateToString(data_code_rate_),
              static_cast<unsigned long long>(followOfdmSilentMs()),
              static_cast<unsigned long long>(wait_ms), followOfdmBytesPerSecond(),
              abandon_close ? "; a frame is about to be abandoned" : "");
    zero_progress_rounds_ = 0;
    follow_silent_rounds_ = 0;
    crossDownLocally("rounds without progress");
}

void Connection::tickWaveformFollow(uint32_t elapsed_ms) {
    follow_clock_ms_ += elapsed_ms;
    if (follow_fallback_spell_ && negotiated_mode_ == WaveformMode::MC_DPSK) {
        follow_fallback_age_ms_ += elapsed_ms;
        if (follow_fallback_age_ms_ >= follow_fallback_small_window_ms_) {
            // The drop has lasted: carry data with the full window.
            follow_fallback_spell_ = false;
            LOG_MODEM(INFO,
                      "Connection: WAVEFORM FOLLOW: the MC-DPSK spell outlived %llu ms -> full "
                      "window",
                      static_cast<unsigned long long>(follow_fallback_small_window_ms_));
            arq_.setTxInFlightCap(mcDpskTxInFlightCap());
        }
    }
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP &&
        (arq_.getTxInFlightBytes() > 0 ||
         file_transfer_.getState() == FileTransferState::RECEIVING ||
         !rx_reassembly_buffer_.empty())) {
        follow_ofdm_busy_ms_ += elapsed_ms;  // the down-crossing's clock: busy time only
    }
    if (dualListenActive()) {
        // Dual-listen: this end hears both waveforms; it switches when the peer's frames arrive
        // on the other one (noteRxWaveform), never on its own command or on silence.
        return;
    }
    if (rx_command_.pending()) {
        // The ACK carrying the command is out: this end crosses now.
        const uint8_t word = rx_command_.word();
        rx_command_.clearPending();
        const WaveformMode from = negotiated_mode_;
        const Modulation from_mod = data_modulation_;
        if (applyWaveformCrossing(word, "receiver decision") && from == WaveformMode::MC_DPSK) {
            // The sender's first OFDM burst has had every chance to show by then
            // (connection_policy::upCrossingRevertMs; the ACK at the slowest staircase rung).
            namespace tba = ultra::waveform::tone_burst_ack;
            probation_.beginReceiver(from_mod,
                                     connection_policy::upCrossingRevertMs(
                                         data_modulation_, data_code_rate_, data_frame_cw_count_,
                                         tba::kTotalSymbols * tba::kStaircaseSymbolMs.back()));
            LOG_MODEM(INFO, "Connection: WAVEFORM FOLLOW rx: waiting %u ms for the first OFDM burst",
                      probation_.revertMs());
        }
        return;
    }
    if (probation_.receiver() && probation_.revertMs() > 0) {
        if (probation_.consumeRevert(elapsed_ms)) {
            return;
        }
        // No OFDM burst: the sender most likely missed the command and is still on MC-DPSK.
        const uint8_t word = connection_policy::encodeMcDpskRungCommand(
            std::max(0, connection_policy::mcDpskRungIndexFor(probation_.returnMod())));
        endCrossingProbe(/*held=*/false);
        applyWaveformCrossing(word, "no OFDM burst after the crossing");
        return;
    }
    // OFDM receiver in the middle of an incoming object that hears nothing decodable: the sender
    // is either unheard on OFDM or already on MC-DPSK (its own rule); go first so its MC-DPSK burst
    // finds this end listening. Incoming = the peer committed to sending more: a file in progress,
    // or a payload partly reassembled (the TNC's messages travel as payloads, not files). An idle
    // peer holding the turn leaves both empty, and its silence means nothing.
    const bool incoming_object = file_transfer_.getState() == FileTransferState::RECEIVING ||
                                 !rx_reassembly_buffer_.empty();
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP && incoming_object &&
        waveformFollowActive() && !probation_.active() && !rx_command_.pending()) {
        rx_follow_silence_ms_ = (rx_follow_silence_ms_ > UINT32_MAX - elapsed_ms)
                                    ? UINT32_MAX
                                    : rx_follow_silence_ms_ + elapsed_ms;
        namespace tba = ultra::waveform::tone_burst_ack;
        const uint64_t limit = std::max<uint64_t>(
            connection_policy::followReceiverSilenceMs(
                tba::kTotalSymbols * tba::kStaircaseSymbolMs.back()),
            followDownCrossingMs(/*receiver_side=*/true));
        if (rx_follow_silence_ms_ >= limit) {
            LOG_MODEM(INFO,
                      "Connection: WAVEFORM FOLLOW rx: nothing decoded for %u ms of an incoming "
                      "%s (limit %llu, OFDM delivered %.1f B/s) -> MC-DPSK",
                      rx_follow_silence_ms_,
                      file_transfer_.getState() == FileTransferState::RECEIVING ? "file"
                                                                                 : "payload",
                      static_cast<unsigned long long>(limit), followOfdmBytesPerSecond());
            crossDownLocally("receiver heard nothing");
        }
    } else {
        rx_follow_silence_ms_ = 0;
    }
}

} // namespace protocol
} // namespace ultra
