// StreamingDecoder module - MC-DPSK: its stages of the frame decode (decodeCurrentFrame), compact
// frames and their burst continuation, control-frame and handshake decode
// Split from streaming_ofdm_decode.cpp (code move only).

#include "streaming_decoder.hpp"
#include "handshake_mfsk.hpp"
#include "ping_gap_spectral.hpp"
#include "protocol/connection_policy.hpp"  // MC-DPSK data constellations
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "gui/modem/monitor_seed_book.hpp"
#include "streaming_control_profile.hpp"
#include "streaming_decode_policy.hpp"
#include "streaming_frame_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "fec/frame_interleaver.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <bitset>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include "streaming_decode_internal.hpp"

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
namespace decode_policy = streaming_decode_policy;
namespace frame_policy = streaming_frame_policy;
namespace signal_policy = ::ultra::sync::signal_policy;
namespace arrival_policy = ::ultra::sync::frame_arrival_policy;

void StreamingDecoder::startMCDPSKBurstContinuation(size_t next_pos, size_t next_abs,
                                                    float snr_db, float cfo_hz,
                                                    bool next_slot_proven) {
    mc_burst_next_slot_proven_ = next_slot_proven;
    mc_burst_next_pos_ = next_pos;
    mc_burst_next_abs_ = next_abs;
    mc_burst_snr_ = snr_db;
    mc_burst_cfo_ = cfo_hz;
    mc_burst_step_cfo_hz_ = mcDpskCfoStepHypothesisHz(cfo_hz);
    mc_burst_frames_decoded_ = 1;
    mc_burst_frames_delivered_ = 0;  // the first frame's caller counts it if it delivered one
    mc_burst_turn_end_delivered_ = false;
    // A new burst: the protocol's next ACK (its end, or its own lost tail) answers every frame
    // delivered since the last one, the earlier burst's included.
    mc_tail_report_frames_ = 0;
    mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
    mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;
    state_ = DecoderState::MCDPSK_BURST_CONTINUING;

    LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst: waiting for data-only continuation at pos=%zu",
              log_prefix_.c_str(), mc_burst_next_pos_);
}

void StreamingDecoder::finishMCDPSKBurstContinuation(size_t search_pos, size_t search_abs) {
    mc_burst_next_slot_proven_ = false;
    mc_burst_frames_decoded_ = 0;
    mc_burst_compact_fail_pos_ = SIZE_MAX;

    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = search_pos;
        sync_controller_.ring_.setSearchFloorLocked(search_abs);
        last_decoded_sync_pos_ = sync_position_;
    }
    state_ = DecoderState::SEARCHING;
}

// ============================================================================
// MC-DPSK stages of the frame decode (decodeCurrentFrame), in the order it runs them
// ============================================================================
// The lock's training span and the window after it, at the MC-DPSK profile's symbol length: the gap
// reading (readLockGap) the connected decoder's OFDM-anchor test runs on (connectedLockIsOfdmAnchor).
void StreamingDecoder::prepareLockWindow(FrameDecodeAttempt& ctx) {
    const size_t mc_dpsk_symbol_samples =
        (!ctx.is_ofdm && waveform_)
            ? static_cast<size_t>(std::max(1, waveform_->getSamplesPerSymbol()))
            : 512;
    ctx.lock_training_skip = 9 * mc_dpsk_symbol_samples;
    ctx.lock_check_samples = std::max(
        frame_policy::kLockGapCheckSamples, 3 * mc_dpsk_symbol_samples);
}

// The gap reading's measurements for a log line.
static std::string lockGapSummary(const frame_policy::LockGapReading& g) {
    if (!g.spectral) return "spectral=unread";
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "dpsk_x=%.1f mfsk_x=%.1f thr=%.1f fc_thr=%.1f ofdm_z=%.1f/%.1f level=%.2f "
                  "train_x=%.1f train_visible=%d excised=%d unpassed=%d silence=%d noise_arm=%s",
                  g.dpsk_x, g.mfsk_x, g.threshold, g.first_contact_threshold, g.ofdm_z,
                  g.ofdm_threshold, g.level_ratio,
                  g.training_x, g.training_visible ? 1 : 0, g.excised, g.unpassed, g.silence_slots,
                  g.measured ? "on" : "off");
    return buf;
}

// The gap reading of this frame's window: the training, the window after it and the frame's two
// silent spans - the gap between the chirps and the gap after the down chirp, read from the ring,
// kSilenceGuardMs trimmed at each end - judged by ping_gap_spectral.
frame_policy::LockGapReading StreamingDecoder::readLockGap(const FrameDecodeAttempt& ctx) {
    frame_policy::LockGapReading out;
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mc || ctx.frame_buffer.size() < ctx.lock_training_skip + ctx.lock_check_samples) {
        return out;
    }
    const MultiCarrierDPSKConfig& profile = mc->getConfig();
    const auto plan = ping_gap_spectral::planFor(profile);
    const auto chirp = profile.getChirpConfig();
    const double fs = static_cast<double>(profile.sample_rate);
    const size_t chirp_samples = static_cast<size_t>(fs * chirp.duration_ms / 1000.0);
    const size_t gap_samples = static_cast<size_t>(fs * chirp.gap_ms / 1000.0);
    const size_t guard = static_cast<size_t>(fs * ping_gap_spectral::kSilenceGuardMs / 1000.0);
    if (gap_samples <= 2 * guard) return out;
    // [UP][GAP][DOWN][GAP][TRAINING]: each silent span's start, samples before the training.
    std::vector<size_t> span_back = {gap_samples, 2 * gap_samples + chirp_samples};
    std::vector<std::vector<float>> spans;
    std::shared_ptr<const audio::NoiseFloorShape> noise_floor;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        // The floor from before the frame's up chirp: the carrier sense learns a weak frame into
        // its floor while it plays (noise_floor_history_).
        const size_t frame_back = 2 * (gap_samples + chirp_samples);
        if (ctx.frame_sync_abs >= frame_back) {
            noise_floor = noiseFloorBeforeLocked(ctx.frame_sync_abs - frame_back);
        }
        const auto& ring = sync_controller_.ring_;
        const size_t fed = ring.total_fed_;
        const size_t oldest =
            fed > ring.buffer_capacity_samples_ ? fed - ring.buffer_capacity_samples_ : 0;
        for (size_t back : span_back) {
            if (ctx.frame_sync_abs < back || ctx.frame_sync_abs - back + guard < oldest) continue;
            const size_t start_abs = ctx.frame_sync_abs - back + guard;
            const size_t len = gap_samples - 2 * guard;
            if (start_abs + len > fed) continue;
            std::vector<float> span(len);
            for (size_t i = 0; i < len; ++i) {
                span[i] = ring.buffer_[ring.absoluteToRingLocked(start_abs + i)];
            }
            spans.push_back(std::move(span));
        }
    }
    std::vector<std::pair<const float*, size_t>> silence;
    for (const auto& s : spans) silence.emplace_back(s.data(), s.size());
    const auto v = ping_gap_spectral::evaluate(
        plan, static_cast<double>(sync_cfo_), ctx.frame_buffer.data(), ctx.lock_training_skip,
        ctx.frame_buffer.data() + ctx.lock_training_skip, ctx.lock_check_samples, silence,
        static_cast<double>(frame_policy::kGapInformativeMarginDb), noise_floor.get());
    out.spectral = v.valid;
    out.training_visible = v.valid && v.training_visible;
    out.concentrated = v.valid && v.concentrated;
    out.ofdm_anchor = v.valid && v.ofdm_anchor;
    out.measured = v.valid;
    out.gap_is_noise = v.gap_is_noise;
    out.gap_is_noise_first_contact = v.gap_is_noise_first_contact;
    out.informative = v.informative;
    out.dpsk_x = static_cast<float>(v.dpsk_x);
    out.mfsk_x = static_cast<float>(v.mfsk_x);
    out.threshold = static_cast<float>(v.threshold);
    out.training_x = static_cast<float>(v.training_x);
    out.level_ratio = static_cast<float>(v.level_ratio);
    out.ofdm_z = static_cast<float>(v.ofdm_z);
    out.ofdm_threshold = static_cast<float>(v.ofdm_threshold);
    out.first_contact_threshold = static_cast<float>(v.first_contact_threshold);
    out.excised = v.excised;
    out.unpassed = v.unpassed;
    out.silence_slots = v.silence_slots;
    return out;
}

// A connected MC-DPSK burst's first frame: the staged slice, the compact DATA frame, the other
// rungs, the 16-FSK look-ahead and the lost-frame judgement.
// MC-DPSK rate change: the sender changes constellation between bursts (on the receiver's
// command, or by itself after a timeout) and a lost command leaves either one on the air. A
// first frame whose first codeword fails here is re-demodulated at the other constellation
// BEFORE the false-lock verdict: a DBPSK frame read as DQPSK has near-zero soft
// bits and would be thrown away as a false lock.
// True when the frame is finished here (delivered, or waiting for the next stage or the 16-FSK
// look-ahead); a lost compact DATA first frame is marked for the burst continuation.
// BUG-LISTENER-LOCKS-OFDM-CHIRP: a connected MC-DPSK decoder - the dual-listen listener in an OFDM
// session, or the primary while the peer crosses to OFDM - locks every wideband OFDM anchor, whose
// dual chirp is the MC-DPSK profile's. Its training span then starts with the anchor's LTS pair and
// carries no MC-DPSK training: the gap reading's OFDM-anchor test (INV-PING-SPECTRAL-001 item 6,
// Rayleigh's test on the pair, judged only where the training does not show; 1e-3 on noise). Until
// 2026-12-06 the decoder staged toward a CONNECT-sized span, failed every decode and shed 4.9 s of
// audio per anchor, during which a robust frame from the peer went unheard.
bool StreamingDecoder::connectedLockIsOfdmAnchor(FrameDecodeAttempt& ctx) {
    if (ctx.is_ofdm || !connected_ || mode_ != protocol::WaveformMode::MC_DPSK ||
        mcDpskStageIndex() != 0) {
        return false;
    }
    const frame_policy::LockGapReading g = readLockGap(ctx);
    mc_lock_training_visible_ = g.measured && g.training_visible;
    mc_lock_training_judged_abs_ = ctx.frame_sync_abs;
    if (!(g.measured && g.ofdm_anchor)) return false;
    ++ofdm_anchor_locks_dropped_;
    LOG_MODEM(INFO, "[%s] Connected MC-DPSK lock is an OFDM anchor (LTS pair z=%.1f/%.1f, no MC-DPSK training "
              "or 16-FSK payload) - dropped, re-searching (%s)",
              log_prefix_.c_str(), g.ofdm_z, g.ofdm_threshold, lockGapSummary(g).c_str());
    return true;
}

bool StreamingDecoder::decodeMcDpskFirstFrameStages(FrameDecodeAttempt& ctx) {
    if (connectedLockIsOfdmAnchor(ctx)) {
        advancePastFalseOFDMLock(ctx);
        state_ = DecoderState::SEARCHING;
        return true;
    }
    const bool mc_staged_slice = !ctx.is_ofdm && connected_ &&
        mode_ == protocol::WaveformMode::MC_DPSK && !ctx.soft_bits.empty() &&
        ctx.requirement.mode == decode_policy::DecodeSampleMode::ControlPeek &&
        ctx.frame_len < mcDpskFullFirstFrameSamples();
    if (mc_staged_slice) {
        // BUG-MCDPSK-CONTROL-WAITS-DATA-SPAN / BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY: a slice
        // shorter than the longest frame the peer may send. A frame header (at the configured rung or
        // another of the ladder: a control frame keyed at the sender's rung) goes on to the v2 path
        // (a control frame); a compact data frame that decodes is delivered; anything else waits
        // for the next stage and is decoded there as before.
        // No CFO-step hypothesis here: a compact DATA frame has no header and may still decode at
        // the held CFO at a later stage - a frame that decodes never pays for a hypothesis. The
        // final stage (below) asks it after the compact decode failed too.
        if (decodeMcDpskFrameAtOtherRung(ctx.frame_buffer, ctx.decode_cfo, ctx.soft_bits, nullptr,
                                         &ctx.credit_on_crc)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK control frame decoded from its own span (%zu samples)",
                      log_prefix_.c_str(), ctx.frame_len);
        } else {
            if (auto compact = decodeMcDpskCompactFirstFrame(ctx.frame_buffer, ctx.decode_cfo,
                                                             ctx.soft_bits)) {
                LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame decoded from a %zu-sample span",
                          log_prefix_.c_str(), ctx.frame_len);
                mc_first_frame_failures_in_row_ = 0;
                const int rung = protocol::connection_policy::mcDpskRungIndexFor(
                    waveform_->getModulation());
                if (mc_dpsk_margin_callback_ && rung >= 0 &&
                    rung + 1 < protocol::connection_policy::kMcDpskRungCount) {
                    mc_dpsk_margin_callback_(
                        mcDpskUpperRungMarginTest(ctx.frame_buffer, sync_cfo_));
                }
                deliverMcDpskCompactFirstFrame(std::move(*compact), ctx.frame_sync_abs,
                                               ctx.gen_at_start);
                return true;
            }
            if (mc_monitor_candidate_frame_) {  // cleared by the continuation
                // A monitor scout's seed candidate (BUG-MONITOR-MCDPSK-NO-JOIN): the frame is
                // final - a compact DATA frame, no control frame to wait for - and its burst
                // continues at the candidate's rung, as after a lost first frame.
                ctx.mc_lost_compact_first_frame = true;
                ctx.result_ready = true;
                advancePastDecodedFrame(ctx);
                return true;
            }
            mc_stage_index_ = mcDpskStageIndex() + 1;
            mc_stage_sync_pos_ = sync_position_ + 1;
            state_ = DecoderState::SYNC_FOUND;
            return true;
        }
    } else if (!ctx.is_ofdm && connected_ && mode_ == protocol::WaveformMode::MC_DPSK &&
        !ctx.soft_bits.empty()) {
        // Compact DATA frame first (one turbo codeword, fixed length); anything else — a control
        // frame, a lost frame — goes on to the v2 path with the constellation retry.
        if (mcDpskCompactActive()) {
            if (auto compact = decodeMcDpskCompactFirstFrame(ctx.frame_buffer, ctx.decode_cfo,
                                                             ctx.soft_bits)) {
                mc_mfsk_lookahead_pending_ = false;
                mc_first_frame_failures_in_row_ = 0;
                // Evidence for the receiver's up-step, before the frame (and the burst's ACK) is
                // delivered: only at a rung with one above it.
                const int rung = protocol::connection_policy::mcDpskRungIndexFor(
                    waveform_->getModulation());
                if (mc_dpsk_margin_callback_ && rung >= 0 &&
                    rung + 1 < protocol::connection_policy::kMcDpskRungCount) {
                    mc_dpsk_margin_callback_(
                        mcDpskUpperRungMarginTest(ctx.frame_buffer, sync_cfo_));
                }
                deliverMcDpskCompactFirstFrame(std::move(*compact), ctx.frame_sync_abs,
                                               ctx.gen_at_start);
                return true;
            }
            if (mc_monitor_candidate_frame_) {  // cleared by the continuation
                // A monitor scout's seed candidate (BUG-MONITOR-MCDPSK-NO-JOIN): the frame is
                // final - a compact DATA frame, no control frame to wait for - and its burst
                // continues at the candidate's rung, as after a lost first frame.
                ctx.mc_lost_compact_first_frame = true;
                ctx.result_ready = true;
                advancePastDecodedFrame(ctx);
                return true;
            }
        }
        // A one-codeword frame (a control frame) keyed at another rung decodes at once: try the other
        // rungs before waiting a 16-FSK frame's span (~7 s of audio) for a lost 16-FSK data frame.
        const bool other_rung_frame = decodeMcDpskFrameAtOtherRung(
            ctx.frame_buffer, ctx.decode_cfo, ctx.soft_bits, &ctx.mc_step_cfo_hz, &ctx.credit_on_crc);
        // The frame failed at every DPSK rung in a DPSK-sized window. If the session can drop to
        // 16-FSK below the configured rung and the data section carries energy, wait for a 16-FSK
        // frame's span and try again (the compact first-frame decode iterates every rung).
        if (!other_rung_frame && !mc_mfsk_lookahead_pending_ && mcDpskCompactActive() &&
            mcDpskMfskLookaheadWanted(ctx.frame_buffer)) {
            mc_mfsk_lookahead_pending_ = true;
            state_ = DecoderState::SYNC_FOUND;
            LOG_MODEM(INFO, "[%s] MC-DPSK first frame failed at the DPSK rungs with data energy: "
                      "waiting for a 16-FSK frame's span", log_prefix_.c_str());
            return true;
        }
        mc_mfsk_lookahead_pending_ = false;
        const bool lost_data_frame =
            !other_rung_frame && mcDpskFirstFrameLostWithData(ctx.frame_buffer, ctx.soft_bits, ctx.frame_sync_abs);
        if (mcDpskCompactActive() && !mcDpskCw0IsFrameHeader(ctx.soft_bits, code_rate_)) {
            // On a dual-listen listener only an MC-DPSK lock counts toward the 16-FSK look-ahead:
            // an OFDM anchor faded past its LTS pair fails here too, and during a fade two in a row
            // armed a 10.5 s look-ahead (BUG-LISTENER-MFSK-LOOKAHEAD-BLIND again, replay wb_dip0).
            if (lockIsMcDpskFrameForThisRole(ctx.frame_sync_abs)) ++mc_first_frame_failures_in_row_;
            ctx.mc_lost_compact_first_frame = lost_data_frame;
        }
    }
    return false;
}

// FAST handshake frame stage (set by the fixed-CONNECT wait in peekMcDpskFirstCodeword): the slice
// is one DBPSK codeword at the handshake profile. A decode is the whole frame; otherwise wait for
// the 2-CW one.
// Honoured only while provably live - a disconnected MC-DPSK decoder awaiting exactly the one
// codeword the stage asked for - so a stage left over by a reset elsewhere never resizes an
// unrelated frame. Not keyed on the handshake-profile switch: a wideband idle decoder already runs
// DBPSK and never switches (keyed on it, the stage would be dropped there, the 1-CW slice decoded
// at R1/4 and the 2-CW wait never come: every CONNECT would fail, M-FSK retries included).
// True when the frame waits for the 2-CW fixed CONNECT.
bool StreamingDecoder::decodeFastHandshakeStage(FrameDecodeAttempt& ctx) {
    const bool fast_stage_live = mc_handshake_fast_stage_ && !ctx.is_ofdm && !connected_ &&
                                 pending_total_cw_ == v2::kHandshakeMfskCodewords;
    mc_handshake_fast_stage_ = false;
    if (fast_stage_live) {
        mc_handshake_fast_frame_.clear();
        constexpr size_t kFastBits = v2::LDPC_CODEWORD_BITS;
        if (ctx.soft_bits.size() >= kFastBits) {
            std::vector<float> cw(ctx.soft_bits.begin(), ctx.soft_bits.begin() + kFastBits);
            auto fstatus = v2::decodeFixedFrame(cw, v2::kHandshakeMfskRate,
                                                v2::kHandshakeMfskCodewords);
            if (fstatus.allSuccess()) {
                Bytes assembled = fstatus.reassemble();
                const auto fhdr = v2::parseHeader(assembled);
                if (fhdr.valid && v2::isConnectFrame(fhdr.type)) {
                    mc_handshake_fast_frame_ = std::move(assembled);
                    stampRxSubstantive();
                }
            }
        }
        if (mc_handshake_fast_frame_.empty()) {
            pending_total_cw_ = v2::kConnectFrameCodewords;
            state_ = DecoderState::SYNC_FOUND;
            LOG_MODEM(INFO, "[%s] No FAST handshake frame at one codeword; waiting for the %d-CW "
                            "fixed CONNECT frame (%d samples)",
                      log_prefix_.c_str(), pending_total_cw_,
                      waveform_->getMinSamplesForCWCount(pending_total_cw_));
            return true;
        }
        LOG_MODEM(INFO, "[%s] FAST handshake frame decoded at one codeword", log_prefix_.c_str());
    }
    return false;
}

// CW0 peek for MC-DPSK (a 1-CW slice): a frame header declaring more codewords than the slice holds
// waits for them; a failed CW0 waits for the fixed CONNECT frame (its FAST
// one-codeword stage first on a disconnected decoder). True when the frame waits here.
bool StreamingDecoder::peekMcDpskFirstCodeword(FrameDecodeAttempt& ctx) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (pending_total_cw_ == 0 && !ctx.is_ofdm && ctx.soft_bits.size() >= LDPC_BLOCK) {
        std::vector<float> cw0(ctx.soft_bits.begin(), ctx.soft_bits.begin() + LDPC_BLOCK);
        frame_decoder_.codec_->setRate(ctx.rate);
        auto [peek_ok, peek_data] = frame_decoder_.codec_->decode(cw0);

        if (peek_ok && peek_data.size() >= 4 && v2::startsWithMagic(peek_data)) {
            // A decoded CW0 with valid magic IS substantive peer-TX
            // evidence (LDPC-decoded header — not a false-lock reject).
            // Without this stamp the MC-DPSK path is invisible to the
            // ack-repeat evidence gate: the silent repeat keys up over the
            // peer's already-arriving burst (CCA can't see a quiet-chain
            // MC-DPSK burst), wiping frame 1 -> a full RTO.
            stampRxSubstantive();
            auto hdr = v2::parseHeader(peek_data);
            if (hdr.valid && hdr.total_cw > 1) {
                int avail_cw = static_cast<int>(ctx.soft_bits.size() / LDPC_BLOCK);
                if (avail_cw < hdr.total_cw) {
                    pending_total_cw_ = hdr.total_cw;
                    state_ = DecoderState::SYNC_FOUND;
                    LOG_MODEM(INFO, "[%s] CW0 peek: need %d CWs (have %d) — waiting for %d samples",
                              log_prefix_.c_str(), hdr.total_cw, avail_cw,
                              waveform_->getMinSamplesForCWCount(hdr.total_cw));
                    return true;
                }
            }
        } else {
            // CW0 failed: the lock is the fixed CONNECT frame (a caller at a disconnected decoder, a
            // half-open CONNECT retry at a connected one) until that frame fails too.
            pending_total_cw_ = v2::kConnectFrameCodewords;
            // The CONNECT rides the handshake's control profile (#72): size and demodulate it
            // there, whatever constellation this decoder holds. Not only while connected: after
            // a session the decoder that ran OFDM becomes the idle MC-DPSK primary still on its
            // own default constellation (DQPSK), which would size the CONNECT at 90 symbols
            // instead of 171 and never decode the next caller's
            // (BUG-SECOND-SESSION-CONNECT-GEOMETRY).
            const auto handshake = streaming_control_profile::profileForMCDPSK();
            if (auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
                mc && mc->getModulation() != handshake.modulation) {
                mc_handshake_saved_waveform_mod_ = mc->getModulation();
                mc_handshake_saved_session_mod_ = current_modulation_;
                mc->configure(handshake.modulation, handshake.rate);
                mc_handshake_profile_frame_ = true;
            }
            // FAST handshake frame first (handshake_mfsk.hpp): one R1/2 codeword on
            // the same DBPSK carriers is due at the first codeword's span; the 2-CW frame after.
            // Only on a disconnected decoder: only an initiator's FIRST CONNECT goes fast, and a
            // connected listener waits for CONNECT retries (half-open replay) - staged there, the
            // stage would be dropped and the retry never decoded (a faded fast CONNECT_ACK
            // would leave every 16-FSK retry unanswered).
            if (!connected_) {
                pending_total_cw_ = v2::kHandshakeMfskCodewords;
                mc_handshake_fast_stage_ = true;
            }
            state_ = DecoderState::SYNC_FOUND;
            LOG_MODEM(INFO,
                      "[%s] MC-DPSK CW0 failed with data energy; waiting for %d-CW fixed CONNECT frame (%d samples)",
                      log_prefix_.c_str(), pending_total_cw_,
                      waveform_->getMinSamplesForCWCount(pending_total_cw_));
            return true;
        }
    }
    return false;
}

// After the decode: an MC-DPSK frame whose header appeared only at its chirp's CFO reading
// (decodeMcDpskFrameAtOtherRung) adopts that step when it decoded, else logs that there is none.
void StreamingDecoder::settleMcDpskChirpCfoStep(FrameDecodeAttempt& ctx) {
    if (std::isfinite(ctx.mc_step_cfo_hz)) {
        if (ctx.result.success) {
            // INV-CFO-007: an MC-DPSK frame whose header appeared only at its chirp's reading
            // decoded there - the CRC proves the step.
            adoptCrcProvenCfoStep(ctx.mc_step_cfo_hz, ctx.decode_cfo, "MC-DPSK frame", "chirp");
            ctx.result.cfo_hz = ctx.mc_step_cfo_hz;
        } else {
            LOG_MODEM(INFO, "[%s] CFO-step hypothesis: MC-DPSK frame failed at %.2f Hz and at its "
                      "chirp's reading %.2f Hz: no step",
                      log_prefix_.c_str(), ctx.decode_cfo, ctx.mc_step_cfo_hz);
        }
    }
}

// ============================================================================
// MC-DPSK v2 frames: one-codeword control frames and the handshake (fixed CONNECT family, the
// FAST and M-FSK handshake frames). DATA never rides a v2 frame here: a session's DATA frames are
// compact (decodeMcDpskCompactFirstFrame / continueMCDPSKCompactBurst).
// ============================================================================
DecodeResult StreamingDecoder::decodeMCDPSKFrame(const std::vector<float>& soft_bits,
                                                   CodeRate rate, size_t bytes_per_cw,
                                                   float snr, float cfo, MCDPSKWaveform* demod) {
    DecodeResult result = decodeMCDPSKFrameImpl(soft_bits, rate, bytes_per_cw, snr, cfo, demod);
    result.decoded_mcdpsk = true;
    const IWaveform* demodulated_by = demod ? static_cast<const IWaveform*>(demod) : waveform_.get();
    if (result.success && demodulated_by) {
        // The frame's own constellation. The M-FSK handshake frame is 16-FSK whatever the waveform
        // is set to (the receiver tries the span both ways): reported as the waveform's DBPSK, its
        // physical was read as a DPSK control frame's payload, which has no span level, and a
        // CONNECT at -10 dB carried no channel SNR to the connect pick (2026-12-11).
        static_assert(protocol::v2::kHandshakeMfskTones == 16, "the M-FSK handshake frame is 16-FSK");
        const Modulation mod =
            result.handshake_mfsk ? Modulation::MFSK16 : demodulated_by->getModulation();
        result.decoded_mcdpsk_mod = mod;
        last_mc_dpsk_rx_modulation_.store(static_cast<int>(mod), std::memory_order_relaxed);
    }
    return result;
}

void StreamingDecoder::readMcDpskFrameFading(FadingEvidence& out) const {
    if (!waveform_) return;
    // The frame's own fading measurement: the waveform's terms from its last demodulation, this
    // frame's (a read: nothing latches here).
    float frequency = NAN, temporal = NAN;
    if (waveform_->getFadingComponents(frequency, temporal) &&
        (std::isfinite(frequency) || std::isfinite(temporal))) {
        out.measured = true;
        out.index = waveform_->getFadingIndex();
        out.frequency = frequency;
        out.temporal = temporal;
        // The temporal term's significance and its design-channel triple, from the same
        // demodulation (INV-MCDPSK-TEMPORAL-Z-001); fading_cfar::classify reads them.
        IWaveform::TemporalFadingZ tz;
        if (waveform_->getTemporalFadingZ(tz)) {
            out.temporal_z = tz.z;
            out.temporal_z_design = tz.design;
            out.temporal_z_design_sd = tz.design_sd;
            out.temporal_z_design_skew = tz.design_skew;
        }
    }
}

void StreamingDecoder::reportFailedMcDpskFrame(int modulation) {
    if (!frame_failed_callback_) return;
    DecodeResult failed;
    failed.success = false;
    failed.decoded_mcdpsk = true;
    failed.cfo_hz = sync_cfo_;
    failed.sync_correlation = sync_correlation_;
    if (modulation >= 0) {
        failed.decoded_mcdpsk_mod = static_cast<Modulation>(modulation);
        readMcDpskFrameFading(failed.frame_fading);
    }
    frame_failed_callback_(failed);
}

// MC-DPSK frames decode sequentially (no frame interleaving). A tracked frame that fails is decoded
// again from the same demodulation's untracked soft bits: the residual tracker can never cost a
// frame.
DecodeResult StreamingDecoder::decodeMcDpskFrameWithUntrackedFallback(
    const std::vector<float>& soft_bits, CodeRate rate, size_t bytes_per_cw, float snr, float cfo) {
    DecodeResult tracked = decodeMCDPSKFrame(soft_bits, rate, bytes_per_cw, snr, cfo);
    // Residual-tracker no-harm guarantee: if the tracked frame fails, decode the untracked
    // soft bits of the SAME demodulation (present only when a correction was applied).
    if (!tracked.success) {
        if (auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get())) {
            const auto untracked = mc->takeUntrackedSoftBits();
            if (untracked.size() == soft_bits.size()) {
                HypothesisAttempt attempt(hypotheses_, Hypothesis::McUntracked);
                DecodeResult plain = decodeMCDPSKFrame(untracked, rate, bytes_per_cw, snr, cfo);
                attempt.decodedIf(plain.success);
                if (plain.success) {
                    LOG_MODEM(INFO, "[%s] MC-DPSK: tracked frame failed, untracked decode OK "
                                    "(residual tracker overruled by LDPC)",
                              log_prefix_.c_str());
                    return plain;
                }
            }
        }
        // The header codeword decoded (a real frame), the rest did not: lost.
        if (tracked.codewords_ok > 0 && waveform_) {
            noteMcDpskFrameLost(static_cast<int>(waveform_->getModulation()));
        }
    }
    return tracked;
}

bool StreamingDecoder::mcDpskCw0IsFrameHeader(const std::vector<float>& soft_bits,
                                              CodeRate rate) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (soft_bits.size() < LDPC_BLOCK) {
        return false;
    }
    std::vector<float> cw0(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
    frame_decoder_.codec_->setRate(rate);
    auto [ok, data] = frame_decoder_.codec_->decode(cw0);
    return ok && data.size() >= 2 &&
           ((v2::startsWithMagic(data)) ||
            (data[0] == v2::kWhitenedMagic0 && data[1] == v2::kWhitenedMagic1));
}

// A one-codeword frame (a control frame, the handshake's) keyed at another rung of the session's
// ladder: demodulate the first codeword at each other rung; on a frame header, leave the waveform at
// that rung with its soft bits in soft_bits and return true. Otherwise restore the configured rung and
// its demodulation (the false-lock test, the PING decision and the metrics downstream see what they
// saw before) and return false.
bool StreamingDecoder::decodeMcDpskFrameAtOtherRung(const std::vector<float>& frame_buffer,
                                                    float decode_cfo,
                                                    std::vector<float>& soft_bits,
                                                    float* step_cfo_used,
                                                    uint32_t* credit_on_crc) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty()) return false;
    if (mcDpskCw0IsFrameHeader(soft_bits, code_rate_)) return true;
    // Accepted on a header (one LDPC codeword), not the frame's CRC: credited when the frame decodes.
    HypothesisAttempt attempt(hypotheses_, Hypothesis::McOtherRung);
    auto kept = [&]() {
        attempt.accept();
        if (credit_on_crc) *credit_on_crc |= 1u << static_cast<unsigned>(Hypothesis::McOtherRung);
    };
    const Modulation configured = mc->getModulation();
    const SampleSpan frame(frame_buffer.data(), frame_buffer.size());
    uint32_t& tried = mcDpskTriedForFrame();
    bool moved = false;  // the waveform left the configured rung or CFO
    const auto& rungs = protocol::connection_policy::kMcDpskRungModulations;
    for (size_t ri = 0; ri < std::size(rungs); ++ri) {
        const Modulation alt = rungs[ri];
        const uint32_t held_bit = 1u << (kMcTriedHeldHeaderShift + ri);
        if (alt == configured || (tried & held_bit) != 0) {
            continue;
        }
        mc->configure(alt, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        moved = true;
        if (!processWaveformForCodewords(frame, 1)) {
            continue;
        }
        std::vector<float> alt_bits = mc->getSoftBits();
        // Decided once the slice held this rung's whole first codeword (the header).
        if (alt_bits.size() >= v2::LDPC_CODEWORD_BITS) tried |= held_bit;
        if (mcDpskCw0IsFrameHeader(alt_bits, code_rate_)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK first frame decodes at %s (configured %s): "
                      "the sender changed constellation",
                      log_prefix_.c_str(), modulationToString(alt),
                      modulationToString(configured));
            soft_bits = std::move(alt_bits);
            kept();
            return true;
        }
    }
    // INV-CFO-007: no header at the held CFO, and the frame's own chirp read a CFO the tracker did
    // not take - each rung once more at that reading. The caller adopts the step only when the
    // frame then decodes (its header is a codeword, not yet the frame's CRC).
    // A one-codeword frame fits the first slice stage, so the header is looked for at the
    // hypothesis once per frame (bit 31 of the frame's tried set).
    constexpr uint32_t kHeaderTriedBit = 1u << 31;
    if (const float step_cfo = mcDpskCfoStepHypothesisHz(decode_cfo);
        step_cfo_used != nullptr && std::isfinite(step_cfo) &&
        (tried & kHeaderTriedBit) == 0) {
        tried |= kHeaderTriedBit;
        ++cfo_step_redecodes_;
        for (const Modulation alt : protocol::connection_policy::kMcDpskRungModulations) {
            mc->configure(alt, code_rate_);
            mc->setFrequencyOffset(step_cfo);
            moved = true;
            if (!processWaveformForCodewords(frame, 1)) {
                continue;
            }
            std::vector<float> step_bits = mc->getSoftBits();
            if (mcDpskCw0IsFrameHeader(step_bits, code_rate_)) {
                LOG_MODEM(INFO, "[%s] MC-DPSK frame header at %s at its chirp's CFO %.2f Hz (held at "
                          "%.2f Hz): CFO-step hypothesis, the frame's decode decides",
                          log_prefix_.c_str(), modulationToString(alt), step_cfo, decode_cfo);
                soft_bits = std::move(step_bits);
                *step_cfo_used = step_cfo;
                kept();
                return true;
            }
        }
    }
    if (!moved) {
        attempt.cancel();  // every hypothesis already decided for this frame: nothing demodulated
        return false;
    }
    mc->configure(configured, code_rate_);
    mc->setFrequencyOffset(decode_cfo);
    processWaveformForCodewords(frame, 1);
    soft_bits = mc->getSoftBits();
    return false;
}

uint32_t& StreamingDecoder::mcDpskTriedForFrame() {
    const size_t frame_key = static_cast<size_t>(current_frame_stream_pos_);
    if (mc_step_tried_sync_abs_ != frame_key) {
        mc_step_tried_sync_abs_ = frame_key;
        mc_step_tried_rungs_ = 0;
    }
    return mc_step_tried_rungs_;
}

bool StreamingDecoder::mcDpskFirstFrameLostWithData(const std::vector<float>& frame_buffer,
                                                    const std::vector<float>& soft_bits,
                                                    size_t frame_sync_abs) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty() || mcDpskCw0IsFrameHeader(soft_bits, code_rate_)) {
        return false;
    }

    // Loss evidence for the rate controller, but only for a burst that carried data: the data
    // section must read above this burst's own inter-chirp noise (a bare PING chirp, or a sync on
    // noise, reads as noise there). Same test as the continuation's burst-tail check.
    const size_t data_start = static_cast<size_t>(
        std::max(0, mc->getMinSamplesForCWCount(1) - mc->getDataOnlySamplesForCWCount(1)));
    if (frame_buffer.size() <= data_start + 200) return false;
    const std::span<const float> data(frame_buffer.data() + data_start,
                                      frame_buffer.size() - data_start);
    const in_band::Power window = in_band::spanPower(data, in_band::kFillSamples);
    const double window_power = window.mean;
    const size_t measured = window.samples;
    // The first frame's OWN data span at the configured rung (the window may run on over the
    // burst's next frames): its in-band SNR says whether it failed for lack of signal.
    const size_t frame_data = std::min<size_t>(
        measured, static_cast<size_t>(std::max(0, mc->getDataOnlySamplesForCompactFrame(
                      mcDpskCompactCodewords()))));
    const double frame_power =
        in_band::spanPower(data.first(in_band::kFillSamples + frame_data), in_band::kFillSamples).mean;
    bool carried = false;
    mc_lost_first_frame_strong_ = true;
    if (!(sync_noise_ref_rms_ > 0.0f) || sync_noise_ref_samples_ == 0) {
        // The inter-chirp gap read digital silence (no noise reference): any energy is signal (the
        // only absolute test, INV-RX-LEVEL-001; mcDpskMfskLookaheadWanted reads it the same way),
        // and a frame over silence did not fail for lack of signal.
        carried = window_power > 0.0;
    } else {
        const double noise_power =
            static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
        carried = mcDpskBurstProvenByChirp() ||
                  !frame_policy::inBandPowerReadsAsNoise(window_power, measured, noise_power,
                                                         sync_noise_ref_samples_,
                                                         in_band::noiseBandwidthHz(), 48000.0);
        // In-band SNR of the frame's own span: (P - N) / N. Every MC-DPSK rung decodes from <= -3 dB
        // (DQPSK, the top one); a frame that failed at >= 0 dB was not a fade of our frame.
        mc_lost_first_frame_strong_ = frame_power - noise_power >= kLostFirstFrameStrongSnr * noise_power;
    }
    // One report per reception: a lost first frame is decoded again by the fixed-CONNECT pass.
    if (carried && frame_sync_abs != mc_first_frame_loss_reported_abs_) {
        mc_first_frame_loss_reported_abs_ = frame_sync_abs;
        noteMcDpskFrameLost(-1);
    }
    return carried;
}

bool StreamingDecoder::lockIsMcDpskFrameForThisRole(size_t frame_sync_abs) const {
    if (!dual_listen_listener_.load(std::memory_order_relaxed)) return true;
    return mc_lock_training_visible_ && mc_lock_training_judged_abs_ == frame_sync_abs;
}

bool StreamingDecoder::continueMcDpskCompactBurstAfterLostFirstFrame(size_t frame_sync_abs,
                                                                     float decode_cfo,
                                                                     size_t resume_pos,
                                                                     size_t resume_abs) {
    // A monitor scout's seed candidate (BUG-MONITOR-MCDPSK-NO-JOIN) is a compact DATA frame proven
    // by its converged codeword and frame shape, demodulated at its own rung and geometry: the two
    // lost-frame tests below (is this lock our burst at all?) are answered.
    const bool candidate = std::exchange(mc_monitor_candidate_frame_, false);
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || !mcDpskCompactActive()) {
        return false;
    }
    // A dual-listen listener's lock is ambiguous: every OFDM anchor of the session carries the
    // MC-DPSK dual chirp, and an anchor faded past its LTS pair passes the anchor test
    // (connectedLockIsOfdmAnchor). There a lost frame is a burst of ours only if its MC-DPSK training
    // showed; otherwise the continuation held the search for the window's frames and hid the robust
    // frame behind it (TNC Good 5 dB: a DISCONNECT 8 s behind a faded OFDM DISCONNECT,
    // BUG-LISTENER-CONTINUES-FADED-ANCHOR). A primary's lock in an MC-DPSK session is the peer's burst.
    if (!candidate && !lockIsMcDpskFrameForThisRole(frame_sync_abs)) {
        return false;
    }
    // A first frame that failed with its own span strong in-band (an OFDM frame's dual chirp on this
    // decoder, interference) is not a fade of a burst of ours: no continuation, no delayed search.
    if (!candidate && mc_lost_first_frame_strong_) return false;
    // The frame was demodulated at the configured rung (the retry restored it): the burst's other
    // frames sit at that rung's fixed positions. A sender on another rung puts noise or another
    // frame there; the continuation's CRC and burst-tail test end it.
    const int codewords = mcDpskCompactCodewords();
    // The session's rung: the last pass over a lost first frame is the fixed-CONNECT attempt, which
    // holds the waveform at the handshake profile (DBPSK) until it returns.
    const Modulation rung = mc_handshake_profile_frame_ ? mc_handshake_saved_waveform_mod_
                                                        : mc->getModulation();
    const int window = static_cast<int>(protocol::connection_policy::mcDpskWindowSizeForTiming(
        protocol::connection_policy::mcDpskFrameTiming(rung, mc_dpsk_config_.num_carriers,
                                                      mc_dpsk_config_.samples_per_symbol, codewords)));
    if (window <= 1) return false;
    const size_t consumed = static_cast<size_t>(mc->getCompactFrameSamplesAt(rung, codewords));
    size_t next_pos = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        next_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    }
    const size_t next_abs = frame_sync_abs + consumed;
    // Listen-before-ACK: the rest of the window may still be on the air.
    publishMcDpskCompactAirEnd(true, next_abs,
                               static_cast<size_t>(mc->getCompactDataSamplesAt(rung, codewords)),
                               window - 1);
    pending_total_cw_ = 0;
    // next_slot_proven=false: no flag says a frame follows, so the burst-tail test decides each slot.
    startMCDPSKBurstContinuation(next_pos, next_abs, sync_snr_, decode_cfo, /*next_slot_proven=*/false);
    // Until a slot decodes (which proves the burst and clears this), the search would resume just
    // past the lost frame's training: a burst that was not one hides no chirp from the search.
    mc_burst_compact_fail_pos_ = resume_pos;
    mc_burst_compact_fail_abs_ = resume_abs;
    mc_burst_compact_window_ = window;
    LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame lost at %s: continuing the burst at its fixed "
                    "positions (window %d)",
              log_prefix_.c_str(), modulationToString(rung), window);
    return true;
}

float StreamingDecoder::mcDpskCfoStepHypothesisHz(float decode_cfo) const {
    const float step = sync_cfo_step_hypothesis_hz_;
    if (!connected_ || mode_ != protocol::WaveformMode::MC_DPSK || !std::isfinite(step) ||
        !std::isfinite(decode_cfo) || step == decode_cfo) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return step;
}

// INV-CFO-007, BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND: a continuation frame carries no chirp of
// its own; its hypothesis is its burst's chirp reading. Demodulated again from the state it started
// from: the differential reference and the mix's phase are the previous frame's, only the mix's
// frequency changes (one symbol transition keeps the old error, a turbo codeword absorbs it).
bool StreamingDecoder::retryMcDpskContinuationAtCfoStep(
    const std::vector<float>& window, int codewords,
    const MultiCarrierDPSKDemodulator::ContinuationState& before,
    protocol::mcdpsk_frame::DecodeResult& decoded) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    const float step_cfo = mc_burst_step_cfo_hz_;
    if (!mc || !std::isfinite(step_cfo)) return false;
    HypothesisAttempt attempt(hypotheses_, Hypothesis::McContinuationStep);
    ++cfo_step_redecodes_;
    const auto after_first_attempt = mc->continuationState();
    mc->restoreContinuation(before, step_cfo);
    if (mc->processDataOnly(SampleSpan(window.data(), window.size()))) {
        const auto soft = mc->getSoftBits();
        auto step_decoded = decodeMcDpskCompactFrame(soft, codewords, mc->getModulation(), nullptr);
        if (step_decoded.ok) {
            attempt.decoded();
            adoptCrcProvenCfoStep(step_cfo, mc_burst_cfo_, "MC-DPSK burst frame", "chirp");
            mc_burst_cfo_ = step_cfo;
            mc_burst_step_cfo_hz_ = std::numeric_limits<float>::quiet_NaN();
            decoded = std::move(step_decoded);
            return true;
        }
    }
    LOG_MODEM(INFO, "[%s] CFO-step hypothesis: MC-DPSK burst frame %d failed at %.2f Hz and at its "
              "burst's chirp reading %.2f Hz: no step",
              log_prefix_.c_str(), mc_burst_frames_decoded_ + 1, mc_burst_cfo_, step_cfo);
    // The burst goes on from where the first attempt left it.
    mc->restoreContinuation(after_first_attempt, after_first_attempt.cfo_hz);
    return false;
}

// ─────────────── Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp) ───────────────

bool StreamingDecoder::mcDpskCompactActive() const {
    if (!connected_ || mode_ != protocol::WaveformMode::MC_DPSK) return false;
    if (mcDpskSessionAddressed()) return true;
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    return monitor_seed_book_ != nullptr;
}

protocol::mcdpsk_frame::DecodeResult StreamingDecoder::decodeMcDpskCompactFrame(
    std::span<const float> soft, int codewords, Modulation mod,
    std::vector<McDpskSeedCandidate>* candidates) {
    if (mcDpskSessionAddressed()) {
        return protocol::mcdpsk_frame::decode(soft, codewords, code_rate_, mod,
                                              mc_compact_peer_hash_.load(),
                                              mc_compact_local_hash_.load());
    }
    std::shared_ptr<MonitorSeedBook> book;
    {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        book = monitor_seed_book_;
    }
    if (!book) return {};
    mc_seed_search_decodes_.fetch_add(1, std::memory_order_relaxed);
    // The book keeps every direction in the OFDM seed space (ofdmSeedOfMcDpskSeed).
    bool solve = false;
    std::vector<protocol::mcdpsk_frame::SeedHypothesis> hyps;
    for (const auto& h : book->hypotheses(solve)) {
        hyps.push_back({protocol::ofdm_frame::mcDpskSeedOfOfdmSeed(h.seed), h.src_hash, h.dst_hash});
    }
    // The CPU bound: past it, a frame is decoded against the known seeds only (the first frame
    // counts the skip, decodeMcDpskCompactFirstFrame).
    if (solve && !book->mcDpskSolveAllowed()) solve = false;
    auto r = protocol::mcdpsk_frame::decodeSeedSearch(
        soft, codewords, code_rate_, mod,
        std::span<const protocol::mcdpsk_frame::SeedHypothesis>(hyps.data(), hyps.size()), solve);
    if (r.candidate) {
        McDpskSeedCandidate c{r.candidate_seed, std::move(r.candidate_info), codewords, mod};
        if (candidates) {
            candidates->push_back(std::move(c));
        } else {
            std::vector<McDpskSeedCandidate> one;
            one.push_back(std::move(c));
            reportMcDpskSeedCandidates(one);
        }
    }
    return std::move(r.decoded);
}

std::optional<std::pair<Modulation, int>> StreamingDecoder::reportMcDpskSeedCandidates(
    std::vector<McDpskSeedCandidate>& candidates) {
    if (candidates.empty()) return std::nullopt;
    std::shared_ptr<MonitorSeedBook> book;
    {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        book = monitor_seed_book_;
    }
    if (!book) return std::nullopt;
    const uint32_t seed = candidates.front().mcdpsk_seed;
    const bool agree = std::all_of(candidates.begin(), candidates.end(),
                                   [&](const McDpskSeedCandidate& c) { return c.mcdpsk_seed == seed; });
    if (!agree) {
        book->noteMcDpskAmbiguous();
        LOG_MODEM(DEBUG, "[%s] MC-DPSK seed candidates of one chirp disagree (%zu): none reported",
                  log_prefix_.c_str(), candidates.size());
        candidates.clear();
        return std::nullopt;
    }
    McDpskSeedCandidate& c = candidates.front();
    const auto agreed = std::make_pair(c.modulation, c.codewords);
    MonitorSeedBook::Candidate out;
    out.mcdpsk = true;
    out.seed = protocol::ofdm_frame::ofdmSeedOfMcDpskSeed(c.mcdpsk_seed);
    namespace mcl = protocol::mcdpsk_frame::layout;
    out.header.flags = c.info.size() > mcl::kFlags ? c.info[mcl::kFlags] : 0;
    out.header.seq = c.info.size() > mcl::kSeq + 1 ? protocol::mcdpsk_frame::headerSeq(c.info.data()) : 0;
    out.header.length = c.info.size() > mcl::kLength ? c.info[mcl::kLength] : 0;
    out.info = std::move(c.info);
    out.rate = code_rate_;
    out.cw_count = c.codewords;
    out.modulation = c.modulation;
    out.waveform = protocol::WaveformMode::MC_DPSK;
    out.snr_db = sync_snr_;
    out.cfo_hz = sync_cfo_;
    book->reportCandidate(std::move(out));
    candidates.clear();
    return agreed;
}

int StreamingDecoder::mcDpskCompactCodewords() const {
    return v2::sanitizeFixedFrameCodewords(fixed_frame_codewords_);
}

std::vector<int> StreamingDecoder::mcDpskCompactCodewordHypotheses() const {
    // The session's geometry first, then every other MC-DPSK ladder geometry at this baud.
    std::vector<int> cws{mcDpskCompactCodewords()};
    for (const auto id : {protocol::LadderRungId::ROBUST_MID, protocol::LadderRungId::ROBUST}) {
        const int cw = v2::sanitizeFixedFrameCodewords(
            protocol::connection_policy::ladderRungForId(id).cw_count);
        if (std::find(cws.begin(), cws.end(), cw) == cws.end()) cws.push_back(cw);
    }
    return cws;
}

// Whether a burst's failed first frame may be a 16-FSK frame the DPSK-sized window cut short: the
// configured rung has 16-FSK below it, the window is shorter than a 16-FSK frame, and the data
// section reads above this burst's own inter-chirp noise (a bare chirp or a sync on noise does not).
bool StreamingDecoder::mcDpskMfskLookaheadWanted(const std::vector<float>& frame_buffer) const {
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mc || !connected_ || mode_ != protocol::WaveformMode::MC_DPSK ||
        protocol::connection_policy::mcDpskRungBelow(mc->getModulation()) != Modulation::MFSK16 ||
        mc->getModulation() == Modulation::MFSK16) {
        return false;
    }
    const size_t mfsk_span = static_cast<size_t>(
        mc->getCompactFrameSamplesAt(Modulation::MFSK16, mcDpskCompactCodewords()));
    if (frame_buffer.size() >= mfsk_span) {
        return false;
    }
    // A sender drops into 16-FSK only after its peer went silent - its second silent timeout in a row
    // (Connection::maybeFallBackMcDpskRungOnTimeout), a TURN_REQUEST retry that then becomes the
    // sender (BUG-LISTENER-MFSK-LOOKAHEAD-AFTER-TURNOVER: on a dual-listen listener too) - or on
    // this receiver's command, which configures this waveform to 16-FSK first. Before two consecutive burst starts failed here no 16-FSK frame
    // can be on the air: a first frame lost in a fade must not wait ~5 s more for a 16-FSK span (GUI
    // ITU Good 3 dB: 18 such waits in a 4 KB transfer, 1078 s vs main's 877).
    if (mc_first_frame_failures_in_row_ < 2) {
        return false;
    }
    if (mcDpskBurstProvenByChirp()) {
        return true;
    }
    const size_t data_start = static_cast<size_t>(
        std::max(0, mc->getMinSamplesForCWCount(1) - mc->getDataOnlySamplesForCWCount(1)));
    if (frame_buffer.size() <= data_start + 200) {
        return false;
    }
    const in_band::Power window = in_band::spanPower(
        std::span<const float>(frame_buffer.data() + data_start, frame_buffer.size() - data_start),
        in_band::kFillSamples);
    const double window_power = window.mean;
    const size_t measured = window.samples;
    if (!(sync_noise_ref_rms_ > 0.0f) || sync_noise_ref_samples_ == 0) {
        // The inter-chirp gap read digital silence (no noise reference): any energy is signal.
        return window_power > 0.0;
    }
    const double noise_power =
        static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
    return !frame_policy::inBandPowerReadsAsNoise(window_power, measured, noise_power,
                                                  sync_noise_ref_samples_, in_band::noiseBandwidthHz(), 48000.0);
}

std::vector<size_t> StreamingDecoder::mcDpskFirstFrameStages(size_t longest) const {
    std::vector<size_t> stages;
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mc || !mcDpskCompactActive() || mc_mfsk_lookahead_pending_) {
        return stages;
    }
    for (const int len : {mc->getMinSamplesForCWCount(1),
                          mc->getMinSamplesForCompactFrame(mcDpskCompactCodewords())}) {
        const size_t n = static_cast<size_t>(std::max(0, len));
        if (n > 0 && n < longest && (stages.empty() || n > stages.back())) {
            stages.push_back(n);
        }
    }
    return stages;
}

size_t StreamingDecoder::mcDpskControlPeekSamples() const {
    const size_t full = mcDpskFullFirstFrameSamples();
    const auto stages = mcDpskFirstFrameStages(full);
    const size_t stage = mcDpskStageIndex();
    return stage < stages.size() ? stages[stage] : full;
}

size_t StreamingDecoder::mcDpskFullFirstFrameSamples() const {
    if (mcDpskCompactActive()) {
        if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
            // Long enough for the longest frame the peer may send at any rung above 16-FSK, at
            // every geometry hypothesis (16-FSK-F's half-length frame is a few symbols longer than
            // a DBPSK frame; DQPSK's is shorter). A 16-FSK frame (the bottom rung) is about twice as
            // long; the decoder waits for it only after the frame failed at every other rung with
            // energy in its data section (mc_mfsk_lookahead_pending_), so no faster frame waits
            // longer.
            int longest = 0;
            for (const int cw : mcDpskCompactCodewordHypotheses()) {
                for (const Modulation m : protocol::connection_policy::kMcDpskRungModulations) {
                    if (m == Modulation::MFSK16) continue;
                    longest = std::max(longest, mc->getCompactFrameSamplesAt(m, cw));
                }
            }
            // A frame at the configured rung itself: 16-FSK's is the longest (a receiver commanded
            // to 16-FSK that peeked a 4-codeword DBPSK span, 324 symbols, at 486-symbol 16-FSK
            // frames would lose every one).
            longest = std::max(longest, mc->getMinSamplesForCompactFrame(mcDpskCompactCodewords()));
            if (mc_mfsk_lookahead_pending_) {
                longest = std::max(longest, mc->getCompactFrameSamplesAt(Modulation::MFSK16,
                                                                         mcDpskCompactCodewords()));
            }
            return static_cast<size_t>(longest);
        }
    }
    return waveform_ ? static_cast<size_t>(waveform_->getMinSamplesForControlFrame()) : 0;
}

McDpskDataCombiner::Geometry StreamingDecoder::mcDpskCombinerGeometry() const {
    McDpskDataCombiner::Geometry g;
    g.codewords = mcDpskCompactCodewords();
    g.rate = code_rate_;
    g.modulation = waveform_ ? waveform_->getModulation() : Modulation::DBPSK;
    // The direction the frame travelled: the peer sent it to us (mcdpsk_frame::decode's order).
    g.src_hash = mc_compact_peer_hash_.load();
    g.dst_hash = mc_compact_local_hash_.load();
    return g;
}

std::optional<Bytes> StreamingDecoder::recoverMcDpskDataFrame(const std::vector<float>& soft,
                                                              uint64_t stream_pos) {
    // The combiner matches receptions under the session's seed: a monitor scout has none.
    if (!mcDpskSessionAddressed()) return std::nullopt;
    if (mc_data_combiner_clear_requested_.exchange(false, std::memory_order_acq_rel)) {
        mc_data_combiner_.clear();
    }
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    // Not during the fixed-CONNECT pass: the waveform is at the handshake profile, so its reading of
    // a data frame is not at the session's rung (it would evict the reception's real copy).
    if (!mc || !connected_ || mc_handshake_profile_frame_) return std::nullopt;
    const auto g = mcDpskCombinerGeometry();
    if (g.src_hash == 0 || g.dst_hash == 0) return std::nullopt;
    HypothesisAttempt attempt(hypotheses_, Hypothesis::McDataCombine);  // a failed frame offered
    const auto out = mc_data_combiner_.onFailed(g, soft, mc->lastDataMfskObservation(), stream_pos);
    attempt.decodedIf(out.ok);
    if (!out.ok) {
        if (out.stored) {
            LOG_MODEM(INFO, "[%s] MC-DPSK DATA frame held for combining (%s, best match z=%.1f, %zu held)",
                      log_prefix_.c_str(), out.joined ? "with copies of it" : "alone", out.z,
                      mc_data_combiner_.heldCopies());
        }
        return std::nullopt;
    }
    LOG_MODEM(INFO, "[%s] MC-DPSK DATA frame decoded by combining %d copies (+%.1f dB, z=%.1f)",
              log_prefix_.c_str(), out.copies,
              10.0 * std::log10(static_cast<double>(std::max(1, out.copies))), out.z);
    return out.v2_frame;
}

DecodeResult StreamingDecoder::makeMcDpskCompactResult(Bytes v2_frame, float snr_db,
                                                       float cfo_hz) {
    if (mc_data_combiner_clear_requested_.exchange(false, std::memory_order_acq_rel)) {
        mc_data_combiner_.clear();
    }
    // Held copies of this frame are done.
    mc_data_combiner_.noteDecoded(mcDpskCombinerGeometry(), v2_frame, current_frame_stream_pos_);
    DecodeResult result;
    result.success = true;
    result.frame_data = std::move(v2_frame);
    result.frame_type = v2::FrameType::DATA;
    result.codewords_ok = mcDpskCompactCodewords();
    result.codewords_failed = 0;
    result.snr_db = snr_db;
    result.snr_source = SNRSource::SYNC_QUALITY;
    result.sync_quality_db = snr_db;
    result.cfo_hz = cfo_hz;
    // The callers route the frame's measured SNR (populateDecodeMetrics, MCDPSK_IN_BAND) before
    // delivering it. The rung is the waveform's at return: a first frame that decoded at another
    // rung leaves the waveform configured at it.
    result.decoded_mcdpsk = true;
    if (waveform_) {
        result.decoded_mcdpsk_mod = waveform_->getModulation();
        last_mc_dpsk_rx_modulation_.store(static_cast<int>(waveform_->getModulation()),
                                          std::memory_order_relaxed);
    }
    return result;
}

void StreamingDecoder::measureMcDpskFirstFramePayload(const std::vector<float>& frame_buffer,
                                                      int codewords) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc) return;
    // The decode window holds the longest hypothesis's span: a frame of another geometry, and the
    // burst's next frames. Measured over all of it, a first frame re-demodulated at another rung
    // read its successor's level into its own (CTest StreamingMCDPSK: 18.6 dB where its own span
    // reads 20.6, the next frame 6 dB down). A span the window does not hold measures nothing.
    const size_t start = mc->framePreambleSamples();
    const int data = mc->getDataOnlySamplesForCompactFrame(codewords);
    if (data <= 0 || start + static_cast<size_t>(data) > frame_buffer.size()) {
        mc->measurePayloadSpan(SampleSpan());
        return;
    }
    mc->measurePayloadSpan(SampleSpan(frame_buffer.data() + start, static_cast<size_t>(data)));
}

std::optional<DecodeResult> StreamingDecoder::decodeMcDpskCompactFirstFrame(
    const std::vector<float>& frame_buffer, float decode_cfo, std::vector<float>& soft_bits) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty()) {
        return std::nullopt;
    }
    const int configured_cw = mcDpskCompactCodewords();
    // A monitor scout's seed candidates over every hypothesis of this chirp (judged together:
    // reportMcDpskSeedCandidates). A station never fills it.
    std::vector<McDpskSeedCandidate> seed_candidates;
    if (!mcDpskSessionAddressed()) {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        if (monitor_seed_book_ && !monitor_seed_book_->mcDpskSolveAllowed() &&
            mc_solve_skip_counted_sync_ != sync_position_ + 1) {
            mc_solve_skip_counted_sync_ = sync_position_ + 1;  // once a chirp, not once a stage
            monitor_seed_book_->noteMcDpskSolveSkipped();
        }
    }
    // The frame sizes the peer may send (BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD): the session's, and
    // the other MC-DPSK ladder geometries'. A sender whose OFDM burst went unacknowledged falls back
    // to the follow's down target (ROBUST_MID: 3 codewords) whatever its MC-DPSK geometry was
    // before; a receiver that never decoded that OFDM burst still listens at the session's
    // geometry (Robust: 4 codewords), so it tries both (on one session-geometry hypothesis alone
    // GUI ITU Good 5 dB seed 49 heard 13 resends, 22 s each, every one a chirp at 20 dB, no decode).
    const auto codeword_hypotheses = mcDpskCompactCodewordHypotheses();
    auto attempt = [&](const std::vector<float>& bits, int& decoded_cw) {
        for (size_t k = 0; k < codeword_hypotheses.size(); ++k) {
            const int cw = codeword_hypotheses[k];
            std::optional<HypothesisAttempt> alt_cw;  // the ledger: a geometry not the session's
            if (cw != configured_cw) alt_cw.emplace(hypotheses_, Hypothesis::McCompactAltCodewords);
            auto d = decodeMcDpskCompactFrame(bits, cw, mc->getModulation(), &seed_candidates);
            if (d.ok) {
                if (alt_cw) alt_cw->decoded();
                decoded_cw = cw;
                return d;
            }
        }
        return protocol::mcdpsk_frame::DecodeResult{};
    };
    // A frame of another geometry: the burst continues at it, and the protocol follows the peer.
    auto adoptGeometry = [&](int cw) {
        if (cw == configured_cw) return;
        LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame is %d codewords (session %d): the "
                  "sender changed geometry", log_prefix_.c_str(), cw, configured_cw);
        setFixedFrameCodewords(cw);
        if (mc_dpsk_geometry_callback_) mc_dpsk_geometry_callback_(cw);
    };
    int decoded_cw = configured_cw;
    auto decoded = attempt(soft_bits, decoded_cw);
    if (decoded.ok) {
        adoptGeometry(decoded_cw);
        measureMcDpskFirstFramePayload(frame_buffer, decoded_cw);
        return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, sync_cfo_);
    }
    const Modulation configured = mc->getModulation();
    const SampleSpan frame(frame_buffer.data(), frame_buffer.size());
    uint32_t& tried = mcDpskTriedForFrame();
    bool moved = false;  // the waveform left the configured rung or CFO
    // A rung's compact frame decodes only from a slice that holds it (training + reference + its
    // data symbols: one symbol short leaves fewer LLRs than the frame's air bits, and
    // mcdpsk_frame::decode refuses), so a rung whose frame fits at no geometry is not demodulated,
    // and one that fits at every geometry is decided for the frame.
    auto fits = [&](Modulation m, int cw) {
        return frame_buffer.size() >=
               static_cast<size_t>(std::max(0, mc->getCompactFrameSamplesAt(m, cw)));
    };
    auto holdsEveryGeometry = [&](Modulation m) {
        for (const int cw : codeword_hypotheses) if (!fits(m, cw)) return false;
        return true;
    };
    auto holdsAnyGeometry = [&](Modulation m) {
        for (const int cw : codeword_hypotheses) if (fits(m, cw)) return true;
        return false;
    };
    std::optional<HypothesisAttempt> other_rung;
    other_rung.emplace(hypotheses_, Hypothesis::McCompactOtherRung);
    bool other_rung_tried = false;
    const auto& held_rungs = protocol::connection_policy::kMcDpskRungModulations;
    for (size_t ri = 0; ri < std::size(held_rungs); ++ri) {
        const Modulation alt = held_rungs[ri];
        const uint32_t held_bit = 1u << (kMcTriedHeldCompactShift + ri);
        if (alt == configured || (tried & held_bit) != 0 || !holdsAnyGeometry(alt)) {
            continue;
        }
        const bool decides = holdsEveryGeometry(alt);
        mc->configure(alt, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        moved = true;
        other_rung_tried = true;
        if (!processWaveformForCodewords(frame, 1)) {
            continue;
        }
        if (decides) tried |= held_bit;
        std::vector<float> alt_bits = mc->getSoftBits();
        decoded = attempt(alt_bits, decoded_cw);
        if (decoded.ok) {
            other_rung->decoded();
            LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame decodes at %s (configured %s): "
                      "the sender changed constellation",
                      log_prefix_.c_str(), modulationToString(alt), modulationToString(configured));
            soft_bits = std::move(alt_bits);
            adoptGeometry(decoded_cw);
            measureMcDpskFirstFramePayload(frame_buffer, decoded_cw);
            return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, sync_cfo_);
        }
    }
    // INV-CFO-007 (BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND): the frame failed at the held CFO
    // and its own chirp read a CFO the tracker did not take - inside the 4.8 Hz phantom bound the
    // connected 1 Hz clamp replaced it, beyond it the step rule holds it for a second reading.
    // MC-DPSK has no LTS stage to correct the held value, and on air chirps lock below the trust
    // correlation, so no chirp would ever move it. The frame's timing came from that reading, so a
    // decode at it is the step's proof (the CRC). Asked only once the slice holds the configured
    // rung's whole frame (before that the held attempt at the expected rung proved nothing, and a
    // frame that will decode there must never pay); each rung is then demodulated at the hypothesis
    // once per frame, whatever the slice stage (a rung whose frame does not fit yet waits).
    if (!other_rung_tried) other_rung->cancel();
    other_rung.reset();
    const bool configured_frame_seen =
        frame_buffer.size() >=
        static_cast<size_t>(std::max(0, mc->getCompactFrameSamplesAt(configured, configured_cw)));
    if (const float step_cfo = mcDpskCfoStepHypothesisHz(decode_cfo);
        configured_frame_seen && std::isfinite(step_cfo)) {
        bool counted = false;
        std::optional<HypothesisAttempt> step_attempt;
        const auto& rungs = protocol::connection_policy::kMcDpskRungModulations;
        for (size_t ri = 0; ri < std::size(rungs); ++ri) {
            const Modulation alt = rungs[ri];
            const uint32_t bit = 1u << ri;
            if ((tried & bit) != 0 ||
                frame_buffer.size() <
                    static_cast<size_t>(std::max(0, mc->getCompactFrameSamplesAt(alt, configured_cw)))) {
                continue;
            }
            tried |= bit;
            if (!counted) {
                ++cfo_step_redecodes_;
                counted = true;
                step_attempt.emplace(hypotheses_, Hypothesis::McCompactCfoStep);
            }
            mc->configure(alt, code_rate_);
            mc->setFrequencyOffset(step_cfo);
            moved = true;
            if (!processWaveformForCodewords(frame, 1)) {
                continue;
            }
            std::vector<float> step_bits = mc->getSoftBits();
            decoded = attempt(step_bits, decoded_cw);
            if (decoded.ok) {
                step_attempt->decoded();
                adoptCrcProvenCfoStep(step_cfo, decode_cfo, "MC-DPSK compact first frame",
                                      "chirp");
                soft_bits = std::move(step_bits);
                adoptGeometry(decoded_cw);
                measureMcDpskFirstFramePayload(frame_buffer, decoded_cw);
                return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, step_cfo);
            }
        }
        if (counted) {
            LOG_MODEM(INFO, "[%s] CFO-step hypothesis: MC-DPSK compact first frame failed at %.2f Hz "
                      "and at its chirp's reading %.2f Hz: no step",
                      log_prefix_.c_str(), decode_cfo, step_cfo);
        }
    }
    // Monitor only: no hypothesis decoded, and the chirp's candidates name its rung and geometry.
    if (const auto agreed = reportMcDpskSeedCandidates(seed_candidates)) {
        mc->configure(agreed->first, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        adoptGeometry(agreed->second);
        processWaveformForCodewords(frame, 1);
        soft_bits = mc->getSoftBits();
        mc_monitor_candidate_frame_ = true;
        return std::nullopt;
    }
    if (moved) {
        // Back to the configured rung's reading of the frame (the combiner below and the stages
        // after this one read it); nothing moved, the caller's reading is still the waveform's.
        mc->configure(configured, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        processWaveformForCodewords(frame, 1);
        soft_bits = mc->getSoftBits();
    }
    // INV-MCDPSK-DATA-COMBINE-001: a copy of a frame that failed before (or a resend of one decoded).
    if (auto recovered = recoverMcDpskDataFrame(soft_bits, current_frame_stream_pos_)) {
        measureMcDpskFirstFramePayload(frame_buffer, configured_cw);
        return makeMcDpskCompactResult(std::move(*recovered), sync_snr_, sync_cfo_);
    }
    return std::nullopt;
}

bool StreamingDecoder::mcDpskUpperRungMarginTest(const std::vector<float>& frame_buffer,
                                                  float decode_cfo) {
    // The frame that just decoded, with the measured in-band noise raised by the gap between this
    // rung's decode threshold and the next one's (connection_policy::mcDpskUpMarginDbFor: 3 dB
    // 16-FSK -> 16-FSK-F, 11 dB 16-FSK-F -> DQPSK, 6.02 dB for a DPSK constellation step, whose
    // phase decision distance halves). The noise rides the real, faded signal, so the test needs
    // no channel model.
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty() ||
        (sync_noise_ref_rms_ <= 0.0f && !(mc->lastNoiseVariancePerSample() > 0.0))) {
        return false;
    }
    // In-band noise power P (through the reference FIR, noise bandwidth B = in_band::noiseBandwidthHz)
    // is a one-sided PSD of P/B; white noise of variance v at 48 kHz has PSD v/24000. Adding (f-1)x
    // the PSD: v = (f-1) P 24000/B (the FIR's own B, not a nominal 2900 Hz, which would add
    // 0.46 dB less noise than the margin).
    double inband_power =
        static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
    const double margin_db = static_cast<double>(
        protocol::connection_policy::mcDpskUpMarginDbFor(mc->getModulation()));
    const double total_factor = std::pow(10.0, margin_db / 10.0);  // noise power, all of it
    double sigma =
        std::sqrt((total_factor - 1.0) * inband_power * 24000.0 / in_band::noiseBandwidthHz());
    // The noise this frame itself carried, symbol by symbol (INV-MCDPSK-NOISE-BINS-001): every data
    // symbol gets (f-1) x ITS noise, so each loses exactly the margin - a crash's symbols and the
    // quiet ones alike. The gap's ~60 ms snapshot (the fallback) is the noise between crashes: under
    // atmospheric noise it added too little and stepped up on frames that had no margin.
    const std::vector<double>* levels = mc->lastNoiseLevels();
    const double frame_var = mc->lastNoiseVariancePerSample();
    const size_t data_start = mc->framePreambleSamples();
    const size_t sps = static_cast<size_t>(std::max(1, mc_dpsk_config_.samples_per_symbol));
    const bool shaped = levels && !levels->empty() && frame_var > 0.0;
    if (shaped) {
        inband_power = frame_var * in_band::noiseBandwidthHz() / 24000.0;
        sigma = std::sqrt((total_factor - 1.0) * frame_var);
    }
    auto sigma_at = [&](size_t i) {
        if (!shaped || i < data_start) return sigma;
        const size_t k = (i - data_start) / sps;
        return k < levels->size() ? sigma * std::sqrt((*levels)[k]) : sigma;
    };
    std::vector<float> noisy(frame_buffer);
    for (size_t i = 0; i + 1 < noisy.size(); i += 2) {
        // Box-Muller from SplitMix64 (deterministic, platform-independent).
        auto next_unit = [&]() {
            uint64_t z = (mc_margin_rng_state_ += 0x9E3779B97F4A7C15ull);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            z ^= z >> 31;
            return (static_cast<double>(z >> 11) + 0.5) / 9007199254740992.0;
        };
        const double u1 = next_unit();
        const double u2 = next_unit();
        const double r = std::sqrt(-2.0 * std::log(u1));
        noisy[i] += static_cast<float>(sigma_at(i) * r * std::cos(2.0 * M_PI * u2));
        noisy[i + 1] += static_cast<float>(sigma_at(i + 1) * r * std::sin(2.0 * M_PI * u2));
    }
    MCDPSKWaveform scratch(mc_dpsk_config_);
    scratch.configure(mc->getModulation(), code_rate_);
    scratch.setFrequencyOffset(decode_cfo);
    // (a margin probe: its physical reading is not published)
    scratch.setNoiseReferenceRMS(static_cast<float>(std::sqrt(total_factor * inband_power)), 0.0);
    if (!scratch.process(SampleSpan(noisy.data(), noisy.size()))) {
        return false;
    }
    const auto bits = scratch.getSoftBits();
    return protocol::mcdpsk_frame::decode(bits, mcDpskCompactCodewords(), code_rate_,
                                          mc->getModulation(), mc_compact_peer_hash_.load(),
                                          mc_compact_local_hash_.load()).ok;
}

void StreamingDecoder::deliverMcDpskCompactFirstFrame(DecodeResult result, size_t frame_sync_abs,
                                                      uint32_t gen_at_start) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    populateDecodeMetrics(result, false, sync_cfo_);
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.frames_decoded++;
    }
    stampRxSubstantive();
    result.physical_turn_complete = frame_policy::hasMcDpskTurnEndMarker(
        true, connected_, /*is_mc_dpsk=*/true, result.frame_data);
    if (result.physical_turn_complete) {
        clearProvisionalBurstAirGate();
    }
    const int codewords = mcDpskCompactCodewords();
    const size_t consumed =
        mc ? static_cast<size_t>(mc->getMinSamplesForCompactFrame(codewords)) : 0;
    const int window = mc ? static_cast<int>(protocol::connection_policy::mcDpskWindowSizeForTiming(
                                protocol::connection_policy::mcDpskFrameTiming(
                                    mc->getModulation(), mc_dpsk_config_.num_carriers,
                                    mc_dpsk_config_.samples_per_symbol, codewords)))
                          : 0;
    // Before the frame reaches the protocol (whose ACK may follow at once): the burst's air end.
    publishMcDpskCompactAirEnd(
        mc != nullptr && !result.physical_turn_complete && decodedFrameHasMoreFrag(result),
        frame_sync_abs + consumed,
        mc ? static_cast<size_t>(mc->getDataOnlySamplesForCompactFrame(codewords)) : 0, window - 1);
    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        frame_queue_.push(result);
    }
    captureConstellationSnapshot();  // the GUI's view of this MC-DPSK frame
    if (frame_callback_) {
        frame_callback_(result);
    }
    if (reset_generation_.load(std::memory_order_acquire) != gen_at_start || !mc) {
        return;
    }
    size_t next_pos = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        next_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    }
    const size_t next_abs = frame_sync_abs + consumed;
    pending_total_cw_ = 0;
    LOG_MODEM(INFO, "[%s] MC-DPSK compact frame 1 decoded at %s (%d codewords)%s",
              log_prefix_.c_str(), modulationToString(mc->getModulation()), codewords,
              result.physical_turn_complete ? ", end of turn" : "");
    if (!result.physical_turn_complete && decodedFrameHasMoreFrag(result)) {
        startMCDPSKBurstContinuation(next_pos, next_abs, sync_snr_, sync_cfo_,
                                     /*next_slot_proven=*/true);
        mc_burst_frames_delivered_ = 1;
        mc_burst_compact_fail_pos_ = SIZE_MAX;
        mc_burst_compact_window_ = window;
        return;
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = next_pos;
        sync_controller_.ring_.setSearchFloorLocked(next_abs);
        last_decoded_sync_pos_ = sync_position_;
    }
    state_ = DecoderState::SEARCHING;
}

void StreamingDecoder::restoreMcDpskSessionProfile() {
    mc_handshake_profile_frame_ = false;
    if (auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get())) {
        mc->configure(current_modulation_ != mc_handshake_saved_session_mod_
                          ? current_modulation_
                          : mc_handshake_saved_waveform_mod_,
                      code_rate_);
    }
}

void StreamingDecoder::publishMcDpskCompactAirEnd(bool burst_continues, uint64_t frame_end_abs,
                                                  size_t frame_samples, int frames_left) {
    // Listen-before-ACK geometry for compact MC-DPSK bursts (the counterpart of an OFDM
    // descriptor's declared air end, app.cpp geometric gates): frames have a fixed length and a burst
    // holds at most the sender's window, so while a burst continues its latest possible end is
    // known (the receiver may already hold the next frame: the first frame's look-ahead covers a
    // whole frame at the slowest constellation). An ACK the protocol raises mid-burst (a
    // re-ACK for a duplicate, a hole) then waits instead of keying over the sender's remaining
    // frames - on a half-duplex rig it would be unheard and blank this receiver's own reception.
    // The end-of-turn frame's synchronous ACK replaces any held one.
    const uint64_t left = static_cast<uint64_t>(std::max(0, frames_left));
    burst_air_end_abs_.store(
        (burst_continues && left > 0) ? frame_end_abs + left * frame_samples : 0,
        std::memory_order_relaxed);
}

void StreamingDecoder::finishMCDPSKCompactBurst() {
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    // BUG-MCDPSK-TAIL-LOST-NO-ACK: the burst delivered frames but not the one that ends the turn.
    // The protocol answers the frames it holds, the lost one a hole in the bitmap, instead of the
    // sender's timeout resending them - but only once the sender cannot still be keyed: a burst
    // holds at most the window's frames, so its latest end is the slot this exit stopped at plus
    // the window's slots left (an exit on a slot read as noise may have misread a faded frame).
    // An ACK keyed before that end could land on the sender's remaining frames, half-duplex.
    const int delivered = mc_burst_frames_delivered_;
    const bool tail_lost = delivered > 0 && !mc_burst_turn_end_delivered_;
    mc_burst_frames_delivered_ = 0;
    mc_burst_turn_end_delivered_ = false;
    if (tail_lost && connected_ && mode_ == protocol::WaveformMode::MC_DPSK) {
        auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
        const int slots_left = std::max(0, std::max(1, mc_burst_compact_window_) -
                                               mc_burst_frames_decoded_);
        const uint64_t frame_samples =
            mc ? static_cast<uint64_t>(mc->getDataOnlySamplesForCompactFrame(mcDpskCompactCodewords()))
               : 0;
        mc_tail_report_frames_ = delivered;
        mc_tail_report_at_abs_ = mc_burst_next_abs_ + static_cast<uint64_t>(slots_left) * frame_samples;
        mc_tail_report_generation_ = reset_generation_.load(std::memory_order_acquire);
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst ended without its end-of-turn frame "
                        "(%d frame(s) delivered): acknowledged once the window's %d slot(s) left "
                        "have passed",
                  log_prefix_.c_str(), delivered, slots_left);
    }
    if (mc_burst_compact_fail_pos_ != SIZE_MAX) {
        // Trailing frames failed: hand the search back their first position, where the next
        // burst's chirp may already sit (bursts are queued back to back). The slots after it held
        // the search: it walks them (BUG-MCDPSK-REWIND-SHED).
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.protectFromLoadShedUntilLocked(mc_burst_next_abs_);
        }
        finishMCDPSKBurstContinuation(mc_burst_compact_fail_pos_, mc_burst_compact_fail_abs_);
    } else {
        finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
    }
}

void StreamingDecoder::maybeReleaseMcDpskTailReport() {
    if (mc_tail_report_frames_ == 0) return;
    if (mc_tail_report_generation_ != reset_generation_.load(std::memory_order_acquire) ||
        !connected_ || mode_ != protocol::WaveformMode::MC_DPSK) {
        mc_tail_report_frames_ = 0;  // the session or the waveform changed: nothing to answer here
        return;
    }
    // Only between receptions: a lock or a frame in progress may be the peer keyed again.
    if (state_ != DecoderState::SEARCHING) return;
    uint64_t fed = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        fed = sync_controller_.ring_.total_fed_;
    }
    if (fed < mc_tail_report_at_abs_) return;
    const int delivered = mc_tail_report_frames_;
    mc_tail_report_frames_ = 0;
    LOG_MODEM(INFO, "[%s] MC-DPSK burst without its end-of-turn frame: past its latest air end, "
                    "%d frame(s) to acknowledge",
              log_prefix_.c_str(), delivered);
    if (mc_dpsk_burst_tail_lost_callback_) mc_dpsk_burst_tail_lost_callback_(delivered);
}

bool StreamingDecoder::mcBurstAudioStalled(size_t samples_needed) {
    const auto now = std::chrono::steady_clock::now();
    const size_t fed = sync_controller_.ring_.total_fed_;
    if (fed != mc_burst_wait_fed_) {
        mc_burst_wait_fed_ = fed;
        mc_burst_wait_start_time_ = now;
        return false;
    }
    // (In real time the feed advances every block, so this is a wall-clock bound measured
    // across a stopped feed; a feed behind real time never trips it.)
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - mc_burst_wait_start_time_)
            .count();
    constexpr long long kRateHz = 48000;  // the decoder's fixed audio rate
    const long long needed_ms =
        (static_cast<long long>(samples_needed) * 1000 + kRateHz - 1) / kRateHz;
    return elapsed_ms > needed_ms + 1000;
}

void StreamingDecoder::continueMCDPSKCompactBurst() {
    static_assert(MC_DPSK_MAX_BURST_FRAMES >=
                      static_cast<int>(protocol::connection_policy::kMCDPSKMaxBurstFrames),
                  "a burst continuation must reach the largest MC-DPSK window");
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc) {
        finishMCDPSKCompactBurst();
        return;
    }
    constexpr int kSampleRateHz = 48000;
    const int codewords = mcDpskCompactCodewords();
    const size_t frame_samples =
        static_cast<size_t>(mc->getDataOnlySamplesForCompactFrame(codewords));

    size_t available = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        available = (sync_controller_.ring_.write_pos_ >= mc_burst_next_pos_)
            ? sync_controller_.ring_.write_pos_ - mc_burst_next_pos_
            : sync_controller_.ring_.buffer_capacity_samples_ - mc_burst_next_pos_ +
                  sync_controller_.ring_.write_pos_;
    }
    if (available < frame_samples) {
        if (mcBurstAudioStalled(frame_samples)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK compact burst ended after %d frame(s) (no more audio)",
                      log_prefix_.c_str(), mc_burst_frames_decoded_);
            finishMCDPSKCompactBurst();
        }
        return;
    }
    std::vector<float> window(frame_samples);
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        for (size_t i = 0; i < frame_samples; ++i) {
            window[i] = sync_controller_.ring_.buffer_[
                sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + i)];
        }
    }
    // A reset since this pass began rewound the ring under the copy: the boundary applies it.
    if (reset_generation_.load(std::memory_order_acquire) != pass_generation_) return;

    // The burst is over when the next frame's window reads as this burst's own noise (the same
    // in-band test as the v2 continuation, BUG-RX-ABSOLUTE-LEVEL) - unless the frame before it
    // proved this slot holds a frame (mc_burst_next_slot_proven_): the test then only loses it.
    if (!mc_burst_next_slot_proven_ && sync_noise_ref_rms_ > 0.0f &&
        sync_noise_ref_samples_ > 0 && window.size() > 200) {
        const in_band::Power tail = in_band::spanPower(window, in_band::kFillSamples);
        const double noise_power =
            static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
        if (frame_policy::inBandPowerReadsAsNoise(tail.mean, tail.samples,
                                                  noise_power, sync_noise_ref_samples_, in_band::noiseBandwidthHz(),
                                                  static_cast<double>(kSampleRateHz))) {
            LOG_MODEM(INFO, "[%s] MC-DPSK compact burst tail after %d frame(s)",
                      log_prefix_.c_str(), mc_burst_frames_decoded_);
            finishMCDPSKCompactBurst();
            return;
        }
    }

    // The state this frame starts from, for the CFO-step hypothesis should it fail.
    const bool step_hypothesis = std::isfinite(mc_burst_step_cfo_hz_);
    const auto continuation_before =
        step_hypothesis ? mc->continuationState() : MultiCarrierDPSKDemodulator::ContinuationState{};
    if (!mc->processDataOnly(SampleSpan(window.data(), window.size()))) {
        finishMCDPSKCompactBurst();
        return;
    }
    const auto soft = mc->getSoftBits();
    auto decoded = decodeMcDpskCompactFrame(soft, codewords, mc->getModulation(), nullptr);
    const size_t frame_pos = mc_burst_next_pos_;
    const size_t frame_abs = mc_burst_next_abs_;
    if (!decoded.ok) {
        // INV-MCDPSK-DATA-COMBINE-001: a copy of a frame that failed before (or a decoded one's resend).
        if (auto recovered = recoverMcDpskDataFrame(soft, streamPosOfAbs(frame_abs))) {
            decoded.ok = true;
            decoded.v2_frame = std::move(*recovered);
        }
    }
    if (!decoded.ok && step_hypothesis) {
        retryMcDpskContinuationAtCfoStep(window, codewords, continuation_before, decoded);
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        mc_burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + frame_samples);
    }
    mc_burst_next_abs_ += frame_samples;
    mc_burst_frames_decoded_++;
    mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
    mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;

    if (decoded.ok) {
        DecodeResult result = makeMcDpskCompactResult(std::move(decoded.v2_frame), mc_burst_snr_,
                                                      mc_burst_cfo_);
        result.physical_turn_complete = frame_policy::hasMcDpskTurnEndMarker(
            true, connected_, /*is_mc_dpsk=*/true, result.frame_data);
        populateDecodeMetrics(result, false, mc_burst_cfo_);
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            stats_.frames_decoded++;
        }
        stampRxSubstantive();
        const bool burst_continues = !result.physical_turn_complete &&
                                     decodedFrameHasMoreFrag(result) &&
                                     mc_burst_frames_decoded_ < std::max(1, mc_burst_compact_window_);
        publishMcDpskCompactAirEnd(burst_continues, frame_abs + frame_samples, frame_samples,
                                   std::max(1, mc_burst_compact_window_) - mc_burst_frames_decoded_);
        {
            std::lock_guard<std::mutex> qlock(queue_mutex_);
            frame_queue_.push(result);
        }
        captureConstellationSnapshot();  // the GUI's view of this MC-DPSK frame
        ++mc_burst_frames_delivered_;
        if (result.physical_turn_complete) mc_burst_turn_end_delivered_ = true;
        if (frame_callback_) {
            frame_callback_(result);
        }
        mc_burst_compact_fail_pos_ = SIZE_MAX;
        mc_burst_next_slot_proven_ = true;  // it continues only if its flags say a frame follows
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst frame %d decoded%s",
                  log_prefix_.c_str(), mc_burst_frames_decoded_,
                  result.physical_turn_complete ? ", end of turn" : "");
        if (result.physical_turn_complete || !decodedFrameHasMoreFrag(result)) {
            finishMCDPSKCompactBurst();
            return;
        }
    } else {
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            stats_.frames_failed++;
        }
        noteMcDpskFrameLost(static_cast<int>(mc->getModulation()));
        mc_burst_next_slot_proven_ = false;  // a lost frame may have been the turn's last
        publishMcDpskCompactAirEnd(
            mc_burst_frames_decoded_ < std::max(1, mc_burst_compact_window_),
            frame_abs + frame_samples, frame_samples,
            std::max(1, mc_burst_compact_window_) - mc_burst_frames_decoded_);
        if (mc_burst_compact_fail_pos_ == SIZE_MAX) {
            mc_burst_compact_fail_pos_ = frame_pos;
            mc_burst_compact_fail_abs_ = frame_abs;
        }
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst frame %d lost (agreement %.2f), continuing",
                  log_prefix_.c_str(), mc_burst_frames_decoded_, decoded.extrinsic_agreement);
    }
    if (mc_burst_frames_decoded_ >= std::max(1, mc_burst_compact_window_) ||
        mc_burst_frames_decoded_ >= MC_DPSK_MAX_BURST_FRAMES) {
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst complete: %d frame(s), window %d",
                  log_prefix_.c_str(), mc_burst_frames_decoded_, mc_burst_compact_window_);
        finishMCDPSKCompactBurst();
    }
}

// INV-HANDSHAKE-COMBINE-001. Every M-FSK CONNECT retry of an attempt is bit-identical (seq 0, no
// counter, a fixed-seed pad: frame_v2.cpp), and so is every replay of a CONNECT_ACK (the cached
// bytes), so the receiver demodulates the copies it failed on JOINTLY: N copies are N times the
// signal energy against N noise realizations, up to +10 log10(N) dB. Joint means the shared tone
// posterior (MultiCarrierDPSKDemodulator::jointMfskSoftBits), not a sum of per-copy bit LLRs.
//   - Only spans that carry the handshake signature are kept (handshake_mfsk::signatureZ; a PING's
//     or PONG's span reads ~0, a real copy 7-16 sigma at -16..-12 dB).
//   - The new copy is tried with all held copies, then with each leave-one-out. A combined decode
//     stands only if the NEW copy carries the decoded codeword (parityAgreementZ): held copies of an
//     older frame must not decode as that frame when a different frame arrives.
//   - A copy whose parity tones match an already-decoded frame's (kSameFrameZ) is that frame's
//     retry, decoded at once: a responder replays its CONNECT_ACK on every later CONNECT copy.
//   - Positions are on the decoder's monotonic sample clock: a re-decode of the same reception is
//     the same position; copies older than the window (four retry intervals of the slowest
//     handshake) are forgotten; a session end (disconnect) clears everything.
void StreamingDecoder::clearHandshakeMfskStateIfRequested() {
    if (!handshake_mfsk_clear_requested_.exchange(false, std::memory_order_acq_rel)) return;
    handshake_mfsk_copies_.clear();
    handshake_mfsk_reference_tones_.clear();
    handshake_mfsk_reference_soft_.clear();
    handshake_mfsk_reference_pos_ = 0;
}

void StreamingDecoder::noteHandshakeMfskDecoded(const Bytes& frame_bytes) {
    clearHandshakeMfskStateIfRequested();
    handshake_mfsk_copies_.clear();
    handshake_mfsk_reference_tones_ = handshake_mfsk::codewordTones(frame_bytes);
    const Bytes coded = v2::encodeFixedFrame(handshake_mfsk::wireBytes(frame_bytes),
                                             v2::kHandshakeMfskRate, v2::kHandshakeMfskCodewords);
    handshake_mfsk_reference_soft_.clear();
    for (uint8_t byte : coded) {
        for (int b = 7; b >= 0; --b) {
            handshake_mfsk_reference_soft_.push_back(((byte >> b) & 1) ? -20.0f : 20.0f);
        }
    }
    handshake_mfsk_reference_pos_ = current_frame_stream_pos_;
}

std::vector<float> StreamingDecoder::combineHandshakeMfskCopies(
    const std::vector<float>& current_soft,
    const MultiCarrierDPSKDemodulator::MfskObservation& current) {
    clearHandshakeMfskStateIfRequested();
    if (current.symbols == 0 || current.E.empty()) return {};
    // Eight copies (seven held + this one): the isolated floor goes -11 / -13 / -15 / -16 dB for
    // 1 / 2 / 4 / 8 copies (test MfskJointCombining); a handshake attempt sends up to nine.
    constexpr size_t kMaxStoredCopies = 7;
    constexpr uint64_t kWindowSamples = 150ULL * 48000ULL;
    constexpr uint64_t kSameReceptionSamples = 24000;  // retries are >= 20 s apart
    const uint64_t now = current_frame_stream_pos_;
    auto age = [now](uint64_t pos) { return now >= pos ? now - pos : UINT64_MAX; };

    handshake_mfsk_copies_.erase(
        std::remove_if(handshake_mfsk_copies_.begin(), handshake_mfsk_copies_.end(),
                       [&](const HandshakeMfskCopy& c) {
                           return age(c.stream_pos) > kWindowSamples ||
                                  c.observation.symbols != current.symbols ||
                                  c.observation.tones != current.tones;
                       }),
        handshake_mfsk_copies_.end());

    if (!handshake_mfsk_reference_tones_.empty() &&
        age(handshake_mfsk_reference_pos_) <= kWindowSamples &&
        handshake_mfsk_reference_soft_.size() >= current_soft.size()) {
        const double z = handshake_mfsk::parityAgreementZ(handshake_mfsk_reference_tones_, current);
        if (z >= handshake_mfsk::kSameFrameZ) {
            LOG_MODEM(INFO, "[%s] M-FSK handshake copy is the decoded frame again (parity agreement "
                            "z=%.1f)",
                      log_prefix_.c_str(), z);
            return std::vector<float>(handshake_mfsk_reference_soft_.begin(),
                                      handshake_mfsk_reference_soft_.begin() +
                                          static_cast<std::ptrdiff_t>(current_soft.size()));
        }
    }

    for (const auto& c : handshake_mfsk_copies_) {
        if (age(c.stream_pos) < kSameReceptionSamples) return {};  // this reception, already held
    }

    const size_t n = handshake_mfsk_copies_.size();
    std::vector<uint32_t> masks;
    if (n > 0) {
        const uint32_t all = (1u << n) - 1u;
        masks.push_back(all);
        for (size_t k = 0; n > 1 && k < n; ++k) masks.push_back(all & ~(1u << k));
    }
    const int bits_per_symbol = handshake_mfsk::bitsPerTone();
    for (uint32_t m : masks) {
        std::vector<const MultiCarrierDPSKDemodulator::MfskObservation*> group{&current};
        for (size_t k = 0; k < n; ++k) {
            if (m & (1u << k)) group.push_back(&handshake_mfsk_copies_[k].observation);
        }
        std::vector<float> sum =
            MultiCarrierDPSKDemodulator::jointMfskSoftBits(group, bits_per_symbol);
        if (sum.size() < current_soft.size()) continue;
        sum.resize(current_soft.size());
        auto status = v2::decodeFixedFrame(sum, v2::kHandshakeMfskRate,
                                           v2::kHandshakeMfskCodewords);
        if (!status.allSuccess()) continue;
        const Bytes decoded = status.reassemble();
        const auto hdr = v2::parseHeader(decoded);
        if (!hdr.valid || !v2::isConnectFrame(hdr.type)) continue;
        const double carries =
            handshake_mfsk::parityAgreementZ(handshake_mfsk::codewordTones(decoded), current);
        const size_t copies = std::bitset<32>(m).count() + 1;
        if (carries < handshake_mfsk::kCopyCarriesFrameZ) {
            LOG_MODEM(INFO, "[%s] M-FSK combined decode of %zu copies rejected: the new copy does "
                            "not carry it (parity agreement z=%.1f)",
                      log_prefix_.c_str(), copies, carries);
            continue;
        }
        LOG_MODEM(INFO, "[%s] M-FSK handshake decoded by combining %zu copies (+%.1f dB, the new "
                        "copy's parity agreement z=%.1f)",
                  log_prefix_.c_str(), copies, 10.0 * std::log10(static_cast<double>(copies)),
                  carries);
        return sum;
    }

    if (handshake_mfsk_copies_.size() >= kMaxStoredCopies) {
        handshake_mfsk_copies_.erase(handshake_mfsk_copies_.begin());
    }
    handshake_mfsk_copies_.push_back({current, now});
    LOG_MODEM(INFO, "[%s] M-FSK handshake copy stored for combining (%zu held)",
              log_prefix_.c_str(), handshake_mfsk_copies_.size());
    return {};
}

DecodeResult StreamingDecoder::decodeMCDPSKFrameImpl(const std::vector<float>& soft_bits,
                                                     CodeRate rate, size_t bytes_per_cw,
                                                     float snr, float cfo, MCDPSKWaveform* demod) {
    DecodeResult result;
    result.snr_db = snr;
    result.snr_source = SNRSource::SYNC_QUALITY;
    result.sync_quality_db = snr;
    result.cfo_hz = cfo;

    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;

    if (soft_bits.size() < LDPC_BLOCK) return result;

    // The FAST handshake frame the first-codeword peek already decoded (one R1/2 codeword on DBPSK).
    if (!mc_handshake_fast_frame_.empty()) {
        Bytes frame = std::move(mc_handshake_fast_frame_);
        mc_handshake_fast_frame_.clear();
        const auto hdr = v2::parseHeader(frame);
        result.success = true;
        result.handshake_fast = true;
        result.codewords_ok = v2::kHandshakeMfskCodewords;
        result.frame_type = hdr.type;
        result.frame_data = std::move(frame);
        LOG_MODEM(INFO, "[%s] FAST handshake frame decode SUCCESS (DBPSK %s, 1 CW)",
                  log_prefix_.c_str(), codeRateToString(v2::kHandshakeMfskRate));
        return result;
    }

    frame_decoder_.codec_->setRate(rate);

    // Decode CW0 (header codeword)
    std::vector<float> cw0_bits(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
    auto [ok0, data0] = frame_decoder_.codec_->decode(cw0_bits);

    if (!ok0 || data0.size() < 2 || !v2::startsWithMagic(data0)) {
        auto fixed = decodeFixedConnectFrame(soft_bits, snr, cfo, demod);
        if (fixed.success) {
            return fixed;
        }
        LOG_MODEM(INFO, "[%s] MC-DPSK: CW0 decode failed (ok=%d, size=%zu, magic=0x%02X%02X)",
                  log_prefix_.c_str(), ok0 ? 1 : 0, data0.size(),
                  data0.size() >= 1 ? data0[0] : 0, data0.size() >= 2 ? data0[1] : 0);
        return result;
    }

    // Truncate to bytes_per_cw if needed
    if (data0.size() > bytes_per_cw) data0.resize(bytes_per_cw);

    // Parse header
    auto hdr = v2::parseHeader(data0);
    if (!hdr.valid) {
        auto fixed = decodeFixedConnectFrame(soft_bits, snr, cfo, demod);
        if (fixed.success) {
            return fixed;
        }
        // Log CRC details for control frames (ACK, etc.)
        logMcDpskHeaderCrcFailure(data0);
        return result;
    }

    result.frame_type = hdr.type;

    // A one-codeword control frame (ACK, NACK, TURNOVER, DISCONNECT, ...). A header naming more
    // codewords, or a DATA frame, is no MC-DPSK frame: no sender emits a v2 DATA codeword chain,
    // and a session's DATA rides compact frames (INV-MCDPSK-FRAME-001).
    if (hdr.total_cw != 1 || v2::isDataFrame(hdr.type)) {
        LOG_MODEM(INFO, "[%s] MC-DPSK: %s header declares %d CWs - no such MC-DPSK frame",
                  log_prefix_.c_str(), v2::frameTypeToString(hdr.type), hdr.total_cw);
        return result;
    }
    result.success = true;
    result.codewords_ok = 1;
    result.frame_data = data0;
    LOG_MODEM(DEBUG, "[%s] MC-DPSK: Control frame (1 CW) decoded", log_prefix_.c_str());
    return result;
}

// The fixed-profile CONNECT frame (R1/4, kConnectFrameCodewords) on the same slice, and the M-FSK
// handshake frame over the same span when that fails.
DecodeResult StreamingDecoder::decodeFixedConnectFrame(const std::vector<float>& soft_bits,
                                                       float snr, float cfo,
                                                       MCDPSKWaveform* demod) {
    DecodeResult fixed;
    fixed.snr_db = snr;
    fixed.snr_source = SNRSource::SYNC_QUALITY;
    fixed.sync_quality_db = snr;
    fixed.cfo_hz = cfo;

    const int cw_count = v2::kConnectFrameCodewords;
    const size_t frame_bits =
        static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(cw_count));
    if (soft_bits.size() < frame_bits) {
        return fixed;
    }

    auto status = v2::decodeFixedFrame(soft_bits, CodeRate::R1_4, cw_count);
    for (size_t i = 0; i < status.decoded.size(); ++i) {
        if (status.decoded[i]) {
            fixed.codewords_ok++;
        } else {
            fixed.codewords_failed++;
        }
    }
    if (!status.allSuccess()) {
        return decodeHandshakeMfskFrame(fixed, snr, cfo, demod);
    }

    Bytes assembled = status.reassemble();
    auto hdr = v2::parseHeader(assembled);
    if (!hdr.valid || !v2::isConnectFrame(hdr.type)) {
        return fixed;
    }

    fixed.success = true;
    fixed.frame_data = std::move(assembled);
    fixed.frame_type = hdr.type;
    LOG_MODEM(INFO, "[%s] MC-DPSK fixed CONNECT decode SUCCESS (%d/%d CWs)",
              log_prefix_.c_str(), fixed.codewords_ok,
              fixed.codewords_ok + fixed.codewords_failed);
    return fixed;
}

// The same span as the M-FSK handshake frame (handshake_mfsk.hpp): one R1/2 codeword
// over 16-FSK. The receiver cannot tell the payload modulation before a CRC passes.
// Returns the M-FSK frame, or the failed fixed CONNECT decode (fixed) when it does not decode either.
// Read on the waveform that demodulated the span (`demod`, else waveform_) at its own profile: the
// half-open fallback's is its local MC-DPSK waveform, waveform_ being OFDM there
// (BUG-HALF-OPEN-FALLBACK-STALE-MFSK: this attempt never ran, and no 16-FSK CONNECT retry was read).
DecodeResult StreamingDecoder::decodeHandshakeMfskFrame(const DecodeResult& fixed, float snr,
                                                        float cfo, MCDPSKWaveform* demod) {
    auto* mc = demod ? demod : dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    const MultiCarrierDPSKConfig& profile = demod ? demod->getConfig() : mc_dpsk_config_;
    if (!mc || !handshake_mfsk::fits(profile)) {
        return fixed;
    }
    const size_t handshake_symbols =
        static_cast<size_t>(v2::kHandshakeMfskCodewords) *
        static_cast<size_t>(v2::LDPC_CODEWORD_BITS) /
        static_cast<size_t>(handshake_mfsk::bitsPerTone());
    const auto mfsk_bits =
        mc->mfskSoftBitsOfLastFrame(v2::kHandshakeMfskTones, handshake_symbols);
    const size_t mfsk_frame_bits = static_cast<size_t>(
        fec::FrameInterleaver::totalFrameBits(v2::kHandshakeMfskCodewords));
    if (mfsk_bits.size() < mfsk_frame_bits) {
        return fixed;
    }
    std::optional<HypothesisAttempt> mfsk_attempt;
    mfsk_attempt.emplace(hypotheses_, Hypothesis::McHandshakeMfsk);
    auto mstatus = v2::decodeFixedFrame(mfsk_bits, v2::kHandshakeMfskRate,
                                        v2::kHandshakeMfskCodewords);
    mfsk_attempt->decodedIf(mstatus.allSuccess());
    mfsk_attempt.reset();
    if (!mstatus.allSuccess()) {
        const double sig_z = handshake_mfsk::signatureZ(mc->lastMfskObservation());
        // The ledger: the held copies' combination, its leave-one-out decodes included.
        std::optional<HypothesisAttempt> joint;
        if (sig_z >= handshake_mfsk::kSignatureStoreZ) {
            joint.emplace(hypotheses_, Hypothesis::McHandshakeJoint);
        }
        const std::vector<float> combined =
            sig_z >= handshake_mfsk::kSignatureStoreZ
                ? combineHandshakeMfskCopies(mfsk_bits, mc->lastMfskObservation())
                : std::vector<float>{};
        if (sig_z < handshake_mfsk::kSignatureStoreZ) {
            LOG_MODEM(INFO, "[%s] M-FSK span without the handshake signature (z=%.1f): "
                            "not kept for combining",
                      log_prefix_.c_str(), sig_z);
        }
        if (!combined.empty()) {
            mstatus = v2::decodeFixedFrame(combined, v2::kHandshakeMfskRate,
                                           v2::kHandshakeMfskCodewords);
        }
        if (joint) joint->decodedIf(mstatus.allSuccess());
    }
    if (!mstatus.allSuccess()) {
        LOG_MODEM(INFO, "[%s] M-FSK handshake decode failed too", log_prefix_.c_str());
        return fixed;
    }
    Bytes assembled = mstatus.reassemble();
    auto hdr = v2::parseHeader(assembled);
    if (!hdr.valid || !v2::isConnectFrame(hdr.type)) {
        return fixed;
    }
    noteHandshakeMfskDecoded(assembled);
    mc->adoptPendingMfskReading();
    DecodeResult mfsk_ok;
    mfsk_ok.snr_db = snr;
    mfsk_ok.snr_source = SNRSource::SYNC_QUALITY;
    mfsk_ok.sync_quality_db = snr;
    mfsk_ok.cfo_hz = cfo;
    mfsk_ok.success = true;
    mfsk_ok.handshake_mfsk = true;
    mfsk_ok.codewords_ok = v2::kHandshakeMfskCodewords;
    mfsk_ok.frame_data = std::move(assembled);
    mfsk_ok.frame_type = hdr.type;
    LOG_MODEM(INFO, "[%s] M-FSK handshake frame decode SUCCESS (%d-FSK %s, DBPSK %d/%d CWs)",
              log_prefix_.c_str(), v2::kHandshakeMfskTones,
              codeRateToString(v2::kHandshakeMfskRate), fixed.codewords_ok,
              fixed.codewords_ok + fixed.codewords_failed);
    return mfsk_ok;
}

// The CRC details of an MC-DPSK header codeword that decoded to a header that failed its check.
void StreamingDecoder::logMcDpskHeaderCrcFailure(const Bytes& data0) {
    if (data0.size() >= 20) {
        uint16_t received_crc = (static_cast<uint16_t>(data0[18]) << 8) | data0[19];

        // Full 18 bytes
        uint8_t full18[18];
        for (int i = 0; i < 18; i++) full18[i] = data0[i];
        uint16_t calc18 = v2::ControlFrame::calculateCRC(full18, 18);

        // Print all 20 bytes for inspection
        LOG_MODEM(INFO, "[%s] MC-DPSK: CRC fail - rcv=0x%04X calc18=0x%04X",
                  log_prefix_.c_str(), received_crc, calc18);
        LOG_MODEM(INFO, "[%s] MC-DPSK: bytes[0-9]  = %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                  log_prefix_.c_str(),
                  data0[0], data0[1], data0[2], data0[3], data0[4],
                  data0[5], data0[6], data0[7], data0[8], data0[9]);
        LOG_MODEM(INFO, "[%s] MC-DPSK: bytes[10-19] = %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                  log_prefix_.c_str(),
                  data0[10], data0[11], data0[12], data0[13], data0[14],
                  data0[15], data0[16], data0[17], data0[18], data0[19]);
    } else {
        LOG_MODEM(INFO, "[%s] MC-DPSK: Header invalid - data too small (%zu bytes)",
                  log_prefix_.c_str(), data0.size());
    }
}

} // namespace gui
} // namespace ultra
