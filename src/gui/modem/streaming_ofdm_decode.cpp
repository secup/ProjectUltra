// StreamingDecoder module

#include "ofdm/genie_tx_capture.hpp"
#include "ofdm/lts_cfo_update.hpp"
#include "streaming_decoder.hpp"
#include "monitor_seed_book.hpp"
#include "handshake_mfsk.hpp"
#include "ping_gap_spectral.hpp"
#include "protocol/connection_policy.hpp"  // MC-DPSK data constellations
#include "protocol/descriptor_window_anchor.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "streaming_control_profile.hpp"
#include "streaming_decode_policy.hpp"
#include "streaming_frame_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "ultra/fec.hpp"
#include "fec/ldpc_codec.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/timing_profiler.hpp"
#include <algorithm>
#include <utility>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <memory>
#include <sstream>
#include "ultra/phy_diagnostics.hpp"

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
namespace decode_policy = streaming_decode_policy;
namespace frame_policy = streaming_frame_policy;
namespace signal_policy = ::ultra::sync::signal_policy;
namespace arrival_policy = ::ultra::sync::frame_arrival_policy;

namespace {

bool isFixedFrameCwCount(int cw_count) {
    return cw_count >= v2::kMinFixedFrameCodewords &&
           cw_count <= v2::kMaxFixedFrameCodewords;
}

float sampleRMS(const std::vector<float>& samples) {
    if (samples.empty()) {
        return 0.0f;
    }
    double energy = 0.0;
    for (float sample : samples) {
        energy += static_cast<double>(sample) * sample;
    }
    return static_cast<float>(std::sqrt(energy / static_cast<double>(samples.size())));
}

bool hasCleanFadingMeasurementTiming(const DecodeResult& result) {
    // The public coherent fading meter is an LTS carrier-power measurement. If
    // the LTS phase slope says the FFT window is tens of samples off the frame
    // boundary, the magnitude ripple is a timing/windowing artifact, not RF
    // selectivity. Decoding can still succeed inside the cyclic prefix, but the
    // channel-quality sample must be held unless data pilots independently show
    // static frequency selectivity. A real notch is frequency-CV dominated with
    // little common symbol-mean motion; the AWGN artifact is not.
    constexpr float kMaxLtsTimingOffsetForFadingMeterSamples = 24.0f;
    if (std::isfinite(result.lts_timing_offset_samples) &&
        std::abs(result.lts_timing_offset_samples) <=
            kMaxLtsTimingOffsetForFadingMeterSamples) {
        return true;
    }

    constexpr float kStaticSelectivityMinFrequencyCV = 0.12f;
    constexpr float kStaticSelectivityDominance = 1.5f;
    constexpr float kStaticSelectivityMaxSymbolMeanCV = 0.08f;
    return result.pilot_frequency_cv >= kStaticSelectivityMinFrequencyCV &&
           result.pilot_frequency_cv >=
               kStaticSelectivityDominance * result.pilot_temporal_cv &&
           result.pilot_symbol_mean_cv <= kStaticSelectivityMaxSymbolMeanCV;
}

void copyCodewordDiagnostics(DecodeResult& result, const v2::CodewordStatus& status) {
    result.cw_decoded.clear();
    result.cw_decoded.reserve(status.decoded.size());
    for (bool decoded : status.decoded) {
        result.cw_decoded.push_back(decoded ? 1 : 0);
    }
    result.cw_iterations = status.iterations;
    result.cw_unsatisfied_checks = status.unsatisfied_checks;
    result.cw_llr_abs_mean = status.llr_abs_mean;
    result.cw_llr_abs_min = status.llr_abs_min;
    result.cw_llr_abs_p10 = status.llr_abs_p10;
    result.cw_llr_abs_p50 = status.llr_abs_p50;
    result.cw_llr_abs_p90 = status.llr_abs_p90;
    result.cw_used_perturbation = status.used_perturbation;
    result.cw_harq_attempts = status.harq_attempts;
}

// The codeword count a decoded fixed DATA frame's own header declares (0 when it declares none).
int fixedFrameHeaderCwCount(const v2::CodewordStatus& status) {
    if (status.decoded.empty() || status.data.empty() ||
        !status.decoded[0] || status.data[0].empty()) {
        return 0;
    }

    auto hdr = v2::parseHeader(status.data[0]);
    if (hdr.valid && !hdr.is_control && isFixedFrameCwCount(hdr.total_cw)) {
        return hdr.total_cw;
    }
    return 0;
}

// chi ~ Exp(1) under H0 (no aligned frame): P(chi >= T) = e^-T. T = ln(1e3)
// => 1e-3 chance of calling noise a real frame (a probability constant).
constexpr float kFrameEvidenceChi = 6.9077553f;  // ln(1000)

}  // namespace

static std::atomic<int> g_robust_retry_hits{0};   // CW0 peek: retry succeeded after initial fail
static std::atomic<int> g_salvage_hits{0};         // 1-CW control salvaged from fixed-frame path

static bool hasInvalidOFDMTraining(IWaveform* waveform, bool is_ofdm, bool connected,
                                   float& lts_signal_power, float& lts_channel_mag) {
    lts_signal_power = 1.0f;
    lts_channel_mag = 1.0f;
    if (!waveform || !is_ofdm || !connected) {
        return false;
    }

    lts_signal_power = waveform->getLastLTSSignalPower();
    lts_channel_mag = waveform->getLastLTSChannelMagnitude();
    return signal_policy::invalidOFDMLTSTraining(
        is_ofdm, connected, lts_signal_power, lts_channel_mag);
}

size_t StreamingDecoder::pingWindowSamples() const {
    const size_t sps = waveform_ ? static_cast<size_t>(std::max(1, waveform_->getSamplesPerSymbol()))
                                 : 512;
    return 9 * sps + std::max(frame_policy::kPingRMSCheckSamples, 3 * sps);
}

// Robust single-CW LDPC decode with decoder diversity (up to 4 retries)
// Uses standalone LDPCDecoder for setMinSumFactor (not available via ICodec interface)
// Pattern matches decodeFixedFrame()'s decoder diversity (frame_v2.cpp)
//
// max_retries: caps the retry budget (0..4). Default 4 = full diversity sweep.
//   ControlFirst (ACK decode) calls this with max_retries=2 — ACK loss is
//   recoverable via ARQ, but ACK decode CPU isn't.
//
// call_site: routes per-call-site retry-attempt histogram. See timing_profiler.hpp.
static std::pair<bool, Bytes> robustDecodeSingleCW(
    const float* cw_data, size_t cw_size, CodeRate rate, const char* log_prefix = nullptr,
    ultra::timing::SingleCWCallSite call_site = ultra::timing::SingleCWCallSite::Default,
    int max_retries = 4)
{
    ultra::timing::ScopedTimer _profile_(
        ultra::timing::globalDecoderProfile().single_cw_decode_total);

    // Reuse one LDPCDecoder instance per code rate per thread. Constructing
    // an LDPCDecoder calls buildMatrix() which expands the IEEE 802.11n
    // parity-check matrix — that's expensive (~50ms+ on Pi 5). For ACK-heavy
    // workloads (~1000 ACK decodes per 50 KB transfer at hardware speeds)
    // the construction cost dominates the actual decode work.
    //
    // thread_local is safe here because the decode thread is the only caller
    // of this function. The cache is keyed by rate — if a future caller
    // ever uses a different rate from the same thread, we re-construct.
    struct CachedDecoder {
        std::unique_ptr<LDPCDecoder> decoder;
        CodeRate rate = static_cast<CodeRate>(-1);
    };
    static thread_local CachedDecoder cache;
    if (!cache.decoder || cache.rate != rate) {
        cache.decoder = std::make_unique<LDPCDecoder>(rate);
        cache.rate = rate;
    }
    LDPCDecoder& decoder = *cache.decoder;
    decoder.setMaxIterations(fec::LDPCCodec::getRecommendedIterations(rate));
    decoder.setMinSumFactor(0.9375f);

    auto decoded = decoder.decodeSoft(std::span<const float>(cw_data, cw_size));
    bool ok = decoder.lastDecodeSuccess();

    int attempts_used = 0;  // 0 = first try; 1..max_retries = retry idx; -1 = exhausted

    if (!ok) {
        static constexpr float factors[] = {0.875f, 0.75f, 0.625f, 0.5f};
        if (max_retries < 0) max_retries = 0;
        if (max_retries > 4) max_retries = 4;
        for (int retry = 0; retry < max_retries && !ok; retry++) {
            decoder.setMinSumFactor(factors[retry]);
            decoded = decoder.decodeSoft(std::span<const float>(cw_data, cw_size));
            ok = decoder.lastDecodeSuccess();
            if (ok) {
                attempts_used = retry + 1;
                g_robust_retry_hits.fetch_add(1, std::memory_order_relaxed);
                if (log_prefix) {
                    LOG_MODEM(INFO, "[%s] Robust CW0: RETRY OK (factor=%.3f, iters=%d, total_hits=%d)",
                              log_prefix, factors[retry], decoder.lastIterations(),
                              g_robust_retry_hits.load(std::memory_order_relaxed));
                }
            }
        }
        if (!ok) attempts_used = -1;  // exhausted budget
    }

    // Bump per-call-site retry histogram
    {
        auto& dp = ultra::timing::globalDecoderProfile();
        ultra::timing::SingleCWHistogram* hist = nullptr;
        switch (call_site) {
            case ultra::timing::SingleCWCallSite::ControlFirst:
                hist = &dp.robust_cw_control_first; break;
            case ultra::timing::SingleCWCallSite::Default:
            default:
                hist = &dp.robust_cw_default; break;
        }
        hist->record(attempts_used);
    }

    Bytes data;
    if (ok) {
        data.assign(decoded.begin(), decoded.end());
        v2::unwhitenControlCodeword(data);  // INV-FRAME-WHITEN-001: no-op unless whitened
    }
    return {ok, data};
}

// INV-DESC-KNOWN-001 (frame_v2.hpp): the descriptor hypothesis for a control codeword whose plain
// decode failed, decoded again with the descriptor's protocol-fixed bits pinned. Returns the
// unwhitened 20-byte frame only when it IS a CRC-valid BURST_HEADER.
static std::pair<bool, Bytes> decodeBurstDescriptorWithKnownBits(const float* llrs) {
    std::vector<float> pinned(llrs, llrs + v2::LDPC_CODEWORD_BITS);
    // Beyond any channel LLR (positive = bit 0): these bits are certain.
    constexpr float kPinnedLlr = 50.0f;
    for (const auto& kb : v2::burstDescriptorKnownBits()) {
        pinned[kb.position] = kb.value ? -kPinnedLlr : kPinnedLlr;
    }
    auto decoded = robustDecodeSingleCW(pinned.data(), pinned.size(), CodeRate::R1_4, nullptr,
                                        ultra::timing::SingleCWCallSite::ControlFirst,
                                        /*max_retries=*/2);
    if (!decoded.first || decoded.second.size() < v2::ControlFrame::SIZE) return {false, {}};
    const auto frame = v2::ControlFrame::deserialize(decoded.second);
    if (!frame || frame->type != v2::FrameType::BURST_HEADER) return {false, {}};
    return decoded;
}

int StreamingDecoder::expectedOFDMCodewordsForSamples(size_t sample_count) const {
    if (!waveform_ || !connected_ || !protocol::isOFDMMode(mode_)) {
        return 1;
    }

    if (pending_total_cw_ > 0) {
        return pending_total_cw_;
    }

    const int max_cw = v2::sanitizeFixedFrameCodewords(dataFrameCodewords());
    for (int cw = max_cw; cw >= 2; --cw) {
        if (sample_count >= static_cast<size_t>(waveform_->getMinSamplesForCWCount(cw))) {
            return cw;
        }
    }

    return 1;
}

bool StreamingDecoder::processWaveformForCodewords(SampleSpan samples,
                                                   int expected_codewords) {
    if (!waveform_) {
        return false;
    }

    const bool allow_carrier_ldpc =
        use_carrier_ldpc_interleaver_ && connected_ && protocol::isOFDMMode(mode_);
    const bool allow_rx_erasure =
        connected_ &&
        protocol::isOFDMMode(mode_) &&
        expected_codewords >= 2 &&
        expected_codewords <= v2::kMaxFixedFrameCodewords;
    waveform_->setCarrierLdpcInterleaverEnabled(allow_carrier_ldpc);
    waveform_->setRXCarrierErasureEnabled(allow_rx_erasure);
    // Every OFDM frame demod passes here: tell the LTS stage whether the CFO it starts from is
    // certified (lts_cfo_update.hpp). Uncertified = fresh chirp / revoked: the LTS pair corrects.
    if (monitorUninformedCfoPrior()) {
        waveform_->setCfoPriorUninformed();  // monitor only (setMonitorCfoPrior)
    } else {
        waveform_->setCfoPriorCertified(cfo_prior_held_for_redemod_ || cfo_tracker_.pilotSeeded());
    }
    return waveform_->process(samples);
}

bool StreamingDecoder::monitorUninformedCfoPrior() const {
    switch (monitor_cfo_prior_.load(std::memory_order_relaxed)) {
        case MonitorCfoPrior::Station:
            return false;
        case MonitorCfoPrior::Always:
            return true;
        case MonitorCfoPrior::WithoutReference:
            return !cfo_tracker_.pilotSeeded() &&
                   !std::isfinite(cfo_tracker_.sessionReferenceCfoHz());
    }
    return false;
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

// One frame's decode in decodeCurrentFrame: its slice of the ring and what each stage learns about
// it, handed from stage to stage.
struct StreamingDecoder::FrameDecodeAttempt {
    uint32_t gen_at_start = 0;  // reset_generation_ when the decode began (resetDuringDecode)
    bool is_ofdm = false;
    // The sample requirement (selectFrameSampleRequirement).
    bool control_only_receive = false;
    bool burst_latched = false;  // a group-start marker is latched
    bool burst_regime_active = false;
    decode_policy::DecodeSampleRequirement requirement;
    size_t control_frame_samples = 0;
    // The slice (copyFrameFromRing); the burst-marker and sync-recovery retries move it.
    std::vector<float> frame_buffer;
    size_t frame_len = 0;
    size_t frame_sync_abs = 0;
    bool frame_truncated = false;
    float decode_cfo = 0.0f;
    // The PING window (preparePingWindow).
    bool allow_ping_detection = false;
    size_t ping_training_skip = 0;
    size_t ping_check_samples = 0;
    // The data demodulation (demodulateDataFrame).
    std::chrono::steady_clock::time_point decode_start;
    int expected_codewords = 0;
    bool burst_marker = false;
    std::vector<float> soft_bits;
    // The frame's CFO-step hypothesis (frameCfoStepHypothesisHz), taken right after its data
    // demodulation, before any recovery re-demodulates it; NaN when none.
    float cfo_step_hz = std::numeric_limits<float>::quiet_NaN();
    // The hypothesis is the frame's pilot-phase slope (frameCpeCfoHypothesisHz), not its LTS pair:
    // the re-demodulation holds the LTS stage (the pair is the coarser reading).
    bool cfo_step_from_cpe = false;
    // An MC-DPSK frame header found only at the frame's chirp reading (decodeMcDpskFrameAtOtherRung):
    // the step is adopted when the frame then decodes (decodeCurrentFrame).
    float mc_step_cfo_hz = std::numeric_limits<float>::quiet_NaN();
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: set when this burst's first frame is a lost compact
    // DATA frame (a frame's energy, no decode at any rung); the burst then continues at its fixed
    // positions once the v2 path below has also failed (a 16-FSK control frame decodes there).
    bool mc_lost_compact_first_frame = false;
    // The decode (decodeFrame and the recoveries after it).
    CodeRate rate = CodeRate::R1_4;
    DecodeResult result;
    bool result_ready = false;  // the rung-trial stage already decoded the frame
    bool is_non_data_frame = false;
    // Monitor only (setMonitorRungLadder): the rung in use's frame span when the slice was
    // lengthened to hold the longest frame of the session's ladder; 0 otherwise.
    size_t monitor_in_use_samples = 0;
};

// The data profile a control-first peek switched away from, restored after it.
struct StreamingDecoder::ControlPeekProfile {
    bool switched = false;
    Modulation saved_mod = Modulation::DQPSK;
    CodeRate saved_rate = CodeRate::R1_4;
};

// What a consumed burst descriptor announces beyond the geometry it applies: a mode hop and the
// sender's window anchor, handed to the protocol once the decoder's own state is settled.
struct StreamingDecoder::BurstDescriptorRx {
    bool mode_hop = false;  // DESC-SWITCH: the descriptor's mod/rate differs from the data mode
    bool current_group_full_anchor = false;
    protocol::descriptor_window_anchor::Anchor window_anchor;
    Modulation hop_mod = Modulation::DQPSK;
    CodeRate hop_rate = CodeRate::R1_4;
    int hop_cw = 0;
};

// Decodes the frame at sync_position_: slices it from the ring, then runs the stages below in
// order. Any stage may finish the frame (delivered, consumed, rejected, or held at SYNC_FOUND for
// more audio); one that falls through leaves the frame to the next. The order is the receiver's
// hypothesis order: PING window, connected OFDM control frame, MC-DPSK first frame, false lock,
// handshake / burst-start / peek escalation, then the full frame decode and its recoveries.
void StreamingDecoder::decodeCurrentFrame() {
    if (!waveform_) {
        resumeSearchWithoutWaveform();
        return;
    }

    // A fixed CONNECT awaited at the handshake profile: back to the session constellation once
    // this decode has consumed the candidate (not while it still waits for samples).
    auto handshake_profile_cleanup = [this](void*) {
        if (mc_handshake_profile_frame_ &&
            !(state_ == DecoderState::SYNC_FOUND && pending_total_cw_ > 0)) {
            restoreMcDpskSessionProfile();
        }
    };
    std::unique_ptr<void, decltype(handshake_profile_cleanup)>
        handshake_profile_scope(mc_handshake_profile_frame_ ? static_cast<void*>(this) : nullptr,
                                handshake_profile_cleanup);

    FrameDecodeAttempt ctx;
    ctx.gen_at_start = pass_generation_;  // the boundary's: a reset since it is seen
    ctx.is_ofdm = protocol::isOFDMMode(mode_);
    monitor_candidate_this_frame_ = false;

    // INV-DESC-RUNG-PRIOR-001: a rung trial lives through its frame's passes; it ends with the
    // frame unless the frame waits for more audio (SYNC_FOUND: an escalation or a hold).
    auto rung_trial_cleanup = [this](void*) {
        if (rung_trial_.active && state_ != DecoderState::SYNC_FOUND) endRungTrial();
    };
    std::unique_ptr<void, decltype(rung_trial_cleanup)> rung_trial_scope(this, rung_trial_cleanup);

    if (sliceFrameFromRing(ctx)) {
        return;
    }
    preparePingWindow(ctx);
    if (decidePingAtWindow(ctx)) {
        return;
    }
    if (runControlFirstOfdmPeek(ctx)) {
        return;
    }
    // Not a control frame: without its descriptor, while this receiver commanded another rung,
    // the frame is tried at the commanded rung first (INV-DESC-RUNG-PRIOR-001).
    if (beginRungTrial(ctx)) {
        return;
    }
    narrowSliceToRungTrial(ctx);
    if (ctx.monitor_in_use_samples > 0 && ctx.frame_buffer.size() > ctx.monitor_in_use_samples) {
        ctx.frame_buffer.resize(ctx.monitor_in_use_samples);  // the rung in use first
        ctx.frame_len = ctx.monitor_in_use_samples;
    }
    if (!demodulateDataFrame(ctx)) {
        return;
    }
    if (decodeMcDpskFirstFrameStages(ctx)) {
        return;
    }
    if (rejectUnusableSoftBits(ctx)) {
        return;
    }

    LOG_MODEM(INFO, "[%s] Got %zu soft bits (%zu samples), proceeding to decode",
              log_prefix_.c_str(), ctx.soft_bits.size(), ctx.frame_buffer.size());
    if (decodeFastHandshakeStage(ctx)) {
        return;
    }
    if (armMarkedGroupHead(ctx)) {
        return;
    }

    if (ctx.is_ofdm && !ctx.result_ready && !rungTrialHoldsCfoFeedback()) {
        noteFrameCfoWalkStart(ctx);
        feedBackOfdmPilotCfo();
    }

    ctx.rate = connected_ ? code_rate_ : CodeRate::R1_4;
    if (peekMcDpskFirstCodeword(ctx)) {
        return;
    }
    if (escalateConnectedOfdmPeek(ctx)) {
        return;
    }

    // Decode the frame using the soft bits
    if (!ctx.result_ready) {
        ctx.result = decodeFrame(ctx.soft_bits, sync_snr_, sync_cfo_);
        ctx.result_ready = true;
        if (!resolveRungTrial(ctx)) {
            return;
        }
        recoverLoneFrameAtMonitorRungs(ctx);  // monitor only (setMonitorRungLadder)
    }
    settleMcDpskChirpCfoStep(ctx);
    recoverOfdmSmallControlFrame(ctx);
    recoverFrameAtNearbySync(ctx);
    recoverFrameAtCfoStep(ctx);
    undoFailedFrameCfoWalk(ctx);
    if (emitPingAfterFailedDecode(ctx)) {
        return;
    }

    recordDecodeTimeAndMetrics(ctx);
    ctx.is_non_data_frame = frame_policy::isNonDataFrame(
        ctx.result.success, ctx.result.frame_data.data(), ctx.result.frame_data.size());
    noteDecodedFrameFadingIndex(ctx);
    if (deliverDecodedFrame(ctx)) {
        return;
    }
    advancePastDecodedFrame(ctx);
}

// True when reset() ran since this frame's decode began (a callback may reset the decoder).
bool StreamingDecoder::resetDuringDecode(const FrameDecodeAttempt& ctx) const {
    return reset_generation_.load(std::memory_order_acquire) != ctx.gen_at_start;
}

// No waveform to demodulate with: the search resumes 4800 samples past the sync.
void StreamingDecoder::resumeSearchWithoutWaveform() {
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + 4800);
    }
    state_ = DecoderState::SEARCHING;
}

// The frame's slice of the ring: its sample requirement, the copy, a truncated burst frame held
// for more audio, and the CFO the demodulators are handed. True when the frame's decode is over
// (held, or an empty slice: the search resumes 4800 samples past the sync).
bool StreamingDecoder::sliceFrameFromRing(FrameDecodeAttempt& ctx) {
    selectFrameSampleRequirement(ctx);
    copyFrameFromRing(ctx);
    if (holdTruncatedBurstFrame(ctx)) {
        return true;
    }

    // Each demodulator in the stages after the slice is handed the frame's total CFO (sync_cfo_)
    // and removes it itself; the OFDM demodulator does so exactly in its complex NCO
    // (toBaseband). There is no sample-domain pre-correction.
    ctx.decode_cfo = sync_cfo_;

    if (ctx.frame_buffer.empty()) {
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + 4800);
            sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + 4800);
        }
        state_ = DecoderState::SEARCHING;
        return true;
    }
    return false;
}

// How many samples this frame decodes from: a codeword count a peek or a descriptor declared, a
// control-sized peek, a whole fixed data frame, or the MC-DPSK first-frame look-ahead.
void StreamingDecoder::selectFrameSampleRequirement(FrameDecodeAttempt& ctx) {
    // Determine how many samples to copy from buffer
    // Strategy depends on mode and state:
    // - pending_total_cw_ > 0: exact size from prior CW0 peek
    // - Connected OFDM, first pass: control-sized peek, then configured fixed-CW data buffer
    // - MC-DPSK: 1-CW for peek (MC-DPSK getMinSamplesForFrame() == 1 CW by design)
    // - Disconnected: full frame (always MC-DPSK for handshake)
    // burst_latched = "group-start marker detected". The descriptor's pending_total_cw_
    // is cleared during the SEARCH→sync transition, so the group-start frame is sized via
    // the ConnectedOFDMBurst fallback (full data frame) keyed on this latch + the burst
    // regime; sized as a control peek it would never reach burst accumulation.
    ctx.control_only_receive =
        ctx.is_ofdm && connected_ &&
        control_only_receive_.load(std::memory_order_acquire);
    // A speculative DATA peek may have armed a fixed-CW continuation immediately
    // before the lifecycle entered DISCONNECTING.  Retire that decoder-owned
    // continuation at this decode-thread boundary so teardown always starts with
    // the normal hardened control peek.  Likewise, ignore a sign-only burst marker:
    // DATA groups are not legal during this phase.
    if (ctx.control_only_receive && pending_total_cw_ > 0) {
        LOG_MODEM(INFO,
                  "[%s] Control-only RX: discarding pending %d-CW DATA escalation",
                  log_prefix_.c_str(), pending_total_cw_);
        pending_total_cw_ = 0;
    }
    ctx.burst_latched =
        !ctx.control_only_receive && waveform_ && waveform_->groupStartMarkerLatched();
    ctx.burst_regime_active = burst_transport_rx_;
    const size_t pending_samples = pending_total_cw_ > 0
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(pending_total_cw_))
        : 0;
    const size_t ofdm_control_samples = (ctx.is_ofdm && connected_)
        ? getOFDMControlFrameSamplesForCurrentMode()
        : 0;
    const size_t full_frame_samples = (ctx.is_ofdm && connected_)
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(dataFrameCodewords()))
        : 0;
    ctx.control_frame_samples = mcDpskControlPeekSamples();
    ctx.requirement = decode_policy::selectDecodeSampleRequirement(
        pending_total_cw_,
        ctx.is_ofdm,
        connected_,
        ctx.burst_regime_active,
        ctx.burst_latched,
        pending_samples,
        ofdm_control_samples,
        full_frame_samples,
        ctx.control_frame_samples);
    // A 16-FSK lookahead outranks a pending codeword count: a frame that failed at the DPSK rungs
    // may first have been taken for a fixed CONNECT (pending_total_cw_ = 2), and that 2-CW span
    // would cut the 16-FSK frame the lookahead waits for short again, on every resend
    // (BUG-MFSK-LOOKAHEAD-CUT-BY-CONNECT-WAIT, TNC marathon ITU Good 10 dB: 9 resends lost).
    if (mc_mfsk_lookahead_pending_ && !ctx.is_ofdm &&
        ctx.control_frame_samples > ctx.requirement.samples) {
        ctx.requirement.samples = ctx.control_frame_samples;
    }
    // A rung trial's full-frame slice holds both rungs' frames (INV-DESC-RUNG-PRIOR-001).
    if (decode_policy::isFullFrameRequirement(ctx.requirement.mode)) {
        ctx.requirement.samples = std::max(ctx.requirement.samples, rungTrialSpanSamples());
    }
    // Monitor only: an escalated lone frame's slice holds the longest frame of the session's
    // ladder (setMonitorRungLadder); the demodulation at the rung in use still sees its own span.
    if (ctx.requirement.mode == decode_policy::DecodeSampleMode::PendingCodewords) {
        const size_t ladder = monitorLadderSpanSamples();
        if (ladder > ctx.requirement.samples) {
            ctx.monitor_in_use_samples = ctx.requirement.samples;
            ctx.requirement.samples = ladder;
        }
    }
    ctx.frame_len = ctx.requirement.samples;

    // DIAGNOSTIC (ULTRA_EQ_TRACE=1)
    if (ultra::genie::eqTrace().enabled) {
        std::fprintf(stderr,
                     "[eqtrace] >>> decodeCurrentFrame sync_pos=%zu pending_cw=%d fixed_cw=%d "
                     "req_mode=%d req_samples=%zu ctrl_samples=%zu burst_regime=%d latched=%d\n",
                     sync_position_, pending_total_cw_, fixed_frame_codewords_.load(),
                     static_cast<int>(ctx.requirement.mode), ctx.requirement.samples,
                     ctx.control_frame_samples, ctx.burst_regime_active ? 1 : 0,
                     ctx.burst_latched ? 1 : 0);
    }
}

// Copies the frame's samples from the ring (what has arrived, up to the requirement) and places the
// frame on the absolute and lifetime sample clocks.
void StreamingDecoder::copyFrameFromRing(FrameDecodeAttempt& ctx) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    ctx.frame_sync_abs = sync_controller_.ring_.ringPosToAbsoluteLocked(sync_position_);
    {
        const uint64_t fed = sync_controller_.ring_.total_fed_;
        const uint64_t behind = fed >= ctx.frame_sync_abs ? fed - ctx.frame_sync_abs : 0;
        current_frame_stream_pos_ = lifetime_fed_ >= behind ? lifetime_fed_ - behind : 0;
        fading_stream_pos_ = current_frame_stream_pos_;
    }

    size_t available;
    if (sync_controller_.ring_.write_pos_ >= sync_position_) {
        available = sync_controller_.ring_.write_pos_ - sync_position_;
    } else {
        available = sync_controller_.ring_.buffer_capacity_samples_ - sync_position_ + sync_controller_.ring_.write_pos_;
    }

    ctx.frame_len = std::min(ctx.frame_len, available);
    ctx.frame_truncated = ctx.frame_len < ctx.requirement.samples;

    ctx.frame_buffer.resize(ctx.frame_len);
    for (size_t i = 0; i < ctx.frame_len; i++) {
        ctx.frame_buffer[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + i)];
    }
}

// BUG-BURST-STALE-GEOMETRY (A): a burst group-start frame whose requirement grew between the
// readiness check and this decode is held at SYNC_FOUND while its audio still arrives, so a short
// slice never arms a group one partial frame early. True when the frame is held.
bool StreamingDecoder::holdTruncatedBurstFrame(FrameDecodeAttempt& ctx) {
    // ========================================================================
    // BUG-BURST-STALE-GEOMETRY defect (A): NEVER ARM A BURST GROUP FROM A
    // TRUNCATED FRAME. This is the half that produces the operator-visible
    // TIMEOUT, and it is independent of the stale-constellation half (B).
    // ========================================================================
    // checkIfReadyToDecode released this frame once `available` cleared the
    // requirement IT computed. `available` only grows (write_pos advances,
    // sync_position_ is fixed), so reaching here with frame_len < requirement
    // means the REQUIREMENT GREW between the readiness check and this decode.
    // Two ways that happens, both live:
    //   1. applyPendingConnectedOFDMMode/applyPendingDescriptorDataMode run at the
    //      TOP of the processBuffer iteration that calls us — i.e. strictly after
    //      the SYNC_FOUND iteration that gated on the old profile. A rate change
    //      moves pilot spacing -> bits/symbol -> samples.
    //   2. setFixedFrameCodewords is written from the GUI thread.
    // The damage is silent and structural: burst_next_pos_ and
    // burst_data_start_abs_ are both derived from frame_len, so a short slice
    // shifts the WHOLE group one partial frame early; refreshBurstAirEnd() then
    // inherits it (burst_data_start_abs_ + N*burst_min_block_) and the geometric
    // half-duplex ack interlock opens INSIDE the sender's own key-down — the ack
    // is transmitted into our peer's transmission, is lost, and the sender eats a
    // full ARQ RTO.
    // So: do not decode a truncated burst frame at all. Return to SYNC_FOUND with
    // sync_position_ untouched; checkIfReadyToDecode re-gates on the CURRENT
    // requirement and releases the frame again once the audio has arrived.
    // BOUNDED BY PROGRESS, NOT BY A TIMER. Holding until the
    // readiness timeout expires would DROP the frame to SEARCHING, and on a missed
    // descriptor `have_burst_descriptor_` is false, so neither the group-abandonment
    // backstop NACK nor the anchored-burst backstop would fire — the group would
    // vanish with NO tone-ack at all and the sender would eat the full ARQ RTO (the
    // "refuse to arm" trap in docs/KNOWN_BUGS.md), a strictly worse failure than the
    // truncation. So: hold only while the missing
    // audio is still ARRIVING. The first hold that makes no progress means the peer
    // has stopped transmitting and the frame can never complete — fall through to the
    // truncated decode so the group ARMS and its ack still emits. processBuffer
    // performs exactly one state step per audio wake-up, so a hold costs one wake-up.
    // SCOPE: connected wideband/narrow OFDM burst-regime frames only — the two
    // requirement modes that can arm a group (ConnectedOFDMBurst = marker-latched
    // group start, PendingCodewords = descriptor-declared group start). Peek/control
    // sizing is untouched. In steady state the requirement does not move between the
    // two calls, so this guard is a strict no-op.
    // A held episode is complete as soon as the same frame reaches its full
    // requirement. Clear the ring-position key before decoding it; otherwise a
    // later circular-buffer wrap at the same index can inherit the old episode
    // and falsely take the "audio stopped" fallthrough on its first attempt.
    if (!ctx.frame_truncated && truncation_hold_sync_pos_ != 0) {
        truncation_hold_sync_pos_ = 0;
        truncation_hold_frame_len_ = 0;
    }

    if (ctx.frame_truncated && ctx.is_ofdm && connected_ && ctx.burst_regime_active &&
        (ctx.requirement.mode == decode_policy::DecodeSampleMode::ConnectedOFDMBurst ||
         ctx.requirement.mode == decode_policy::DecodeSampleMode::PendingCodewords)) {
        const bool same_episode = (truncation_hold_sync_pos_ == sync_position_ + 1);
        const bool progressing = !same_episode || ctx.frame_len > truncation_hold_frame_len_;
        if (progressing) {
            // Count and log EPISODES, not retries: one deferral typically re-arms on
            // the next few audio chunks, and a per-retry WARN would spam the log.
            if (!same_episode) {
                truncation_hold_sync_pos_ = sync_position_ + 1;  // +1 so 0 stays "none"
                ++truncated_burst_holds_;
                LOG_MODEM(WARN,
                          "[%s] Burst group-start frame TRUNCATED (%zu < %zu samples) — "
                          "deferring arm (geometry grew between readiness and decode; "
                          "arming here would shift the whole group early). hold #%u",
                          log_prefix_.c_str(), ctx.frame_len, ctx.requirement.samples,
                          truncated_burst_holds_);
            }
            truncation_hold_frame_len_ = ctx.frame_len;
            state_ = DecoderState::SYNC_FOUND;
            return true;
        }
        LOG_MODEM(WARN,
                  "[%s] Burst group-start frame still TRUNCATED (%zu < %zu) and the "
                  "audio STOPPED arriving — proceeding with the short slice so the "
                  "group still arms and still ACKs (a silent drop would cost a full RTO)",
                  log_prefix_.c_str(), ctx.frame_len, ctx.requirement.samples);
        truncation_hold_sync_pos_ = 0;
        truncation_hold_frame_len_ = 0;
    }
    return false;
}

// Invalid connected-OFDM LTS locks are often silence/payload autocorr peaks
// just before the next real LTS. Advancing by a whole frame can skip the real
// frame; advance only far enough to avoid re-locking the same false peak.
void StreamingDecoder::advancePastFalseOFDMLock(const FrameDecodeAttempt& ctx) {
    const int data_preamble = waveform_ ? waveform_->getDataPreambleSamples() : 0;
    const size_t advance = frame_policy::falseOFDMLockAdvanceSamples(
        ctx.frame_len, data_preamble);

    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + advance);
    sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + advance);
    // An MC-DPSK decoder judges an OFDM anchor's lock after its first stage's span (3.6 s): the
    // search walks that span again (BUG-MCDPSK-REWIND-SHED).
    if (!ctx.is_ofdm) {
        sync_controller_.protectFromLoadShedUntilLocked(ctx.frame_sync_abs + ctx.frame_len);
    }
    if (sync_from_warm_timed_window_) {
        noteFrameArrivalSyncMissLocked();
        sync_from_warm_timed_window_ = false;
    }
}

// The PING classifier's window (a disconnected MC-DPSK decoder only): the training span and the
// data-gap span the silence and noise-gap tests read.
void StreamingDecoder::preparePingWindow(FrameDecodeAttempt& ctx) {
    // PING is a disconnected MC-DPSK chirp-only presence probe. Do not run this
    // RMS heuristic for connected OFDM light-preamble frames: valid data/control
    // frames must be accepted or rejected by the demodulator + CRC/FEC path.
    ctx.allow_ping_detection = !connected_ && mode_ == protocol::WaveformMode::MC_DPSK;

    // ROBUST LOW-SNR IDLE PING (#70): the ping/connect classifier is level/ratio-based
    // (kPingMaxDataToTrainingRMSRatio = 0.5). A bare PING is just a chirp with a SILENT
    // data region; at low SNR the broadband noise floods that region (data/train RMS
    // ratio rises to 0.68-0.88) so a real PING reads as a faded CONNECT and is sent to
    // wait for a 4-CW frame that never comes -> no PONG -> never connects. A solid
    // chirp-lock (corr >= floor, gap OK) therefore emits the PING on the chirp signature
    // alone, independent of the data-region level. Only frames that ALREADY tripped the
    // pre-LDPC false-lock reject (low LLR) reach the robust emit, so a cleanly decodable
    // CONNECT/CONNECT_ACK is never short-circuited. Both starvation directions are gated:
    // initiator #27 by bare_chirp_expected_=FALSE during CONNECTING, responder by the
    // noise arm's payload test (INV-PING-SPECTRAL-001: strong high-SNR false syncs on a
    // payload show its concentration and are rejected by the same test).
    // Every MC-DPSK lock reads its window at the profile's symbol length: the idle PING verdict, and
    // the connected decoder's OFDM-anchor test (connectedLockIsOfdmAnchor).
    const size_t mc_dpsk_symbol_samples =
        (!ctx.is_ofdm && waveform_)
            ? static_cast<size_t>(std::max(1, waveform_->getSamplesPerSymbol()))
            : 512;
    ctx.ping_training_skip = 9 * mc_dpsk_symbol_samples;
    ctx.ping_check_samples = std::max(
        frame_policy::kPingRMSCheckSamples, 3 * mc_dpsk_symbol_samples);
    // pingWindowSamples() must equal this span (the readiness gate releases the frame there).
    assert(!ctx.allow_ping_detection ||
           ctx.ping_training_skip + ctx.ping_check_samples == pingWindowSamples());
}

// The noise arm's measurements for a PING-check log line.
static std::string pingGapNoiseSummary(const frame_policy::PingGapNoise& g) {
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

// The noise arm's verdict on this frame's window (INV-PING-SPECTRAL-001): the training, the window
// after it and the frame's two silent spans - the gap between the chirps and the gap after the down
// chirp, read from the ring, kSilenceGuardMs trimmed at each end - judged by ping_gap_spectral.
frame_policy::PingGapNoise StreamingDecoder::evaluatePingGapNoise(const FrameDecodeAttempt& ctx) {
    frame_policy::PingGapNoise out;
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mc || ctx.frame_buffer.size() < ctx.ping_training_skip + ctx.ping_check_samples) {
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
        plan, static_cast<double>(sync_cfo_), ctx.frame_buffer.data(), ctx.ping_training_skip,
        ctx.frame_buffer.data() + ctx.ping_training_skip, ctx.ping_check_samples, silence,
        static_cast<double>(frame_policy::kPingGapInformativeMarginDb), noise_floor.get());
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

// The PING verdict on this frame (frame_policy::evaluatePingFrame): the in-band RMS of the training
// and of the window for the silence test, and the noise arm's verdict.
frame_policy::PingFrameDecision StreamingDecoder::evaluatePingDecision(
    const FrameDecodeAttempt& ctx, bool ldpc_attempted, bool ldpc_decode_succeeded,
    bool ldpc_magic_valid) {
    float data_inband_rms = 0.0f;
    float training_inband_rms = 0.0f;
    // The spectral reading, in every state: the silence test reads its training visibility and
    // payload concentration too.
    frame_policy::PingGapNoise gap_noise = evaluatePingGapNoise(ctx);
    // PROTOCOL-STATE GATE: the noise arm may only classify PING when a bare chirp is PLAUSIBLE
    // (idle / probing — bare_chirp_expected_). While CONNECTING the only chirp-locked frame we
    // expect is the CONNECT_ACK; a deep fade makes its payload read as noise, and PONGing it away
    // destroys the handshake the peer is retrying (a PONG'd faded CONNECT_ACK -> CONNECT retries ->
    // half-open). With the arm off the frame is a plain decode failure -> retries/HARQ do their
    // job. Applied at the single choke point (an unmeasured arm is no noise verdict).
    if (!bare_chirp_expected_.load(std::memory_order_relaxed)) {
        gap_noise.measured = false;
        gap_noise.gap_is_noise = false;
        gap_noise.gap_is_noise_first_contact = false;
        gap_noise.informative = false;
    } else {
        if (!ctx.frame_buffer.empty()) {
            // The silence test's in-band ratio: training and window through the signal-band FIR,
            // one pass over [0, check_end) (the training span settles the filter for the window),
            // each span's level the median of its 5 ms sub-slot powers (crash-robust,
            // frame_policy::medianSubSlotRms).
            FIRFilter gap_filter = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
            const size_t check_start =
                std::min(ctx.ping_training_skip, ctx.frame_buffer.size());
            const size_t check_len =
                std::min(ctx.frame_buffer.size() - check_start, ctx.ping_check_samples);
            // The first 101 outputs are the filter's own start-up transient.
            constexpr size_t kGapFilterSettle = 101;
            constexpr size_t kSub = frame_policy::kPingLevelSubSlotSamples;
            std::vector<double> train_powers, data_powers;
            double acc = 0.0;
            size_t in_sub = 0;
            for (size_t i = 0; i < check_start; ++i) {
                const float y = gap_filter.process(ctx.frame_buffer[i]);
                if (i < kGapFilterSettle) continue;
                acc += static_cast<double>(y) * static_cast<double>(y);
                if (++in_sub == kSub) {
                    train_powers.push_back(acc / static_cast<double>(kSub));
                    acc = 0.0;
                    in_sub = 0;
                }
            }
            acc = 0.0;
            in_sub = 0;
            for (size_t i = check_start; i < check_start + check_len; ++i) {
                const float y = gap_filter.process(ctx.frame_buffer[i]);
                acc += static_cast<double>(y) * static_cast<double>(y);
                if (++in_sub == kSub) {
                    data_powers.push_back(acc / static_cast<double>(kSub));
                    acc = 0.0;
                    in_sub = 0;
                }
            }
            training_inband_rms = frame_policy::medianSubSlotRms(train_powers);
            data_inband_rms = frame_policy::medianSubSlotRms(data_powers);
        }
    }
    return frame_policy::evaluatePingFrame(
        ctx.frame_buffer.data(), ctx.frame_buffer.size(), ctx.ping_training_skip,
        ctx.ping_check_samples, sync_correlation_, sync_chirp_cfo_hz_,
        ldpc_decode_succeeded, ldpc_magic_valid, ldpc_attempted,
        gap_noise, data_inband_rms, training_inband_rms, cfoAcquisitionRangeHz());
}

// Delivers this frame as a PING (queue, frame and ping callbacks, stats) and resumes the search
// past it, never past live audio.
void StreamingDecoder::emitPingFrame(const FrameDecodeAttempt& ctx,
                                     const frame_policy::PingFrameDecision& ping_decision,
                                     bool ldpc_attempted) {
    // A PONG follows (the connection answers a PING while disconnected): from here the
    // initiator's CONNECT may be on the air, and a pre-decode PING verdict needs proof.
    connect_frame_plausible_.store(true, std::memory_order_relaxed);
    LOG_MODEM(INFO, "[%s] PING detected: path1=%d path2=%d ratio=%.3f "
              "chirp_corr=%.3f gap_error=%.1f chirp_cfo=%.2f Hz ldpc_attempted=%d "
              "ldpc_ok=%s magic=%s "
              "SNR=%.1f dB (%s) CFO=%.1f Hz",
              log_prefix_.c_str(), ping_decision.ping_by_silence ? 1 : 0,
              ping_decision.ping_by_chirp_lock ? 1 : 0,
              ping_decision.ratio, ping_decision.chirp_corr,
              sync_gap_error_samples_, ping_decision.chirp_cfo_hz,
              ldpc_attempted ? 1 : 0,
              ldpc_attempted
                  ? (ping_decision.ldpc_decode_succeeded ? "1" : "0")
                  : "skipped",
              ldpc_attempted
                  ? (ping_decision.ldpc_magic_valid ? "1" : "0")
                  : "skipped",
              sync_snr_, snrSourceToString(SNRSource::SYNC_QUALITY), sync_cfo_);

    DecodeResult ping;
    ping.success = true;
    ping.is_ping = true;
    ping.frame_type = v2::FrameType::PING;
    ping.snr_db = sync_snr_;
    ping.snr_source = SNRSource::SYNC_QUALITY;
    ping.sync_quality_db = sync_snr_;
    ping.cfo_hz = sync_cfo_;
    ping.sync_correlation = sync_correlation_;
    ping.ping_training_rms = ping_decision.training_rms;
    ping.ping_data_rms = ping_decision.data_rms;
    ping.ping_data_to_training_ratio = ping_decision.ratio;
    ping.ping_chirp_corr = ping_decision.chirp_corr;
    ping.ping_gap_error_samples = sync_gap_error_samples_;
    ping.ping_by_silence = ping_decision.ping_by_silence;
    ping.ping_by_chirp_lock = ping_decision.ping_by_chirp_lock;
    ping.ping_payload_absence_proven = frame_policy::payloadAbsenceProvenBeforeDecode(ping_decision);
    ping.ping_ldpc_attempted = ldpc_attempted;
    ping.ping_ldpc_decode_succeeded = ping_decision.ldpc_decode_succeeded;
    ping.ping_ldpc_magic_valid = ping_decision.ldpc_magic_valid;

    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        frame_queue_.push(ping);
    }

    if (frame_callback_) {
        frame_callback_(ping);
        if (resetDuringDecode(ctx)) {
            return;
        }
    }
    if (ping_callback_) {
        ping_callback_(sync_snr_, sync_cfo_);
        if (resetDuringDecode(ctx)) {
            return;
        }
    }

    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.pings_received++;
    }

    // Skip past the PING - but never past live audio. A verdict at the PING window comes before
    // a codeword's span has arrived; parking the cursor there put it ahead of the write head and
    // tripped the search's CURSOR-AHEAD guard (an ERROR and a re-anchor on every early verdict).
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        size_t min_frame = static_cast<size_t>(waveform_->getMinSamplesForFrame());
        const size_t live_abs = sync_controller_.ring_.total_fed_;
        const size_t park_abs = std::min(ctx.frame_sync_abs + min_frame, live_abs);
        sync_controller_.ring_.correlation_pos_ =
            sync_controller_.ring_.absoluteToRingLocked(park_abs);
        sync_controller_.ring_.setSearchFloorLocked(park_abs);
        last_decoded_sync_pos_ = sync_position_;
    }

    state_ = DecoderState::SEARCHING;
}

// PATH 2 on the chirp signature: a PING when the frame's chirp lock alone makes it one. True when
// a PING was emitted.
bool StreamingDecoder::tryEmitPingByChirpLock(const FrameDecodeAttempt& ctx, const char* reason,
                                              bool ldpc_attempted) {
    const auto ping_decision = evaluatePingDecision(ctx, ldpc_attempted, false, false);

    LOG_MODEM(INFO, "[%s] PING check PATH2: ratio=%.3f, "
              "chirp_corr=%.3f (floor=%.2f), gap_error=%.1f chirp_cfo=%.2f Hz (max=%.0f Hz), "
              "valid_frame=0, reason=%s, %s "
              "gap_is_noise=%d informative=%d, path1=%d, path2=%d",
              log_prefix_.c_str(), ping_decision.ratio,
              ping_decision.chirp_corr, frame_policy::kPingCorrFloor,
              sync_gap_error_samples_, ping_decision.chirp_cfo_hz,
              cfoAcquisitionRangeHz(),
              reason,
              pingGapNoiseSummary(ping_decision.gap_noise).c_str(),
              ping_decision.gap_is_noise ? 1 : 0,
              ping_decision.gap_test_informative ? 1 : 0,
              ping_decision.ping_by_silence ? 1 : 0,
              ping_decision.ping_by_chirp_lock ? 1 : 0);

    if (ping_decision.ping_by_chirp_lock) {
        emitPingFrame(ctx, ping_decision, ldpc_attempted);
        return true;
    }
    return false;
}

// The PING checks at the PING window, before any decode: PATH 1 (a silent data gap) and the
// noise-gap verdict; a slice that is only the window and no PING waits for the full control
// requirement. True when the frame is finished here (a PING emitted, or held for more audio).
bool StreamingDecoder::decidePingAtWindow(FrameDecodeAttempt& ctx) {
    if (ctx.allow_ping_detection) {
        // PATH 1: clean-cable/AWGN silence after training. LDPC inputs are set
        // true here only to keep the PATH 2 fallback disabled until LDPC has
        // actually been attempted below.
        const auto ping_decision = evaluatePingDecision(ctx, false, true, true);

        LOG_MODEM(INFO, "[%s] PING check: RMS=%.4f, train_RMS=%.4f, "
                  "ratio=%.3f in-band=%.3f (threshold=%.1f), chirp_corr=%.3f, "
                  "gap_error=%.1f, path1=%d, skip=%zu, sync_pos=%zu, %s",
                  log_prefix_.c_str(), ping_decision.data_rms,
                  ping_decision.training_rms, ping_decision.ratio, ping_decision.inband_ratio,
                  frame_policy::kPingMaxDataToTrainingRMSRatio,
                  ping_decision.chirp_corr, sync_gap_error_samples_,
                  ping_decision.ping_by_silence ? 1 : 0,
                  ctx.ping_training_skip, sync_position_,
                  pingGapNoiseSummary(ping_decision.gap_noise).c_str());

        if (ping_decision.ping_by_silence) {
            emitPingFrame(ctx, ping_decision, false);
            return true;
        }
        // The noise arm's verdict on the same window, without waiting a codeword for it: the gap
        // reads as noise (INV-PING-SPECTRAL-001), and either no CONNECT can be on the air yet (this
        // receiver has neither PONGed nor keyed a PING of its own - in a call collision the peer may
        // answer our PING with a CONNECT) or a payload would have stood out above it. Waiting for
        // the CW0 slice to fail instead would hold every PING and PONG below the silence ratio's
        // reach (training under ~5 dB in its band, AWGN <= ~10 dB) one handshake codeword more -
        // 3.4 s per side on 500 Hz, 1.6 s on wideband (BUG-PING-NOISE-VERDICT-AFTER-CW0).
        {
            const auto noise_gap = evaluatePingDecision(ctx, false, false, false);
            const bool connect_may_be_on_air =
                connect_frame_plausible_.load(std::memory_order_relaxed) ||
                own_ping_keyed_.load(std::memory_order_relaxed);
            if (frame_policy::pingVerdictBeforeDecodeAllowed(noise_gap, connect_may_be_on_air) &&
                frame_policy::chirpSignatureReal(noise_gap.chirp_corr, noise_gap.chirp_cfo_hz,
                                                 cfoAcquisitionRangeHz())) {
                LOG_MODEM(INFO, "[%s] PING by noise gap at the window (%s informative=%d)",
                          log_prefix_.c_str(), pingGapNoiseSummary(noise_gap.gap_noise).c_str(),
                          noise_gap.gap_test_informative ? 1 : 0);
                if (!ctx.frame_truncated) ping_window_checked_sync_pos_ = 0;
                emitPingFrame(ctx, noise_gap, false);
                return true;
            }
        }
        // EARLY PING VERDICT: this slice is only the PING window. Not a silent PING, so hold
        // the frame (sync_position_ untouched) for the full control requirement; the CW0 /
        // fixed-CONNECT decode and PATH2 then run exactly as before on the full slice.
        if (ctx.frame_truncated && pending_total_cw_ == 0 &&
            ping_window_checked_sync_pos_ != sync_position_ + 1) {
            ping_window_checked_sync_pos_ = sync_position_ + 1;
            state_ = DecoderState::SYNC_FOUND;
            return true;
        }
        // Full slice: the episode is over. Clear the ring-position key so a later sync at the
        // same ring index (after a wrap) gets its own early check.
        if (!ctx.frame_truncated) ping_window_checked_sync_pos_ = 0;
    }
    return false;
}

// Connected OFDM control-first hypothesis: the slice is demodulated at the control profile and its
// codeword decoded as a control frame or a burst descriptor. A failed candidate is never decoded as
// data in a teardown or inside an active burst group. True when the frame is finished here.
bool StreamingDecoder::runControlFirstOfdmPeek(FrameDecodeAttempt& ctx) {
    // Connected OFDM control-first hypothesis:
    // Try the control profile before using the data profile. OFDM is coherent-only,
    // so control always rides coherent QPSK R1/4 (same receiver family as the data).
    const bool first_pass_ofdm_peek = frame_policy::shouldRunControlFirstOFDMPeek(
        pending_total_cw_, ctx.is_ofdm, connected_, ctx.frame_len,
        getOFDMControlFrameSamplesForCurrentMode());
    if (first_pass_ofdm_peek) {
        constexpr size_t CONTROL_LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
        Modulation saved_mod = current_modulation_;
        CodeRate saved_rate = code_rate_;
        const auto control_profile =
            streaming_control_profile::profileForDataMode(saved_mod);
        bool switched_profile =
            (saved_mod != control_profile.modulation ||
             saved_rate != control_profile.rate);
        const ControlPeekProfile profile{switched_profile, saved_mod, saved_rate};

        if (switched_profile) {
            LOG_MODEM(DEBUG, "[%s] OFDM control-first profile: %s %s (data=%s %s)",
                      log_prefix_.c_str(),
                      modulationToString(control_profile.modulation),
                      codeRateToString(control_profile.rate),
                      modulationToString(saved_mod), codeRateToString(saved_rate));
            waveform_->configure(control_profile.modulation, control_profile.rate);
        }

        waveform_->setFrequencyOffset(ctx.decode_cfo);
        ultra::genie::eqTrace().site = "ctrl-first-peek";
        bool control_ok = processWaveformForCodewords(
            SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()), 1);
        if (control_ok) {
            float lts_signal_power = 1.0f;
            float lts_channel_mag = 1.0f;
            if (hasInvalidOFDMTraining(waveform_.get(), ctx.is_ofdm, connected_,
                                       lts_signal_power, lts_channel_mag)) {
                LOG_MODEM(INFO, "[%s] False control chirp lock rejected: "
                          "lts_signal=%.6f, |H|_avg=%.4f — re-searching",
                          log_prefix_.c_str(), lts_signal_power, lts_channel_mag);
                if (switched_profile) {
                    waveform_->configure(saved_mod, saved_rate);
                }
                advancePastFalseOFDMLock(ctx);
                state_ = DecoderState::SEARCHING;
                return true;
            }

            captureConstellationSnapshot();
            // Taken before the decode: the LTS pair of THIS demodulation (a group-start data frame
            // consumed its one-shot LTS marker here, so it never asks).
            const float step_cfo = waveform_->groupStartMarkerLatched()
                                       ? std::numeric_limits<float>::quiet_NaN()
                                       : frameCfoStepHypothesisHz();
            auto control_soft_bits = waveform_->getSoftBits();
            if (control_soft_bits.size() >= CONTROL_LDPC_BLOCK) {
                if (acceptControlFirstCodeword(ctx, control_soft_bits, profile)) {
                    return true;
                }
                if (retryControlFirstAtCfoStep(ctx, profile, step_cfo)) {
                    return true;
                }
            }
        }

        if (switched_profile) {
            waveform_->configure(saved_mod, saved_rate);
        }

        // DISCONNECTING shares the connected OFDM waveform only so the hardened
        // QPSK R1/4 ACK/control plane remains decodable.  Once that exact control
        // decode has failed, the candidate is not legal teardown traffic.  Never
        // fall through to the generic connected DATA path or arm fixed-CW
        // escalation; advance just as for another false OFDM lock and keep looking
        // for the real ACK.
        if (ctx.control_only_receive) {
            LOG_MODEM(INFO,
                      "[%s] Control-only RX: invalid control candidate rejected; "
                      "DATA fallback suppressed",
                      log_prefix_.c_str());
            pending_total_cw_ = 0;
            // Its anchor's air gate ends with the frame it heads: a peer that has not heard the
            // close resends that frame, and the gate's 12 s ceiling held our retry through every
            // resend (BUG-TEARDOWN-GATE-LIVELOCK).
            boundProvisionalBurstAirGateToFrame(
                static_cast<uint64_t>(ctx.frame_sync_abs),
                static_cast<uint64_t>(ctx.frame_sync_abs) +
                    static_cast<uint64_t>(std::max(
                        0, waveform_->getMinSamplesForCWCount(dataFrameCodewords()))));
            advancePastFalseOFDMLock(ctx);
            state_ = DecoderState::SEARCHING;
            return true;
        }

        // The control-first peek ran and found no valid control frame. INSIDE an
        // active burst group ALL data is decoded at the descriptor-declared size
        // (pending_total_cw_, set on BURST_HEADER), so it never reaches this
        // control-sized peek — a control-sized frame here that is not a valid
        // control frame is noise / a false sync, not a data frame to
        // speculatively decode. Re-search instead of falling through to a data
        // decode (whose control-profile probe + double-demod would poison the
        // *burst's shared* coherent channel estimate — §14.24/§14.25).
        //
        // BUG-TNC-B2F-001: gate on have_burst_descriptor_, NOT merely
        // burst_transport_rx_ (on by default). Otherwise EVERY connected
        // station treats its non-burst interactive DATA (sendBinary → SR-ARQ z=27 short
        // LDPC, the chat/B2F path) as burst-regime noise: a non-burst multi-CW DATA
        // frame carries no descriptor → pending_total_cw_=0 → it enters the control
        // peek, fails it (it is DATA, not control), and is re-searched away here →
        // the receiver syncs cleanly yet delivers NOTHING. The poisoning
        // hazard is specifically a burst's SHARED estimate; a standalone non-burst
        // frame has no group to poison, so it must fall through to the data decode.
        // Only re-search when we are genuinely mid-burst (a descriptor is active).
        if (burst_transport_rx_ && connected_ &&
            sync_controller_.have_burst_descriptor_) {
            handleUnarmedBurstGroupMember(ctx);
            return true;
        }
    }
    return false;
}

// Decodes the control-first codeword and acts on a valid one-codeword control frame: a burst
// descriptor configures the group that follows, any other control frame is delivered. True when
// the frame was consumed.
bool StreamingDecoder::acceptControlFirstCodeword(FrameDecodeAttempt& ctx,
                                                  const std::vector<float>& control_soft_bits,
                                                  const ControlPeekProfile& profile,
                                                  float proven_step_cfo_hz) {
    auto [ok_r14, data_r14] = decodeControlFirstCodeword(ctx, control_soft_bits);
    size_t bpc_r14 = v2::getBytesPerCodeword(CodeRate::R1_4);
    if (ok_r14 && data_r14.size() >= 4
        && data_r14[0] == 0x55 && data_r14[1] == 0x4C) {
        if (data_r14.size() > bpc_r14) data_r14.resize(bpc_r14);
        auto hdr = v2::parseHeader(data_r14);
        if (!(hdr.valid && hdr.total_cw == 1 && v2::isControlFrame(hdr.type))) {
            LOG_MODEM(INFO, "[%s] Control-first frame rejected: hdr_valid=%d "
                      "total_cw=%d type=%s",
                      log_prefix_.c_str(), hdr.valid ? 1 : 0, hdr.total_cw,
                      v2::frameTypeToString(hdr.type));
        }
        if (hdr.valid && hdr.total_cw == 1 && v2::isControlFrame(hdr.type)) {
            if (std::isfinite(proven_step_cfo_hz)) {
                // Decoded only at its own LTS reading: the step is proven before the frame's CFO
                // feedback stores (and may certify) the value it decoded at.
                adoptCrcProvenCfoStep(proven_step_cfo_hz, sync_cfo_, "control frame");
            }
            certifyControlFrameCfo();
            // Self-describing burst (design §14.17): a BURST_HEADER
            // descriptor configures THIS receiver's group decode from
            // the SENDER's declaration (group size, CW/frame, interleave
            // flags), then is consumed internally — not surfaced as a
            // user frame. This is the fix for the cross-station 0/8: the
            // receiver stops guessing the structure from local config.
            if (hdr.type == v2::FrameType::BURST_HEADER) {
                consumeBurstDescriptor(ctx, hdr, data_r14, profile);
                return true;  // consumed; the data group follows next
            }
            deliverControlFirstFrame(ctx, hdr, data_r14, profile);
            return true;
        }
    }
    return false;
}

// INV-CFO-007, BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION: the control-first codeword failed at the
// session's CFO and its own LTS pair read a CFO the prior cannot explain (lts_cfo::stepHypothesisHz).
// Demodulated once more at that CFO; a valid control frame there proves the link's frequency moved
// (acceptControlFirstCodeword adopts the step before the frame's CFO feedback). Once per frame,
// never for a frame that decoded. True when the frame was consumed.
bool StreamingDecoder::retryControlFirstAtCfoStep(FrameDecodeAttempt& ctx,
                                                  const ControlPeekProfile& profile,
                                                  float step_cfo_hz) {
    constexpr size_t CONTROL_LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (!std::isfinite(step_cfo_hz)) {
        return false;
    }
    ++cfo_step_redecodes_;
    const float held_cfo = ctx.decode_cfo;
    waveform_->setFrequencyOffset(step_cfo_hz);
    ultra::genie::eqTrace().site = "ctrl-first-cfo-step";
    if (!processWaveformForCodewords(
            SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()), 1)) {
        return false;
    }
    captureConstellationSnapshot();
    auto bits = waveform_->getSoftBits();
    if (bits.size() >= CONTROL_LDPC_BLOCK) {
        ctx.decode_cfo = step_cfo_hz;
        if (acceptControlFirstCodeword(ctx, bits, profile, step_cfo_hz)) {
            return true;
        }
        ctx.decode_cfo = held_cfo;
    }
    LOG_MODEM(INFO,
              "[%s] CFO-step hypothesis: control-first frame failed at %.2f Hz and at its own LTS "
              "reading %.2f Hz (%+.2f Hz): no step",
              log_prefix_.c_str(), held_cfo, step_cfo_hz, step_cfo_hz - held_cfo);
    return false;
}

// The control-first codeword's LDPC decode (R1/4, reduced retry budget), behind an LLR pre-screen
// outside connected OFDM, and a second decode with the burst descriptor's fixed bits pinned when
// the plain one yields no frame (INV-DESC-KNOWN-001).
std::pair<bool, Bytes> StreamingDecoder::decodeControlFirstCodeword(
    const FrameDecodeAttempt& ctx, const std::vector<float>& control_soft_bits) {
    constexpr size_t CONTROL_LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    // LLR pre-screen: skip the 1-CW decode (~85ms incl. retries)
    // when the soft bits look like noise. Real ACKs cluster well
    // above this threshold; false-sync attempts cluster near 1.
    // NOT in a connected OFDM session (BUG-CONTROL-PRESCREEN-DROPS-DESCRIPTORS):
    // its frames are found by frame-structure detection (one false
    // alarm an hour) or an anchored search, and a real weak descriptor reads below
    // the threshold - in measure_ack_fer desc_light, ITU Good, the prescreen kept
    // only 37 % of the acquired descriptors at 5 dB and 49 % at 7 dB, where the
    // decode itself recovers 69 % and 77 %; on AWGN at 5 dB (|llr| 1.0-1.2) it
    // dropped them all. The LDPC decode and the CRC are the arbiters there.
    std::pair<bool, Bytes> control_decode = {false, {}};
    const float llr_avg = signal_policy::meanAbsLLR(
        control_soft_bits.data(), CONTROL_LDPC_BLOCK);
    const bool prescreen_applies = !(connected_ && ctx.is_ofdm);
    if (prescreen_applies && llr_avg < signal_policy::kMinLLRForSingleCWDecode) {
        ultra::timing::globalDecoderProfile()
            .low_llr_1cw_skipped_control_first
            .fetch_add(1, std::memory_order_relaxed);
        // Record skipped calls under fail for threshold telemetry.
        ultra::timing::globalDecoderProfile()
            .llr_dist_control_first.record(llr_avg, false);
    } else {
        ultra::timing::ScopedTimer _profile_(
            ultra::timing::globalDecoderProfile().control_first_1cw);
        // Reduced retry budget (2 instead of 4) for the control decode path:
        // a lost control frame is recoverable via ARQ, while each extra retry
        // costs ~22 ms, on every control frame of a transfer.
        control_decode = robustDecodeSingleCW(
            control_soft_bits.data(), CONTROL_LDPC_BLOCK,
            CodeRate::R1_4, log_prefix_.c_str(),
            ultra::timing::SingleCWCallSite::ControlFirst,
            /*max_retries=*/2);
        ultra::timing::globalDecoderProfile()
            .llr_dist_control_first.record(llr_avg, control_decode.first);
    }
    auto [ok_r14, data_r14] = control_decode;
    // INV-DESC-KNOWN-001: a group's descriptor that the plain decode lost gets a
    // second decode with its protocol-fixed bits pinned (~2 dB on a fading channel).
    // Connected OFDM only: descriptors exist nowhere else.
    const bool plain_control_frame =
        ok_r14 && data_r14.size() >= 4 && data_r14[0] == 0x55 && data_r14[1] == 0x4C;
    if (!plain_control_frame && connected_ && ctx.is_ofdm &&
        descriptor_known_bits_enabled_) {
        auto pinned = decodeBurstDescriptorWithKnownBits(control_soft_bits.data());
        if (pinned.first) {
            const bool plain_decoded = ok_r14;
            ok_r14 = true;
            data_r14 = std::move(pinned.second);
            ++descriptor_known_bit_rescues_;
            LOG_MODEM(INFO,
                      "[%s] Burst descriptor recovered with its fixed bits pinned "
                      "(plain decode %s, |llr|_avg=%.2f; rescue #%u)",
                      log_prefix_.c_str(), plain_decoded ? "not a frame" : "failed",
                      llr_avg, descriptor_known_bit_rescues_);
        }
    }

    if (ok_r14 && !(data_r14.size() >= 4 && data_r14[0] == 0x55 &&
                    data_r14[1] == 0x4C)) {
        // A converged codeword that is not a frame (a wrong codeword at low SNR, or a
        // whitening mismatch): logged so a lost control frame can be told apart.
        LOG_MODEM(INFO, "[%s] Control-first codeword decoded but not a frame "
                  "(%zu bytes, first %02X %02X, |llr|_avg=%.2f)",
                  log_prefix_.c_str(), data_r14.size(),
                  data_r14.size() > 0 ? data_r14[0] : 0,
                  data_r14.size() > 1 ? data_r14[1] : 0, llr_avg);
    }
    return {ok_r14, std::move(data_r14)};
}

// A CRC-valid connected OFDM control frame feeds its CFO back to the tracker, certified when its
// common-phase measurement is fine enough for a certificate.
    // BUG-CLASSIC-CFO-CERT: the control-first path
    // returns before the common post-demod CFO feedback below.
    // Without this it would violate CFOTracker's feedback invariant
    // and leave pilot_seeded=false after a preceding 0/N
    // group revoked the warm certificate.  A CRC/LDPC-valid
    // connected OFDM control frame proves both this demodulation
    // and its pilot-refined CFO.  Feed the residual back and
    // certify it before BURST_HEADER hands off to the following
    // DATA anchor (or a synchronous protocol callback can reset
    // the decoder).
    // UNCLAMPED: the per-update drift clamp guards the
    // tracker against UNVERIFIED pilot residuals. This frame is CRC/LDPC
    // valid, so the CFO it decoded with (pre-correction + LTS/pilot
    // residual) is proven and is what gets certified. Clamping it first
    // would certify an intermediate instead (e.g. an LTS-corrected 2.7 Hz
    // dual-chirp phantom stored as 0.7 Hz after a 2.0 Hz clamp), leaving the
    // group's DATA frames off with a "certified" prior that the LTS stage
    // then (correctly) refuses to correct.
    // BUG-CONTROL-CFO-CERT-PRECISION: the CRC proves the
    // demodulation, not the CFO to a certificate's precision. With no
    // per-symbol pilot CFO tracker, the frame's CFO is its prior plus any
    // LTS correction, and CPE correction lets one R1/4 codeword decode ~2 Hz
    // off. What the frame does measure is its common-phase slope
    // (cpe_cfo.hpp): significant, it corrects the value; and the value is
    // certified only when that measurement is fine enough for a certificate
    // (K_LTS <= 0.1, cpe_cfo::certifies). A coarser frame keeps the value
    // tracked, uncertified, so the LTS stage still corrects it.
void StreamingDecoder::certifyControlFrameCfo() {
    const auto control_measured = waveform_->getFrameCfoMeasurement();
    const bool control_cpe_significant = cpe_cfo::significant(
        control_measured.cpe,
        lts_cfo::significanceThreshold(control_measured.cpe.symbols - 1));
    const float control_residual_cfo =
        waveform_->estimatedCFO() +
        (control_cpe_significant
             ? static_cast<float>(control_measured.cpe.cfo_hz) : 0.0f);
    const float control_current_cfo = cfo_tracker_.tracked();
    const auto control_cfo_update = cfo_tracker_.ingestPilotCfo(
        control_residual_cfo, control_current_cfo, /*clamp_drift=*/false);
    sync_cfo_ = control_cfo_update.accepted_cfo;
    const bool control_certifies =
        cpe_cfo::certifies(control_measured) &&
        cpe_cfo::confirms(control_measured.cpe, control_cpe_significant,
                          lts_cfo::kSignificanceSigmas);
    if (control_certifies) {
        cfo_tracker_.certifyWarm();
    }
    LOG_MODEM(INFO,
              "[%s] Classic OFDM control CFO %s: %.2f Hz "
              "(measured=%.2f, CPE %+.2f +- %.2f Hz over %d "
              "symbols%s, LTS sigma %.2f Hz)",
              log_prefix_.c_str(),
              control_certifies ? "certified" : "kept uncertified",
              sync_cfo_, control_residual_cfo, control_measured.cpe.cfo_hz,
              control_measured.cpe.sigma_hz, control_measured.cpe.symbols,
              control_cpe_significant ? " applied" : "",
              control_measured.lts_sigma_hz);
}

// Consumes a decoded BURST_HEADER: applies the sender's declared group geometry and rate, hands the
// warm sync to the data group that follows (or arms its full anchor), and notifies the protocol of
// the sender's window anchor and a mode hop. The descriptor is never surfaced as a frame.
void StreamingDecoder::consumeBurstDescriptor(FrameDecodeAttempt& ctx, const v2::HeaderInfo& hdr,
                                              const Bytes& data_r14,
                                              const ControlPeekProfile& profile) {
    // DESC-SWITCH (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §5.1):
    // a descriptor whose mod/rate differs from the current data
    // mode is a MODE-HOP announcement. Captured here, consumed
    // below at (a) the warm-handoff decision (demote: the pilot/
    // carrier geometry changed, stale |H| would be garbage — expect
    // the full anchor the sender is guaranteed to have sent) and
    // (b) the decoder→protocol notification, fired after all
    // decoder-local locks are released.
    BurstDescriptorRx desc;
    desc.hop_mod = current_modulation_;
    desc.hop_rate = code_rate_;
    applyBurstDescriptor(ctx, hdr, data_r14, desc);
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.frames_decoded++;
    }
    noteFrameArrivalSuccess(ctx.frame_sync_abs, ctx.frame_sync_abs + ctx.frame_len);
    if (resetDuringDecode(ctx)) {
        return;
    }
    // CRITICAL: restore the data waveform profile. Decoding
    // the descriptor switched the waveform to the 1-CW control
    // profile (control modulation/pilots). If we return without
    // restoring, the following group-start DATA frame is sized
    // and demodulated with the control-profile pilot geometry,
    // so getMinSamplesForCWCount() is one OFDM symbol short
    // (e.g. 31104 vs 32256) → the group-start demodulates 27
    // symbols instead of 28 → deinterleave fails 0/4 on every
    // logical frame. This mirrors the normal control-decode
    // path's profile restore.
    if (profile.switched) {
        waveform_->configure(profile.saved_mod, profile.saved_rate);
    }
    // Advance past the descriptor frame so the search resumes
    // at the data group that follows — otherwise the LTS
    // detector re-locks the descriptor anchor and re-decodes it
    // forever. Reset frame-arrival tracking and expect the
    // group's anchor fresh, identical to the no-descriptor sync
    // path (mirrors the FILE_CANCEL control handling) — unless
    // the warm handoff below keeps the descriptor's warm timing.
    //
    // A consumed BURST_HEADER is SUBSTANTIVE peer-TX
    // evidence (a decoded descriptor cannot come from noise).
    stampRxSubstantive();
    // The standard group/ack path owns this burst now.
    anchored_burst_backstop_armed_ = false;
    anchored_burst_payload_seen_ = false;
    // §16.8: BURST_HEADER-consume snapshot (instrumentation).
    // Logs the warm-sync state we held when the next group's
    // BURST_HEADER arrived (just before we throw it away with
    // resetFrameArrivalTrackingLocked + sync_controller_.expect_full_ofdm_anchor_).
    // Pair with the end-of-group snapshot in
    // streaming_burst_interleave.cpp to compute the gap delta
    // (Δphase, Δconf, Δcfo, elapsed samples). Multi-group
    // file transfer trace.
    LOG_MODEM(INFO,
        "[%s] s16-snapshot pre-reset (BURST_HEADER consumed) "
        "group_seq=%u phase=%s misses=%d conf=%.2f "
        "last_cfo=%.2f next_expected=%llu last_frame_end=%llu "
        "expect_full_anchor=%d frame_sync_abs=%llu frame_len=%zu",
        log_prefix_.c_str(),
        static_cast<unsigned>(last_burst_group_seq_),
        arrival_policy::warmSyncPhaseName(sync_controller_.derivePhase()),
        sync_controller_.consecutiveSyncMisses(),
        sync_controller_.frameArrivalConfidence(),
        cfo_tracker_.tracked(),
        static_cast<unsigned long long>(sync_controller_.next_expected_frame_sample_),
        static_cast<unsigned long long>(sync_controller_.lastFrameEndSample()),
        sync_controller_.expect_full_ofdm_anchor_ ? 1 : 0,
        static_cast<unsigned long long>(ctx.frame_sync_abs),
        ctx.frame_len);
    handOffDescriptorWarmSync(ctx, desc);
    // DESC-SWITCH §5.1: a mode-hop descriptor
    // drives the PROTOCOL layer too (RX applyDataMode: window/
    // timers/chunk capacity follow the announced mode). Fired here
    // — after every decoder-local lock scope above has closed —
    // into the same decoder-thread → ProtocolEngine-mutex path
    // burst_group_callback_ uses (§6 row 11: no new concurrency
    // class; the demod config itself applies at the top of the
    // next processBuffer via the pending_descriptor_* channel).
    // The sender's window anchor first: the era this group's
    // frames belong to is fixed before any of them is processed.
    if (desc.window_anchor.present &&
        burst_window_anchor_callback_) {
        burst_window_anchor_callback_(desc.window_anchor.epoch,
                                      desc.window_anchor.base_low);
    }
    if (desc.mode_hop && descriptor_mode_change_callback_) {
        descriptor_mode_change_callback_(
            desc.hop_mod, desc.hop_rate,
            desc.hop_cw);
    }
    state_ = DecoderState::SEARCHING;
}

// Applies a burst descriptor's declaration to this receiver: group size, codewords per frame,
// interleaver, a pending rate change (a mode hop), the group's expected start, and the sender's
// window anchor.
void StreamingDecoder::applyBurstDescriptor(const FrameDecodeAttempt& ctx,
                                            const v2::HeaderInfo& hdr, const Bytes& data_r14,
                                            BurstDescriptorRx& desc) {
    if (auto cf = v2::ControlFrame::deserialize(data_r14)) {
        const auto bi = cf->getBurstHeaderInfo();
        desc.current_group_full_anchor =
            bi.current_group_full_anchor;
        if (bi.group_size >= 2) {
            setBurstGroupSizeFromDescriptor(bi.group_size);
        }
        if (bi.cw_per_frame >= 1) {
            setFixedFrameCodewords(bi.cw_per_frame);
        }
        setCarrierLdpcInterleaver(bi.carrier_ldpc);
        // §14.36: the descriptor's declared rate is
        // authoritative — when the sender adapts mid-transfer
        // (chunk-at-rate), the next group's frames are sized
        // for bi.code_rate, NOT our negotiated start rate. We
        // must reconfigure the decoder to that rate before
        // demodulating the group, or it decodes at the wrong
        // K and fails 0/8 on every adapted resend.
        if (bi.code_rate != code_rate_ ||
            bi.modulation != current_modulation_) {
            // DEFER the configure() to
            // the top of the NEXT processBuffer call via
            // pending_descriptor_*. Calling configure()
            // here (inside a downstream scoped lock that
            // doesn't cover the rest of the loop) swapped
            // modulator_/demodulator_/chirp_sync_ while
            // other paths still held references —
            // SIGSEGV in HilbertTransform::process.
            LOG_MODEM(INFO,
                "[%s] Burst descriptor rate change pending: %s -> %s",
                log_prefix_.c_str(),
                codeRateToString(code_rate_),
                codeRateToString(bi.code_rate));
            pending_descriptor_mod_ = bi.modulation;
            pending_descriptor_rate_ = bi.code_rate;
            pending_descriptor_rate_change_ = true;
            pending_descriptor_from_air_ = true;
            // DESC-SWITCH: same differ-condition = the hop.
            desc.mode_hop = true;
            desc.hop_mod = bi.modulation;
            desc.hop_rate = bi.code_rate;
            desc.hop_cw =
                (bi.cw_per_frame >= 1) ? bi.cw_per_frame : 0;
        }
        // Declare the data size so the immediately-following
        // group-start frame is sized as a full data frame
        // (PendingCodewords requirement) instead of a
        // control-sized peek. This stops the group-start from
        // entering the control-first peek path, whose
        // control-profile probe double-demodulated the frame
        // and poisoned the coherent channel estimate
        // (near-erasure LLRs, 0/8 deinterleave — §14.24 bug B).
        // The negated-LTS marker still triggers accumulation;
        // this only fixes the buffer sizing + decode profile.
        if (bi.cw_per_frame >= 1) {
            pending_total_cw_ = bi.cw_per_frame;
        }
        sync_controller_.last_burst_descriptor_ = bi;
        sync_controller_.have_burst_descriptor_ = true;
        // The descriptor names this burst's rung: the commanded rung is no longer in doubt for it
        // (INV-DESC-RUNG-PRIOR-001; a hop to it makes it the rung in use).
        settleRungPrior("its descriptor names the burst's rung", bi.modulation, bi.code_rate);
        // Its group: right after this descriptor, behind at most a full
        // chirp+LTS anchor (BUG-STRUCTURE-LOCK-STALE-GROUP-WAIT).
        sync_controller_.declared_group_start_abs_ =
            static_cast<uint64_t>(ctx.frame_sync_abs) + ctx.frame_len +
            static_cast<uint64_t>(
                std::max(0, waveform_->getPreambleSamples()));
        sync_controller_.declared_group_frames_ =
            static_cast<int>(bi.group_size);
        // Backstop-NACK window: HEADNULL
        // drops count PER descriptor-declared group.
        headnull_resync_drop_count_ = 0;
        // The descriptor's header seq carries the sender's
        // window anchor (INV-DESC-WINDOW-001): its move epoch
        // and tx base, handed to the protocol below. The group
        // number the logs and the GUI show is that base (it
        // advances with delivery); a descriptor without an
        // anchor keeps the old field as it was.
        desc.window_anchor =
            protocol::descriptor_window_anchor::unpack(hdr.seq);
        last_burst_group_seq_ =
            desc.window_anchor.present
                ? static_cast<uint16_t>(
                      desc.window_anchor.base_low & 0x3Fu)
                : hdr.seq;
        ++descriptors_consumed_;
        LOG_MODEM(INFO,
            "[%s] Burst descriptor RX: group=%u cw/frame=%u cldpc=%d current_anchor=%s",
            log_prefix_.c_str(), bi.group_size, bi.cw_per_frame,
            bi.carrier_ldpc ? 1 : 0,
            bi.current_group_full_anchor ? "FULL" : "LIGHT");
    }
}

// After a descriptor: keeps the warm sync for the group that follows when it is WARM and no full
// anchor or mode hop is announced, else resets frame-arrival tracking and arms the full-anchor
// search; the search resumes past the descriptor either way.
void StreamingDecoder::handOffDescriptorWarmSync(const FrameDecodeAttempt& ctx,
                                                 const BurstDescriptorRx& desc) {
    // Warm handoff: if the BURST_HEADER's noteFrameArrivalSuccess
    // promoted warm-sync to WARM (with positive confidence), SKIP
    // the reset. The warm timing seeded by the BURST_HEADER (which
    // arrived inside its own anchor) carries into the data group
    // that immediately follows; the sender (streaming_encoder.cpp)
    // uses light LTS for group-start data instead of a redundant
    // second full chirp+LTS. Falls back to the reset path when
    // warm-sync isn't actually WARM (sync miss path), or when
    // sync_controller_.expect_full_ofdm_anchor_ was already true going in
    // (handshake / cold acquisition still pending).
    //
    // A MODE-HOP descriptor DEMOTES warm-handoff for the group that
    // follows — the mod/rate change moves the pilot/carrier geometry,
    // so the warm |H| estimate is stale by construction. CONTRACT
    // SYMMETRY: the SENDER arms a full chirp+LTS anchor on EVERY
    // mode commit, so a mode-hop descriptor means a FULL anchor is
    // coming — the receiver MUST demote warm-handoff and expect it
    // (the reset path below arms expect_full_ofdm_anchor_). Keeping
    // a warm-light expectation instead lets the unexpected chirp
    // shift the group start and warm-predicted frame positions
    // decode garbage. Same-mode headers (no hop) still ride the
    // warm path.
    // The declared group starts right after this descriptor: a full anchor
    // (chirp + LTS) or a light LTS, then its first member. The search must
    // reach that span even if this descriptor was decoded late
    // (protectFromLoadShedUntilLocked).
    const size_t descriptor_group_anchor_span =
        static_cast<size_t>(std::max(0, waveform_->getPreambleSamples()));
    const bool warm_handoff_eligible =
        decode_policy::keepDescriptorWarmHandoff(
            sync_controller_.derivePhase() ==
                arrival_policy::WarmSyncPhase::WARM,
            sync_controller_.frameArrivalConfidence(),
            desc.current_group_full_anchor,
            desc.mode_hop);
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (warm_handoff_eligible) {
            // KEEP warm state. Just advance the search
            // window past the BURST_HEADER so the data
            // group is picked up next.
            sync_controller_.expect_full_ofdm_anchor_ = false;
            sync_controller_.clearRejectStreak();
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
                sync_position_ + ctx.frame_len);
            sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
            sync_controller_.protectFromLoadShedUntilLocked(
                ctx.frame_sync_abs + ctx.frame_len + descriptor_group_anchor_span);
            last_decoded_sync_pos_ = sync_position_;
        } else {
            sync_from_warm_timed_window_ = false;
            resetFrameArrivalTrackingLocked();
            sync_controller_.expect_full_ofdm_anchor_ = true;
            sync_controller_.announced_chirp_anchor_ =
                desc.current_group_full_anchor;
            sync_controller_.clearRejectStreak();
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
                sync_position_ + ctx.frame_len);
            sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
            sync_controller_.protectFromLoadShedUntilLocked(
                ctx.frame_sync_abs + ctx.frame_len + descriptor_group_anchor_span);
            last_decoded_sync_pos_ = sync_position_;
        }
    }
    if (warm_handoff_eligible) {
        LOG_MODEM(INFO,
            "[%s] s16-warm-handoff: KEPT warm state across "
            "BURST_HEADER consume (phase=%s conf=%.2f cfo=%.2f); "
            "expecting light LTS for data group",
            log_prefix_.c_str(),
            arrival_policy::warmSyncPhaseName(sync_controller_.derivePhase()),
            sync_controller_.frameArrivalConfidence(),
            cfo_tracker_.tracked());
    } else if (desc.current_group_full_anchor) {
        LOG_MODEM(INFO,
            "[%s] BURST_HEADER announces full chirp+LTS for "
            "current DATA group; arming full-anchor search",
            log_prefix_.c_str());
    }
    // §16.8: post-reset snapshot. What did we throw
    // away?
    LOG_MODEM(INFO,
        "[%s] s16-snapshot post-reset phase=%s misses=%d "
        "conf=%.2f last_cfo=%.2f expect_full_anchor=%d",
        log_prefix_.c_str(),
        arrival_policy::warmSyncPhaseName(sync_controller_.derivePhase()),
        sync_controller_.consecutiveSyncMisses(),
        sync_controller_.frameArrivalConfidence(),
        cfo_tracker_.tracked(),
        sync_controller_.expect_full_ofdm_anchor_ ? 1 : 0);
}

// Delivers a decoded connected OFDM control frame (ACK, NACK, MODE_CHANGE, ...) and resumes the
// search past it; a FILE_CANCEL also forces a full anchor for the next frame.
void StreamingDecoder::deliverControlFirstFrame(FrameDecodeAttempt& ctx, const v2::HeaderInfo& hdr,
                                                const Bytes& data_r14,
                                                const ControlPeekProfile& profile) {
    DecodeResult control_result;
    control_result.success = true;
    control_result.frame_data = data_r14;
    control_result.frame_type = hdr.type;
    control_result.snr_db = sync_snr_;
    control_result.cfo_hz = sync_cfo_;
    control_result.codewords_ok = 1;
    control_result.codewords_failed = 0;
    populateDecodeMetrics(control_result, ctx.is_ofdm,
                          waveform_ ? waveform_->estimatedCFO() : sync_cfo_);

    // A control frame can arrive while the receiver is waiting
    // for the peer's full-anchored DATA burst. It is a complete
    // standalone transmission, so do not expose the conservative
    // DATA-burst gate to its synchronous protocol callback.
    clearProvisionalBurstAirGate();
    control_result.physical_turn_complete = true;
    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        frame_queue_.push(control_result);
    }
    if (frame_callback_) {
        frame_callback_(control_result);
    }
    if (resetDuringDecode(ctx)) {
        return;
    }
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.frames_decoded++;
    }

    // Connected ACK/NACK/MODE_CHANGE frames use the short
    // hardened control profile; keep the adaptation meter
    // tied to data-channel frames after the link is up.
    if (!connected_) {
        noteFadingIndex(sessionFadingIndex(/*channel_evidence_ok=*/false));
    }

    if (profile.switched) {
        waveform_->configure(profile.saved_mod, profile.saved_rate);
    }

    const bool file_cancel_control =
        hdr.type == v2::FrameType::FILE_CANCEL;
    if (!file_cancel_control) {
        noteFrameArrivalSuccess(ctx.frame_sync_abs, ctx.frame_sync_abs + ctx.frame_len);
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_from_warm_timed_window_ = false;
        if (file_cancel_control) {
            resetFrameArrivalTrackingLocked();
            sync_controller_.expect_full_ofdm_anchor_ = true;
            sync_controller_.clearRejectStreak();
        } else {
            // A pending connected full-anchor request is for
            // the next DATA burst after a turn/control
            // boundary. ACK/NACK/control repeats may arrive
            // first; decoding them must not consume that
            // DATA re-anchor latch.
            if (sync_controller_.expect_full_ofdm_anchor_) {
                LOG_MODEM(INFO,
                          "[%s] OFDM control %s decoded; preserving pending full DATA anchor",
                          log_prefix_.c_str(),
                          v2::frameTypeToString(hdr.type));
            }
        }
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + ctx.frame_len);
        sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
        last_decoded_sync_pos_ = sync_position_;
    }

    LOG_MODEM(INFO, "[%s] OFDM control-profile decode SUCCESS (%s seq=%d)",
              log_prefix_.c_str(), v2::frameTypeToString(hdr.type), hdr.seq);
    if (file_cancel_control) {
        LOG_MODEM(INFO,
                  "[%s] FILE_CANCEL decoded; forcing full OFDM anchor for next frame",
                  log_prefix_.c_str());
    }
    state_ = DecoderState::SEARCHING;
}

// A clean member of an active burst group that never armed: late-join accumulation at it when its
// frame is in the ring, else it is consumed without decode (a HEADNULL drop); once the drops
// exhaust the declared group, an empty finalize sends the backstop NACK.
void StreamingDecoder::handleUnarmedBurstGroupMember(const FrameDecodeAttempt& ctx) {
    // LATE-JOIN recovery (docs/DESC_ARMED_ACCUMULATION_DESIGN_2026_07_05.md): instead of
    // dropping this clean group-member, arm accumulation AT it using the
    // latched descriptor geometry; finalize tail-anchors with head
    // erasures. Falls through to the drop when the member's full
    // data frame is not yet in the ring (the next member retries).
    if (lateJoinBurstAccumulation(ctx.frame_sync_abs)) {
        return;  // armed at this member; the slicer owns the rest of the group
    }
    // BUG-BURST-HEADNULL-DROP observability: when the group
    // HEAD (marker frame) is nulled, accumulation never arms and every
    // clean mid-group frame lands here and is re-searched away with no
    // decode attempt and no ACK credit — without this log a strong frame
    // vanishes silently. The
    // re-search itself stays (the §14.24 estimate-poisoning guard is
    // load-bearing); this counter makes the drop measurable. Recovery
    // (enter accumulation from any group-member sync with the head
    // erasure-marked) is LATE-JOIN above.
    ++headnull_resync_drop_count_;
    LOG_MODEM(INFO,
              "[%s] [HEADNULL] sync-accepted frame consumed without decode "
              "attempt (group not armed; drop #%u)",
              log_prefix_.c_str(), headnull_resync_drop_count_);
    // GROUP-ABANDONMENT BACKSTOP NACK: when the drops exhaust the
    // descriptor-declared group (every member frame consumed unarmed), the
    // sender would otherwise hear NOTHING — no finalize, no ACK — and eat a
    // full burst-RTO. Synthesize an EMPTY finalize (mask 0) so the normal
    // group-ack path emits a fast NACK (~one group period instead of the
    // RTO) without corrupting group geometry. group size >= 2 guaranteed
    // by have_burst_descriptor_.
    {
        const int declared = std::max(2, burst_group_size_);
        if (static_cast<int>(headnull_resync_drop_count_) >= declared &&
            burst_soft_buffer_.empty() && burst_group_callback_) {
            LOG_MODEM(WARN,
                      "[%s] [HEADNULL] declared group (%d) exhausted unarmed — "
                      "synthesizing empty finalize (backstop NACK)",
                      log_prefix_.c_str(), declared);
            headnull_resync_drop_count_ = 0;
            clearActiveBurstDescriptorGeometry();
            finalizeGroupEvmSnr(/*geometry_proven=*/true, declared);
            burst_group_callback_(/*group_seq=*/0, {}, /*all_ok=*/false,
                                  /*quality=*/0.0f, /*frame_mask=*/0,
                                  static_cast<uint8_t>(declared),
                                  /*geometry_proven=*/true);
        }
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + ctx.frame_len);
        sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
    }
    state_ = DecoderState::SEARCHING;
}

// Demodulates the slice at the session's data profile (with the burst-marker timing retry) and
// takes its soft bits. False when the frame is finished here: no demodulation, or an invalid LTS
// (a false lock).
bool StreamingDecoder::demodulateDataFrame(FrameDecodeAttempt& ctx) {
    // Data frame - process audio to get soft bits
    waveform_->setFrequencyOffset(ctx.decode_cfo);

    ctx.decode_start = std::chrono::steady_clock::now();
    last_handshake_signature_z_ = 0.0;  // set by this frame's M-FSK handshake attempt, if any
    ctx.expected_codewords = expectedOFDMCodewordsForSamples(ctx.frame_buffer.size());
    ultra::genie::eqTrace().site = "data-main";
    bool ok = processWaveformForCodewords(
        SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()), ctx.expected_codewords);

    if (!ok) {
        LOG_MODEM(DEBUG, "[%s] process() failed", log_prefix_.c_str());
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + ctx.frame_len);
            sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
        }
        state_ = DecoderState::SEARCHING;
        return false;
    }

    // If the LTS detector locked early on a marked burst group, the first
    // physical block is the one most likely to poison the deinterleaver. Retry
    // that block from the timing-slope-corrected origin before collecting LLRs.
    // The negated-LTS marker signals a burst GROUP-START, which the encoder emits for
    // every group. Group accumulation triggers on the marker inside the burst-transport
    // regime (never a stray non-file frame); each physical frame is one logical frame,
    // so per-frame survival is meaningful.
    ctx.burst_marker = connected_ && ctx.is_ofdm
                       && protocol::isOFDMMode(mode_)
                       && waveform_->groupStartMarkerLatched()
                       && burst_transport_rx_;
    if (ultra::phyDiagnosticsEnabled() && connected_ && ctx.is_ofdm
        && mode_ == protocol::WaveformMode::OFDM_CHIRP) {
        std::ostringstream oss;
        oss << "burst_rx_check was_bi=" << (waveform_->groupStartMarkerLatched() ? 1 : 0)
            << " marker=" << (ctx.burst_marker ? 1 : 0);
        ultra::phyDiagLine(oss.str());
    }
    if (ctx.burst_marker) {
        retryBurstMarkerFrameTiming(ctx);
    }

    float lts_signal_power = 1.0f;
    float lts_channel_mag = 1.0f;
    if (hasInvalidOFDMTraining(waveform_.get(), ctx.is_ofdm, connected_,
                               lts_signal_power, lts_channel_mag)) {
        LOG_MODEM(INFO, "[%s] False chirp lock rejected: "
                  "lts_signal=%.6f, |H|_avg=%.4f — re-searching",
                  log_prefix_.c_str(), lts_signal_power, lts_channel_mag);
        advancePastFalseOFDMLock(ctx);
        state_ = DecoderState::SEARCHING;
        return false;
    }

    captureConstellationSnapshot();

    ctx.cfo_step_hz = ctx.burst_marker ? std::numeric_limits<float>::quiet_NaN()
                                       : frameCfoStepHypothesisHz();
    ctx.cfo_step_from_cpe = false;
    if (!ctx.burst_marker && !std::isfinite(ctx.cfo_step_hz)) {
        ctx.cfo_step_hz = frameCpeCfoHypothesisHz();
        ctx.cfo_step_from_cpe = std::isfinite(ctx.cfo_step_hz);
    }
    ctx.soft_bits = waveform_->getSoftBits();
    return true;
}

// The LTS detector locked early on a marked burst group: the group-start frame is demodulated
// again from the timing-slope-corrected origin, and the frame moves there when that succeeds.
void StreamingDecoder::retryBurstMarkerFrameTiming(FrameDecodeAttempt& ctx) {
    const float burst_timing_offset = waveform_->getLastTimingOffsetSamples();
    constexpr float kBurstFrameRetryThreshold = 64.0f;
    constexpr float kBurstFrameRetryMax = 320.0f;
    if (std::abs(burst_timing_offset) >= kBurstFrameRetryThreshold &&
        std::abs(burst_timing_offset) <= kBurstFrameRetryMax) {
        const int sample_correction = static_cast<int>(std::lround(burst_timing_offset));
        const size_t corrected_sync_pos = sync_controller_.ring_.wrapRingIndexLocked(
            sync_position_ + sync_controller_.ring_.buffer_capacity_samples_ + sample_correction);
        const size_t corrected_sync_abs =
            (sample_correction >= 0)
                ? ctx.frame_sync_abs + static_cast<size_t>(sample_correction)
                : (ctx.frame_sync_abs > static_cast<size_t>(-sample_correction)
                       ? ctx.frame_sync_abs - static_cast<size_t>(-sample_correction)
                       : 0);

        bool have_corrected_frame = false;
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            size_t corrected_available;
            if (sync_controller_.ring_.write_pos_ >= corrected_sync_pos) {
                corrected_available = sync_controller_.ring_.write_pos_ - corrected_sync_pos;
            } else {
                corrected_available = sync_controller_.ring_.buffer_capacity_samples_ - corrected_sync_pos + sync_controller_.ring_.write_pos_;
            }
            have_corrected_frame = corrected_available >= ctx.frame_len;
            if (have_corrected_frame) {
                ctx.frame_buffer.assign(ctx.frame_len, 0.0f);
                for (size_t i = 0; i < ctx.frame_len; i++) {
                    ctx.frame_buffer[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(corrected_sync_pos + i)];
                }
            }
        }

        if (have_corrected_frame) {
            // The marker flag was consumed by the first process() call.
            // Normalize the first LTS symbol manually for this retry so
            // channel estimation sees two same-polarity training symbols.
            const size_t lts_sym_len = static_cast<size_t>(waveform_->getSamplesPerSymbol());
            for (size_t i = 0; i < lts_sym_len && i < ctx.frame_buffer.size(); ++i) {
                ctx.frame_buffer[i] = -ctx.frame_buffer[i];
            }

            waveform_->setAbsoluteTrainingPosition(corrected_sync_abs);
            waveform_->setFrequencyOffset(ctx.decode_cfo);
            ultra::genie::eqTrace().site = "marker-retry";
            bool retry_ok = processWaveformForCodewords(
                SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()),
                ctx.expected_codewords);
            if (retry_ok) {
                sync_position_ = corrected_sync_pos;
                ctx.frame_sync_abs = corrected_sync_abs;
                LOG_MODEM(WARN, "[%s] Burst marker frame timing retry: %.1f samples, sync_pos=%zu",
                          log_prefix_.c_str(), burst_timing_offset, sync_position_);
            } else {
                LOG_MODEM(WARN, "[%s] Burst marker frame timing retry failed: %.1f samples",
                          log_prefix_.c_str(), burst_timing_offset);
            }
        } else {
            LOG_MODEM(INFO, "[%s] Burst marker frame timing retry deferred: %.1f samples, need %zu",
                      log_prefix_.c_str(), burst_timing_offset, ctx.frame_len);
        }
    }
}

// A connected MC-DPSK burst's first frame: the staged slice, the compact DATA frame, the other
// rungs, the 16-FSK look-ahead and the lost-frame judgement.
// MC-DPSK rate change: the sender changes constellation between bursts (on the receiver's
// command, or by itself after a timeout) and a lost command leaves either one on the air. A
// first frame whose first codeword fails here is re-demodulated at the other constellation
// BEFORE the false-lock and PING verdicts: a DBPSK frame read as DQPSK has near-zero soft
// bits and would be thrown away as a false lock.
// True when the frame is finished here (delivered, or waiting for the next stage or the 16-FSK
// look-ahead); a lost compact DATA first frame is marked for the burst continuation.
// BUG-LISTENER-LOCKS-OFDM-CHIRP: a connected MC-DPSK decoder - the dual-listen listener in an OFDM
// session, or the primary while the peer crosses to OFDM - locks every wideband OFDM anchor, whose
// dual chirp is the MC-DPSK profile's. Its training span then starts with the anchor's LTS pair and
// carries no MC-DPSK training: the PING verdict's OFDM-anchor test (INV-PING-SPECTRAL-001 item 6,
// Rayleigh's test on the pair, judged only where the training does not show; 1e-3 on noise). Until
// 2026-12-06 the decoder staged toward a CONNECT-sized span, failed every decode and shed 4.9 s of
// audio per anchor, during which a robust frame from the peer went unheard.
bool StreamingDecoder::connectedLockIsOfdmAnchor(FrameDecodeAttempt& ctx) {
    if (ctx.is_ofdm || !connected_ || mode_ != protocol::WaveformMode::MC_DPSK ||
        mcDpskStageIndex() != 0) {
        return false;
    }
    const frame_policy::PingGapNoise g = evaluatePingGapNoise(ctx);
    mc_lock_training_visible_ = g.measured && g.training_visible;
    mc_lock_training_judged_abs_ = ctx.frame_sync_abs;
    if (!(g.measured && g.ofdm_anchor)) return false;
    ++ofdm_anchor_locks_dropped_;
    LOG_MODEM(INFO, "[%s] Connected MC-DPSK lock is an OFDM anchor (LTS pair z=%.1f/%.1f, no MC-DPSK training "
              "or 16-FSK payload) - dropped, re-searching (%s)",
              log_prefix_.c_str(), g.ofdm_z, g.ofdm_threshold, pingGapNoiseSummary(g).c_str());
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
        if (decodeMcDpskFrameAtOtherRung(ctx.frame_buffer, ctx.decode_cfo, ctx.soft_bits)) {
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
        // frame, a PING, a lost frame — goes on to the v2 path with the constellation retry.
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
            ctx.frame_buffer, ctx.decode_cfo, ctx.soft_bits, &ctx.mc_step_cfo_hz);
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

// The demodulated frame's soft bits before any decode: none (the search resumes past the slice),
// LLRs that read as no frame at a trial's commanded rung (tried at the rung in use first), then the
// weak-LLR false-lock verdict. True when the frame is finished here.
bool StreamingDecoder::rejectUnusableSoftBits(FrameDecodeAttempt& ctx) {
    if (ctx.soft_bits.empty()) {
        LOG_MODEM(DEBUG, "[%s] getSoftBits() returned empty", log_prefix_.c_str());
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + ctx.frame_len);
            sync_controller_.ring_.setSearchFloorLocked(ctx.frame_sync_abs + ctx.frame_len);
        }
        state_ = DecoderState::SEARCHING;
        return true;
    }
    if (rung_trial_.active && !rung_trial_.fell_back) {
        // LLRs that read as no frame at the commanded rung are first tried at the rung in use
        // (another pilot grid's frame reads as noise): the false-lock verdict needs both.
        const auto llr_quality = signal_policy::evaluatePreSyncLLR(
            ctx.soft_bits.data(), ctx.soft_bits.size(), v2::LDPC_CODEWORD_BITS);
        if (llr_quality.reject_as_false_lock &&
            !fallBackFromRungTrial(ctx, "its LLRs read as no frame")) {
            return true;
        }
    }
    return rejectFalseLockOnWeakLlrs(ctx);
}

// Reject false chirp locks before paying for full LDPC decode. Low average
// confidence is a reliable false-lock signature. A near-zero population is
// only decisive when it dominates the CW; valid short/tail DATA frames can
// show a modest near-zero tail after a strong LTS and still decode cleanly.
// A data-bearing MC-DPSK frame (a CONNECT still arriving) and the full anchor this receiver armed
// (a faded group) are held; a noise-flooded bare PING is emitted on its chirp lock. True when the
// frame is finished here.
bool StreamingDecoder::rejectFalseLockOnWeakLlrs(FrameDecodeAttempt& ctx) {
    const auto llr_quality = signal_policy::evaluatePreSyncLLR(
        ctx.soft_bits.data(), ctx.soft_bits.size(), v2::LDPC_CODEWORD_BITS);
    if (llr_quality.reject_as_false_lock) {
        // RATIOMETRIC guard (same principle as the 06-14 CONNECT-as-PING fix at
        // the wait gate ~line 1290): a weak 1-CW peek is only PING/false-lock
        // evidence when the frame is ratiometrically SILENT. For MC-DPSK, a weak
        // 1-CW peek on a DATA-BEARING frame (data_rms ~ training_rms, ratio not
        // silent) is almost always a multi-CW CONNECT/CONNECT_ACK we simply
        // cannot decode from a single CW yet — NOT a bare-chirp PING. Emitting a
        // PING here (tryEmitPingByChirpLock runs with ldpc_attempted=false, whose
        // ping_by_chirp_lock short-circuits to true) fires BEFORE the ratiometric
        // 4-CW wait gate, so on a quieter analog chain (real soundcards/IONOS) the
        // initiator PONGed the Pi5's low-level CONNECT_ACK instead of decoding it.
        // Let a data-bearing MC-DPSK frame fall through to the wait gate (full 4-CW
        // decode); a genuine silent PING still pings, and OFDM keeps the original
        // false-lock rejection.
        bool data_bearing_mcdpsk = false;
        if (!ctx.is_ofdm && ctx.allow_ping_detection) {
            const auto reject_ping = evaluatePingDecision(ctx, false, false, false);
            data_bearing_mcdpsk = !reject_ping.ping_by_silence;
            // When the data region only LOOKS data-bearing because low-SNR
            // noise floods a bare PING's silent gap, a solid chirp signature is the
            // trustworthy discriminator (it carries the chirp's processing gain).
            // Emit the PING on chirp-lock alone instead of waiting for a CONNECT.
            // HIGH-SNR-SAFE GATE: the data/train RATIO cannot separate a flooded
            // PING from a strong false-sync-on-data (BOTH read ratio ~1.0), and an
            // absolute data-region level breaks on real radios (RX level varies).
            // The noise arm does (INV-PING-SPECTRAL-001): a bare PING's window holds
            // noise, spread over every frequency of each symbol at any level, crashes
            // included; a CONNECT's payload concentrates on its carriers or tones, and
            // a high-SNR spurious lock on a payload shows that too - both rejected by
            // the same test. Level-free and crash-blind by construction.
            // BUG-PONG-JAMS-WEAK-CONNECT: only where the gap test can see a payload.
            // Under a weak training a CONNECT's payload reads as noise too, and this
            // emit fires while the frame is still on the air.
            if (data_bearing_mcdpsk &&
                frame_policy::pingVerdictBeforeDecodeAllowed(
                    reject_ping, connect_frame_plausible_.load(std::memory_order_relaxed)) &&
                frame_policy::chirpSignatureReal(reject_ping.chirp_corr,
                                                 reject_ping.chirp_cfo_hz,
                                                 cfoAcquisitionRangeHz())) {
                LOG_MODEM(INFO, "[%s] robust idle PING by chirp-lock "
                          "(ratio=%.2f corr=%.2f chirp_cfo=%.2f Hz %s) — gap is NOISE, not data",
                          log_prefix_.c_str(), reject_ping.ratio,
                          reject_ping.chirp_corr, reject_ping.chirp_cfo_hz,
                          pingGapNoiseSummary(reject_ping.gap_noise).c_str());
                emitPingFrame(ctx, reject_ping, false);
                return true;
            }
            if (data_bearing_mcdpsk) {
                LOG_MODEM(INFO, "[%s] MC-DPSK weak 1-CW LLRs but data-bearing "
                          "(ratio=%.2f >= silence, gap_is_noise=%d informative=%d %s) — not a "
                          "PING yet; falling through to fixed-frame wait",
                          log_prefix_.c_str(), reject_ping.ratio,
                          reject_ping.gap_is_noise ? 1 : 0,
                          reject_ping.gap_test_informative ? 1 : 0,
                          pingGapNoiseSummary(reject_ping.gap_noise).c_str());
            }
        }
        // EXPECTED-ANCHOR IMMUNITY: this gate exists to kill false
        // chirp locks during IDLE search. A strong chirp match found by the
        // full-anchor search WE ARMED (sender resend expected at exactly
        // this boundary) is a different prior — mush LLRs there mean a
        // faded or cold-CFO group, and bouncing to re-search forfeits the
        // whole group AND its ack. HOLD the lock and
        // let the frames fail LDPC individually — the group/erasure/ARQ
        // machinery owns that failure mode and the group ack still emits.
        // 0.60 sits well above the chirp accept floor; noise does not
        // produce 0.6+ chirp correlations inside an armed window.
        constexpr float kExpectedAnchorHoldCorr = 0.60f;
        // THE 0.60 FLOOR APPLIES HERE TOO. The burst latch
        // this arm rides on is a SIGN TEST on the marker metric — a coin flip on
        // noise — so exempting it from the correlation floor as well would let a
        // noise lock arm a burst group and queue a decoder reconfigure. The floor
        // is what makes the exemption a PRIOR rather than a hole; genuine
        // armed anchors read far above it.
        const bool hold_expected_anchor =
            ctx.is_ofdm && connected_ &&
            sync_correlation_ >= kExpectedAnchorHoldCorr &&
            last_sync_expected_full_anchor_;
        if (hold_expected_anchor) {
            LOG_MODEM(WARN,
                      "[%s] Weak LLRs on EXPECTED full anchor (corr=%.2f, "
                      "|llr|_avg=%.2f, near_zero=%.1f%%) — holding lock "
                      "(faded group, not a false lock)",
                      log_prefix_.c_str(), sync_correlation_,
                      llr_quality.mean_abs,
                      llr_quality.near_zero_fraction * 100.0f);
        } else if (!data_bearing_mcdpsk) {
            if (ctx.allow_ping_detection &&
                tryEmitPingByChirpLock(ctx, "pre_ldpc_llr_reject", false)) {
                return true;
            }
            LOG_MODEM(INFO, "[%s] False chirp lock rejected: |llr|_avg=%.2f, "
                      "near_zero=%zu/%zu (%.1f%%), soft_bits=%zu — re-searching",
                      log_prefix_.c_str(), llr_quality.mean_abs,
                      llr_quality.near_zero_count, llr_quality.count,
                      llr_quality.near_zero_fraction * 100.0f, ctx.soft_bits.size());
            advancePastFalseOFDMLock(ctx);
            state_ = DecoderState::SEARCHING;
            return true;
        }
        // data_bearing_mcdpsk: fall through to the CW0 peek / 4-CW wait gate below.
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

// A frame that carries the burst group-start marker arms burst accumulation at itself. While a rung
// trial runs, the head is decoded first and the group armed only at a rung its CRC proved; a head
// decoded at neither rung arms nothing. True when the frame is finished here.
bool StreamingDecoder::armMarkedGroupHead(FrameDecodeAttempt& ctx) {
    if (ctx.burst_marker && rung_trial_.active) {
        // A marked group head without its descriptor while the rung is in doubt: a marker-only
        // group is armed at a rung its head's CRC proved, never at a guessed one (its members are
        // sliced at that rung's stride and demodulated at its constellation).
        ctx.result = decodeFrame(ctx.soft_bits, sync_snr_, sync_cfo_);
        ctx.result_ready = true;
        if (!resolveRungTrial(ctx)) {
            return true;
        }
        if (ctx.result.success && v2::isDataFrame(ctx.result.frame_type)) {
            armBurstAccumulation(ctx);
            noteBurstMemberPosition(0, ctx.result);
            return true;
        }
        if (!ctx.result.success) {
            LOG_MODEM(INFO,
                      "[%s] Marked group head decoded at neither rung: no marker-only group "
                      "armed; its members are acquired one by one",
                      log_prefix_.c_str());
        }
        ctx.burst_marker = false;
    }
    if (ctx.burst_marker) {
        armBurstAccumulation(ctx);
        return true;  // processBuffer() will call accumulateBurstFrames() on next iteration
    }
    return false;
}

// A burst group-start marker: arms burst accumulation with this frame as the group's first member
// (its soft bits, CFO, level and timing references); accumulateBurstFrames slices the rest.
void StreamingDecoder::armBurstAccumulation(FrameDecodeAttempt& ctx) {
    LOG_MODEM(INFO, "[%s] Burst group-start marker detected, entering accumulation",
              log_prefix_.c_str());

    // The descriptor set pending_total_cw_ to size THIS group-start frame as a
    // full data frame (bypassing the control peek). Clear it now: the rest of
    // the group is sliced by burst_min_block_ in tryDemodulateNextBurstFrame,
    // and a stale pending count must not leak onto the next post-burst frame.
    pending_total_cw_ = 0;

    // Initialize accumulation state with first frame's soft bits (a fresh marker-armed group is
    // never a late-join, whatever an earlier exit left behind).
    burst_soft_buffer_.clear();
    burst_predecoded_.clear();
    descriptor_group_size_locked_ = false;  // group ended/aborted — cfg writes may apply again
    burst_metric_templates_.clear();
    late_join_head_missing_ = false;
    const bool descriptor_provenance = sync_controller_.have_burst_descriptor_;
    burst_arm_provenance_ = descriptor_provenance
        ? BurstArmProvenance::DESCRIPTOR
        : BurstArmProvenance::UNPROVEN_MARKER;
    burst_substantive_members_ = 1u;
    burst_position_proven_ = false;
    burst_position_count_ = 0;
    burst_unproven_start_abs_ =
        burst_arm_provenance_ == BurstArmProvenance::UNPROVEN_MARKER
            ? static_cast<uint64_t>(ctx.frame_sync_abs)
            : 0u;
    burst_soft_buffer_.push_back(std::move(ctx.soft_bits));
    burst_min_block_ = static_cast<size_t>(
        waveform_->getMinSamplesForCWCount(dataFrameCodewords()));
    // Keep the early-decode cache positionally identical to the physical
    // soft-buffer from the instant accumulation arms. Continuation members
    // append their decoded results in tryDemodulateNextBurstFrame(); without
    // this frame-1 placeholder the cache is always N-1 entries, so finalize
    // rejects the whole cache and LDPC-decodes every continuation a second
    // time at the turnaround boundary.
    burst_predecoded_.emplace_back();
    burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + ctx.frame_len);
    // Geometric gate: data frames begin just past this header; the air-end is
    // published by refreshBurstAirEnd() once the group's ACTUAL per-frame
    // sample count is live (frame_len here is the HEADER's length — using
    // it would declare a long low-rate burst as a fraction of its air).
    burst_data_start_abs_ =
        static_cast<uint64_t>(ctx.frame_sync_abs) + static_cast<uint64_t>(ctx.frame_len);
    burst_air_end_provisional_.store(false, std::memory_order_relaxed);
    provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
    provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
    // The group publishes its exact N-based span after the first continuation
    // establishes the live member stride.
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    burst_snr_ = sync_snr_;
    burst_cfo_ = sync_cfo_;
    burst_start_fed_ = audioClockSamples();

    // Feed back the first frame's measured CFO
    const float residual_cfo = waveform_->estimatedCFO();
    DecodeResult first_metrics;
    populateDecodeMetrics(first_metrics, ctx.is_ofdm, residual_cfo);
    burst_metric_templates_.push_back(first_metrics);
    const float current_cfo = cfo_tracker_.tracked();
    const auto cfo_update = cfo_tracker_.ingestPilotCfo(
        residual_cfo, current_cfo, /*clamp_drift=*/true);
    burst_cfo_ = cfo_update.accepted_cfo;
    const float anchor_rms = sampleRMS(ctx.frame_buffer);
    burst_anchor_rms_ = anchor_rms;  // relative-erasure-gate reference for this group
    // Software-ALC: fresh per-group level accumulator (kept data frames 2..N only;
    // the chirp-anchored frame 1 rides 6-7 dB hotter under per-burst peak
    // normalization and would bias the data-segment level).
    burst_level_sum_sq_ = 0.0;
    burst_level_sample_count_ = 0;
    burst_level_peak_ = 0.0f;
    beginBurstDiagnosticsGroup(ctx.frame_sync_abs, burst_soft_buffer_.back(),
                               anchor_rms, residual_cfo, cfo_update.accepted_cfo);

    // LTS autocorrelation can lock early on later marked groups inside a
    // long burst. The marker frame is retried above; keep this as a guard
    // for continuation slicing if residual timing is still large.
    const float burst_timing_offset = waveform_->getLastTimingOffsetSamples();
    constexpr float kBurstTimingCorrectionThreshold = 80.0f;
    constexpr float kBurstMaxTimingCorrection = 320.0f;
    if (std::abs(burst_timing_offset) >= kBurstTimingCorrectionThreshold &&
        std::abs(burst_timing_offset) <= kBurstMaxTimingCorrection) {
        const int sample_correction = static_cast<int>(std::lround(burst_timing_offset));
        burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
            burst_next_pos_ + sync_controller_.ring_.buffer_capacity_samples_ + sample_correction);
        LOG_MODEM(WARN, "[%s] Burst group timing correction: %.1f samples, next_pos=%zu",
                  log_prefix_.c_str(), burst_timing_offset, burst_next_pos_);
    }
    // Clock drift between the two soundcards (BUG-SCO-NOT-TRACKED-IN-BURST): the members
    // follow the session drift model, never one frame's own estimate.
    scoBeginGroup(static_cast<double>(ctx.frame_len), burst_timing_offset,
                  std::abs(burst_timing_offset) <= sync::ScoTracker::kMaxPointOffsetSamples);

    // A sign-only marker with no descriptor provenance is not a group yet:
    // defer its group-start stamp until a second substantive member proves
    // physical cadence.
    if (burst_arm_provenance_ != BurstArmProvenance::UNPROVEN_MARKER) {
        noteGroupStartAbs(static_cast<uint64_t>(ctx.frame_sync_abs));
    }

    state_ = DecoderState::BURST_ACCUMULATING;
    // DELIBERATELY NO descriptor_mode_change_callback_ HERE (firing it is fatal).
    // The REAL descriptor fires that callback and then goes straight to SEARCHING
    // — no group is armed under it. From here the chain is
    //   onDescriptorModeChange -> applyDataMode -> notifyDataModeChanged
    //   -> app.cpp -> ModemEngine::setDataMode -> setConnectedOFDMMode
    //   -> pending_connected_ofdm_change_ = true
    // and applyPendingConnectedOFDMMode() at the TOP of the very next
    // processBuffer rebuilds waveform_, forces state_ = SEARCHING and clears
    // pending_total_cw_. That tears down the group we just armed BEFORE
    // accumulateBurstFrames() ever runs, so neither its group timeout nor its
    // FAST-NACK deliver fires and the group vanishes with NO tone-ack (a 0/N
    // group at least NACKs). The ARQ-window follow-through stays with the real
    // descriptor, which the sender re-announces on the next group; one group at
    // the old window costs at most a below-window drop that ARQ resends.
}

// Feeds the OFDM frame's pilot-corrected CFO back to the tracker (MC-DPSK has no pilot-based
// tracking and keeps the chirp-derived CFO).
void StreamingDecoder::feedBackOfdmPilotCfo() {
    // The demodulator ran at the sync CFO in its NCO; estimatedCFO() is the frame's total CFO.
    const float residual_cfo = waveform_->estimatedCFO();
    const float current_cfo = cfo_tracker_.tracked();
    const auto cfo_update = cfo_tracker_.ingestPilotCfo(residual_cfo, current_cfo, connected_);
    if (cfo_update.clamped) {
        LOG_MODEM(WARN, "[%s] Pilot CFO drift clamped: %.2f → %.2f Hz (drift=%.2f, max=%.1f)",
                  log_prefix_.c_str(), current_cfo, cfo_update.unclamped_cfo,
                  cfo_update.drift_hz, signal_policy::kMaxPilotCFODriftHz);
    }

    if (std::abs(cfo_update.accepted_cfo - current_cfo) > 0.1f) {
        LOG_MODEM(INFO, "[%s] CFO updated: %.2f → %.2f Hz (measured %.2f)",
                  log_prefix_.c_str(), current_cfo, cfo_update.accepted_cfo, residual_cfo);
    }
    sync_cfo_ = cfo_update.accepted_cfo;
}

// CW0 peek for MC-DPSK (a 1-CW slice): a frame header declaring more codewords than the slice holds
// waits for them; a failed CW0 with data energy waits for the fixed CONNECT frame (its FAST
// one-codeword stage first on a disconnected decoder). True when the frame waits here.
bool StreamingDecoder::peekMcDpskFirstCodeword(FrameDecodeAttempt& ctx) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (pending_total_cw_ == 0 && !ctx.is_ofdm && ctx.soft_bits.size() >= LDPC_BLOCK) {
        std::vector<float> cw0(ctx.soft_bits.begin(), ctx.soft_bits.begin() + LDPC_BLOCK);
        frame_decoder_.codec_->setRate(ctx.rate);
        auto [peek_ok, peek_data] = frame_decoder_.codec_->decode(cw0);

        if (peek_ok && peek_data.size() >= 4 && peek_data[0] == 0x55 && peek_data[1] == 0x4C) {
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
            const bool wait_for_fixed_connect = [&]() {
                if (!ctx.allow_ping_detection) {
                    return true;
                }
                const auto ping_decision = evaluatePingDecision(ctx, true, false, false);
                // Gate the fixed CONNECT decode on the RATIOMETRIC silence test
                // only — NOT the full is_ping (which also fires on an absolute
                // data_rms<=0.16 floor via ping_by_chirp_lock). A real CONNECT on
                // a quieter analog chain (real soundcards/IONOS deliver ~half the
                // OTASim-calibrated in-band RMS) has data_rms~=training_rms (not
                // silent) yet a low absolute level; gating on is_ping skipped its
                // 4-CW decode entirely and PONGed it as a ping, so the handshake
                // never completed on hardware. A genuine bare-chirp PING is
                // ratiometrically silent (ping_by_silence), so it still short-
                // circuits here; an ambiguous low-level frame instead ATTEMPTS the
                // 4-CW decode, and the post-decode PATH2 fallback (which keeps the
                // absolute floor) re-classifies it as a ping only if that decode
                // also fails. Correctness (try to decode) over a fast false PONG.
                //
                // gap_is_noise is the noise arm (INV-PING-SPECTRAL-001): the window's
                // symbols show no payload's concentration on the carriers or tones and
                // no broadband excess over the frame's own silence, i.e. there is
                // nothing to decode. Level-free, so it does NOT re-create the hardware
                // regression above: a real low-level CONNECT still concentrates on its
                // carriers, fails this test, and proceeds to the full decode. Without
                // this arm, every noise-flooded probe (ratio > 0.5 once broadband noise
                // fills the gap, ~10 dB and below) costs the full multi-second wait
                // before PATH2 can classify it — the responder half of the #70
                // handshake floor.
                //
                // BUG-PONG-JAMS-WEAK-CONNECT: the noise arm decides here only where it
                // can see a payload (gap_test_informative). A few symbols of a weak
                // CONNECT read as noise; skipping the decode
                // would put the PING verdict ~3.4 s into a 4.8 s CONNECT, and the PONG would
                // key over its last 1.6 s - the responder deafening itself to the frame it is
                // judging, on every retry. Under a weak training the full frame is decoded
                // first; PATH2 after that decode still calls a payload-free frame a PING,
                // and its PONG leaves after the frame did (INV-HALF-DUPLEX-REPLY-001). Until
                // this receiver has PONGed, no CONNECT can be on the air: first contact keeps
                // the immediate PONG (pingVerdictBeforeDecodeAllowed).
                return !frame_policy::pingVerdictBeforeDecodeAllowed(
                    ping_decision, connect_frame_plausible_.load(std::memory_order_relaxed));
            }();
            if (wait_for_fixed_connect) {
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
    }
    return false;
}

// Escalation for connected OFDM (control-sized initial buffer).
// No LDPC decode here: a 1-CW control frame is R1/4 and is caught upstream by the
// control-first hypothesis, and every other OFDM frame is the session's fixed frame, ONE
// turbo codeword - its first 648 bits are no LDPC codeword with a header to read. What runs:
// the LLR pre-empt as a coarse false-sync gate, then the escalation to the session's fixed
// frame, which drives the data-frame decode.
//
// For high-order OFDM data modes, the robust control-sized window can demap
// more than one full LDPC block while still being short of the fixed frame
// (QAM16 R1/2 on 59 carriers produces exactly two CWs from the first
// 10368-sample peek), so escalation also fires on any peek short of the fixed
// frame (hasSubFixedFrameSoftBits), not only on a single-codeword peek.
// True when the frame is finished here (escalated, or rejected as a false sync).
bool StreamingDecoder::escalateConnectedOfdmPeek(FrameDecodeAttempt& ctx) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    constexpr size_t peek_ldpc_block = LDPC_BLOCK;
    const bool legacy_single_cw_peek =
        ctx.soft_bits.size() >= peek_ldpc_block &&
        ctx.soft_bits.size() < 2 * peek_ldpc_block;
    const bool ofdm_subfixed_peek =
        decode_policy::hasSubFixedFrameSoftBits(
            ctx.soft_bits.size(), dataFrameCodewords(), peek_ldpc_block);
    if (pending_total_cw_ == 0 && ctx.is_ofdm && connected_
        && (legacy_single_cw_peek || ofdm_subfixed_peek)) {
        // Check LLR quality before expensive fixed-frame escalation.
        // False syncs (e.g. from fading-corrupted LTS) cluster near
        // |llr|_avg <= 1.0. Moderate SNR12 tail frames can be real at ~1.7,
        // so this gate stays permissive and lets LDPC be the final arbiter.
        // Escalating on garbage wastes seconds on failed LDPC attempts,
        // blocking the decoder from processing real frames arriving in the buffer.
        const size_t llr_count = std::min(ctx.soft_bits.size(), peek_ldpc_block);
        const float llr_abs_avg = signal_policy::meanAbsLLR(ctx.soft_bits.data(), llr_count);
        if (llr_abs_avg < signal_policy::kMinLLRForEscalation) {
            // EXPECTED-ANCHOR IMMUNITY covers this gate too — the lock held at
            // the LLR reject must not be dropped here (burst lost, no ack).
            // With an armed expected anchor the
            // decode must run ALL the way (LDPC is the arbiter; the group /
            // erasure / backstop-ack machinery owns the failure).
            const bool hold_expected =
                connected_ && last_sync_expected_full_anchor_;
            if (!hold_expected) {
                ultra::timing::globalDecoderProfile()
                    .low_llr_escalation_skipped.fetch_add(1, std::memory_order_relaxed);
                LOG_MODEM(INFO, "[%s] OFDM CW0 peek: |llr|_avg=%.1f too low — skipping fixed-frame escalation (likely false sync)",
                          log_prefix_.c_str(), llr_abs_avg);
                advancePastFalseOFDMLock(ctx);
                state_ = DecoderState::SEARCHING;
                return true;
            }
            LOG_MODEM(WARN,
                      "[%s] OFDM CW0 peek weak (|llr|_avg=%.1f) on EXPECTED full "
                      "anchor — escalating anyway (LDPC arbitrates)",
                      log_prefix_.c_str(), llr_abs_avg);
        }

        pending_total_cw_ = dataFrameCodewords();
        state_ = DecoderState::SYNC_FOUND;
        LOG_MODEM(INFO, "[%s] OFDM CW0 peek: |llr|_avg=%.1f, soft_bits=%zu, escalating to %d CWs",
                  log_prefix_.c_str(), llr_abs_avg, ctx.soft_bits.size(), pending_total_cw_);
        return true;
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

// Small-frame recovery for OFDM connected mode:
// If the full fixed-frame buffer decode failed, the frame might be a 1-CW control
// frame whose LLRs the trailing noise symbols degraded. Retry on a 1-CW window
// (every OFDM control frame is one R1/4 codeword).
void StreamingDecoder::recoverOfdmSmallControlFrame(FrameDecodeAttempt& ctx) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (!ctx.result.success && ctx.is_ofdm && connected_) {
        size_t one_cw_s = static_cast<size_t>(waveform_->getMinSamplesForControlFrame());
        if (one_cw_s <= ctx.frame_buffer.size()) {
            waveform_->setFrequencyOffset(ctx.decode_cfo);
            ultra::genie::eqTrace().site = "smallframe-1cw";
            if (processWaveformForCodewords(SampleSpan(ctx.frame_buffer.data(), one_cw_s), 1)) {
                captureConstellationSnapshot();
            }
            auto short_bits = waveform_->getSoftBits();

            if (short_bits.size() >= LDPC_BLOCK) {
                // Try R1/4 first (control frames hardened), then code_rate_ fallback
                auto trySmallFrame = [&](CodeRate sr) -> bool {
                    auto [ok2, data2] = robustDecodeSingleCW(
                        short_bits.data(), LDPC_BLOCK, sr, log_prefix_.c_str());
                    if (!ok2 || data2.size() < 4 || data2[0] != 0x55 || data2[1] != 0x4C)
                        return false;
                    auto hdr2 = v2::parseHeader(data2);
                    if (hdr2.valid && hdr2.total_cw == 1) {
                        // 1-CW control frame — decode via decodeFrame (has R1/4 fast-path)
                        ctx.result = decodeFrame(short_bits, sync_snr_, sync_cfo_);
                        ctx.frame_len = one_cw_s;
                        return true;
                    }
                    return false;
                };

                if (!trySmallFrame(CodeRate::R1_4) && ctx.rate != CodeRate::R1_4) {
                    trySmallFrame(ctx.rate);
                }
            }
        }
    }
}

// Multi-candidate light-sync recovery (connected OFDM):
// If decode fails at the detected sync point, retry nearby timing candidates.
// detectDataSync() scans with coarse steps, and clean light-preamble locks can
// still land late enough to leave only part of a fixed frame decodable.
void StreamingDecoder::recoverFrameAtNearbySync(FrameDecodeAttempt& ctx) {
    const int attempted_codewords = ctx.result.codewords_ok + ctx.result.codewords_failed;
    const bool partial_fixed_ofdm_failure =
        attempted_codewords >= 2 &&
        attempted_codewords <= v2::kMaxFixedFrameCodewords &&
        ctx.result.codewords_ok < attempted_codewords;
    const bool d8psk_data_mode = (current_modulation_ == Modulation::D8PSK);
    if (!ctx.result.success && ctx.is_ofdm && connected_ &&
        (ctx.result.codewords_ok == 0 || (d8psk_data_mode && partial_fixed_ofdm_failure))) {
        // Keep this recovery path gated by high sync correlation. Moderate-fading
        // hardware traces showed low-confidence syncs can pass the LLR gate, then
        // repeated full fixed-frame LDPC retries burn several seconds with zero
        // recoveries and trigger ARQ timeouts. Prefer earlier candidates first:
        // late light-sync locks show up as a positive LTS phase slope.
        const int d8psk_retry_deltas[] = {-32, -24, -16, -8, 8, 16, 24, 32};
        const int default_retry_deltas[] = {8, -8};
        const int* retry_deltas = d8psk_data_mode ? d8psk_retry_deltas : default_retry_deltas;
        const size_t retry_delta_count = d8psk_data_mode
            ? (sizeof(d8psk_retry_deltas) / sizeof(d8psk_retry_deltas[0]))
            : (sizeof(default_retry_deltas) / sizeof(default_retry_deltas[0]));
        bool recovered = false;
        int recovered_delta = 0;
        uint64_t recovery_attempts = 0;

        const bool allow_sync_recovery = frame_policy::allowSyncRecovery(sync_correlation_);
        if (!allow_sync_recovery) {
            LOG_MODEM(INFO, "[%s] Multi-candidate sync recovery skipped: corr=%.2f < %.2f",
                      log_prefix_.c_str(), sync_correlation_,
                      frame_policy::kMinSyncRecoveryCorrelation);
        }

        // Ring position -> absolute sample; call with the buffer mutex held, so the copied
        // samples and their position come from one ring state.
        auto ringPosToAbsoluteLocked = [this](size_t ring_pos) -> size_t {
            const size_t fed = sync_controller_.ring_.total_fed_;
            const size_t capacity = sync_controller_.ring_.buffer_capacity_samples_;
            if (fed < capacity) {
                return ring_pos;
            }
            const size_t oldest_abs = fed - capacity;
            const size_t oldest_pos = sync_controller_.ring_.write_pos_;
            const size_t offset = (ring_pos >= oldest_pos)
                ? (ring_pos - oldest_pos)
                : (capacity - oldest_pos + ring_pos);
            return oldest_abs + offset;
        };

        if (allow_sync_recovery) {
            for (size_t retry_idx = 0; retry_idx < retry_delta_count; ++retry_idx) {
                const int delta = retry_deltas[retry_idx];
                if (delta < 0 && sync_controller_.ring_.total_fed_ < sync_controller_.ring_.buffer_capacity_samples_ &&
                    sync_position_ < static_cast<size_t>(-delta)) {
                    continue;
                }
                recovery_attempts++;
                size_t retry_sync = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + sync_controller_.ring_.buffer_capacity_samples_ + delta);

                std::vector<float> retry_buffer;
                size_t retry_len = ctx.frame_len;
                size_t retry_abs = 0;
                {
                    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
                    size_t available;
                    if (sync_controller_.ring_.write_pos_ >= retry_sync) {
                        available = sync_controller_.ring_.write_pos_ - retry_sync;
                    } else {
                        available = sync_controller_.ring_.buffer_capacity_samples_ - retry_sync + sync_controller_.ring_.write_pos_;
                    }
                    retry_len = std::min(retry_len, available);
                    if (retry_len == 0) {
                        continue;
                    }
                    retry_buffer.resize(retry_len);
                    for (size_t i = 0; i < retry_len; ++i) {
                        retry_buffer[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(retry_sync + i)];
                    }
                    retry_abs = ringPosToAbsoluteLocked(retry_sync);
                }

                waveform_->reset();
                waveform_->setAbsoluteTrainingPosition(retry_abs);
                waveform_->setFrequencyOffset(ctx.decode_cfo);
                const int retry_expected_codewords =
                    expectedOFDMCodewordsForSamples(retry_buffer.size());
                ultra::genie::eqTrace().site = "sync-recovery";
                bool retry_ok = processWaveformForCodewords(
                    SampleSpan(retry_buffer.data(), retry_buffer.size()), retry_expected_codewords);
                if (!retry_ok) {
                    continue;
                }
                captureConstellationSnapshot();
                auto retry_bits = waveform_->getSoftBits();
                if (retry_bits.empty()) {
                    continue;
                }

                auto retry_result = decodeFrame(retry_bits, sync_snr_, sync_cfo_);
                if (d8psk_data_mode) {
                    if (!retry_result.success) {
                        continue;
                    }
                } else if (!(retry_result.success || retry_result.codewords_ok > 0)) {
                    continue;
                }

                LOG_MODEM(INFO, "[%s] Multi-candidate sync recovery: delta=%+d samples succeeded",
                          log_prefix_.c_str(), delta);

                // Keep CFO tracking consistent with the accepted retry candidate.
                const float residual_cfo = waveform_->estimatedCFO();
                const float current_cfo = cfo_tracker_.tracked();
                const auto cfo_update = cfo_tracker_.ingestPilotCfo(residual_cfo, current_cfo, connected_);
                sync_cfo_ = cfo_update.accepted_cfo;

                sync_position_ = retry_sync;
                ctx.frame_len = retry_len;
                ctx.result = std::move(retry_result);
                recovered_delta = delta;
                recovered = true;
                break;
            }
        }

        if (recovery_attempts > 0) {
            recordSyncRecoveryStats(recovery_attempts, recovered, recovered_delta);
        }

        if (!recovered) {
            LOG_MODEM(DEBUG, "[%s] Multi-candidate sync recovery: no nearby offset decoded",
                      log_prefix_.c_str());
        }
    }
}

// INV-CFO-007, BUG-NARROW-CFO-STEP-4HZ-KILLS-SESSION: a connected OFDM frame that failed at the
// session's CFO (and every recovery above) while its own LTS pair read a CFO its prior cannot
// explain is demodulated once more at that CFO; a CRC pass there proves the step. Once per frame;
// a frame that decoded never asks.
void StreamingDecoder::recoverFrameAtCfoStep(FrameDecodeAttempt& ctx) {
    if (ctx.result.success || !ctx.is_ofdm || !connected_ || !std::isfinite(ctx.cfo_step_hz) ||
        ctx.frame_buffer.empty()) {
        return;
    }
    ++cfo_step_redecodes_;
    const char* reading_kind = ctx.cfo_step_from_cpe ? "pilot phase slope" : "LTS";
    // As the sync recovery does: a fresh pass from this frame's own origin (a recovery above may
    // have moved the waveform's training position).
    waveform_->reset();
    waveform_->setAbsoluteTrainingPosition(ctx.frame_sync_abs);
    waveform_->setFrequencyOffset(ctx.cfo_step_hz);
    ultra::genie::eqTrace().site = "cfo-step";
    const int expected_codewords = expectedOFDMCodewordsForSamples(ctx.frame_buffer.size());
    // A pilot-slope hypothesis is the finer reading (cpe_cfo::certifies): the LTS pair that a
    // prior at it would let correct the value is the coarser one, so the stage holds it.
    cfo_prior_held_for_redemod_ = ctx.cfo_step_from_cpe;
    const bool demodulated = processWaveformForCodewords(
        SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()), expected_codewords);
    cfo_prior_held_for_redemod_ = false;
    if (!demodulated) {
        return;
    }
    captureConstellationSnapshot();
    auto bits = waveform_->getSoftBits();
    if (bits.empty()) {
        return;
    }
    auto result = decodeFrame(bits, sync_snr_, ctx.cfo_step_hz);
    if (!result.success) {
        LOG_MODEM(INFO,
                  "[%s] CFO-step hypothesis: frame failed at %.2f Hz and at its own %s reading "
                  "%.2f Hz (%+.2f Hz): no step",
                  log_prefix_.c_str(), ctx.decode_cfo, reading_kind, ctx.cfo_step_hz,
                  ctx.cfo_step_hz - ctx.decode_cfo);
        return;
    }
    adoptCrcProvenCfoStep(ctx.cfo_step_hz, ctx.decode_cfo, "frame", reading_kind);
    // The frame's own feedback at the proven CFO (the feedback invariant).
    feedBackOfdmPilotCfo();
    ctx.decode_cfo = ctx.cfo_step_hz;
    ctx.soft_bits = std::move(bits);
    ctx.result = std::move(result);
}

float StreamingDecoder::frameCfoStepHypothesisHz() const {
    if (!waveform_ || !connected_ || !protocol::isOFDMMode(mode_)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    const double step = waveform_->getFrameCfoMeasurement().lts_step_cfo_hz;
    return std::isfinite(step) ? static_cast<float>(step)
                               : std::numeric_limits<float>::quiet_NaN();
}

// BUG-FAILED-FRAME-CFO-LATCH: the frame's own pilots measured its CFO error - the common-phase slope
// over its data symbols (cpe_cfo.hpp), significant at the LTS stage's level and at least as fine as
// the LTS pair (cpe_cfo::certifies: the test a control frame's certificate passes) - so the CFO it
// ran at plus that slope is the frame's measured CFO. The same as certifyControlFrameCfo reads, but
// a data frame's feedback stores the LTS-corrected value without it: one 3.5-sigma LTS pair moved a
// chirp-confirmed 7.30 Hz to 3.42 Hz while the frame's pilots read +4.22 +- 0.23 Hz over it, and
// the resends failed at the 5.30 Hz it left (TNC AWGN 3 dB, 66 s silent).
// BUG-FAILED-FRAME-CFO-LATCH: the tracker as this frame found it, taken once per frame (an
// escalated frame feeds its pilots back at its CW0 peek and again at its full decode).
void StreamingDecoder::noteFrameCfoWalkStart(const FrameDecodeAttempt& ctx) {
    if (cfo_walk_frame_abs_ == ctx.frame_sync_abs) return;
    cfo_before_frame_walk_ = cfo_tracker_.state();
    cfo_walk_frame_abs_ = ctx.frame_sync_abs;
}

// A connected lone OFDM frame that failed its CRC - at the CFO it ran at and at any step hypothesis
// - leaves the tracker as it found it: its pilot walk proves nothing (INV-CFO-007, a CFO moves
// without a chirp only on a CRC pass). A 0/N burst group is reconciled the same way
// (applyBurstDecodeOutcome); a lone frame goes back to the value it was demodulated at, which its
// sync (chirp, structure or warm window) acquired, and a warm certificate stays warm. Before, the
// walk became the next frame's prior: on AWGN and Good every LTS correction applied in 180 TNC
// station logs was a noise outlier (|z| 3-5.5, 9 of 9 moved the CFO 2-6 Hz from the link's), and
// one walked a correct 7.30 Hz to 5.30 Hz where seven resends failed (AWGN 3 dB, 66 s).
void StreamingDecoder::undoFailedFrameCfoWalk(const FrameDecodeAttempt& ctx) {
    if (cfo_walk_frame_abs_ != ctx.frame_sync_abs) return;
    cfo_walk_frame_abs_ = std::numeric_limits<size_t>::max();
    if (!connected_ || !ctx.is_ofdm || !ctx.result_ready || ctx.result.success) return;
    const float walked = cfo_tracker_.tracked();
    cfo_tracker_.restoreWalk(cfo_before_frame_walk_);
    if (std::abs(walked - cfo_before_frame_walk_.cfo) > 0.1f) {
        LOG_MODEM(INFO, "[%s] CFO walk undone: frame failed, tracker %.2f -> %.2f Hz (as it found it)",
                  log_prefix_.c_str(), walked, cfo_before_frame_walk_.cfo);
    }
}

float StreamingDecoder::frameCpeCfoHypothesisHz() const {
    if (!waveform_ || !connected_ || !protocol::isOFDMMode(mode_)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    const auto m = waveform_->getFrameCfoMeasurement();
    if (!cpe_cfo::certifies(m) ||
        !cpe_cfo::significant(m.cpe, lts_cfo::significanceThreshold(m.cpe.symbols - 1))) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return waveform_->estimatedCFO() + static_cast<float>(m.cpe.cfo_hz);
}

// The CRC proved the link's frequency moved (INV-CFO-007): the new value is the session's
// measurement and reference, and no certificate or chirp reading from before the step outranks it
// (CFOTracker::adoptDecodedStep). The frame's own CFO feedback runs after this.
void StreamingDecoder::adoptCrcProvenCfoStep(float step_cfo_hz, float held_cfo_hz,
                                             const char* frame_kind, const char* reading_kind) {
    cfo_tracker_.adoptDecodedStep(step_cfo_hz);
    sync_cfo_ = step_cfo_hz;
    sync_cfo_step_hypothesis_hz_ = std::numeric_limits<float>::quiet_NaN();
    ++cfo_steps_adopted_;
    LOG_MODEM(INFO,
              "[%s] CFO step proven by the CRC: %s failed at %.2f Hz and decoded at its own %s "
              "reading %.2f Hz (%+.2f Hz) - taken as the session's CFO",
              log_prefix_.c_str(), frame_kind, held_cfo_hz, reading_kind, step_cfo_hz,
              step_cfo_hz - held_cfo_hz);
}

// The multi-candidate sync recovery's attempts and its successes by timing delta, into the stats.
void StreamingDecoder::recordSyncRecoveryStats(uint64_t recovery_attempts, bool recovered,
                                               int recovered_delta) {
    std::lock_guard<std::mutex> slock(stats_mutex_);
    stats_.sync_recovery_attempts += recovery_attempts;
    if (recovered) {
        stats_.sync_recovery_successes++;
        switch (recovered_delta) {
            case 8: stats_.sync_recovery_delta_p8++; break;
            case -8: stats_.sync_recovery_delta_m8++; break;
            case 16: stats_.sync_recovery_delta_p16++; break;
            case -16: stats_.sync_recovery_delta_m16++; break;
            case 24: stats_.sync_recovery_delta_p24++; break;
            case -24: stats_.sync_recovery_delta_m24++; break;
            case 32: stats_.sync_recovery_delta_p32++; break;
            case -32: stats_.sync_recovery_delta_m32++; break;
            default: break;
        }
    }
}

// PATH 2 after the decode: a chirp-locked frame that decoded to no valid frame is a PING, unless it
// carries the M-FSK handshake signature (a handshake frame that did not decode). True when a PING
// was emitted.
bool StreamingDecoder::emitPingAfterFailedDecode(FrameDecodeAttempt& ctx) {
    const DecodeResult& result = ctx.result;
    if (ctx.allow_ping_detection && !result.success) {
        // PATH 2: real chirp lock plus no valid LDPC frame. This uses only
        // discriminator signals the receiver has already computed: the chirp
        // matched-filter lock/gap and the binary LDPC frame outcome.
        const bool ldpc_decode_succeeded = result.success;
        const bool ldpc_magic_valid =
            ldpc_decode_succeeded && result.frame_data.size() >= 2 &&
            result.frame_data[0] == 0x55 && result.frame_data[1] == 0x4C;
        const auto ping_decision =
            evaluatePingDecision(ctx, true, ldpc_decode_succeeded, ldpc_magic_valid);

        LOG_MODEM(INFO, "[%s] PING check PATH2: ratio=%.3f, "
                  "chirp_corr=%.3f (floor=%.2f), gap_error=%.1f chirp_cfo=%.2f Hz (max=%.0f Hz), "
                  "ldpc_ok=%d, magic=%d, %s "
                  "gap_is_noise=%d informative=%d, path1=%d, path2=%d",
                  log_prefix_.c_str(), ping_decision.ratio,
                  ping_decision.chirp_corr, frame_policy::kPingCorrFloor,
                  sync_gap_error_samples_, ping_decision.chirp_cfo_hz,
                  cfoAcquisitionRangeHz(),
                  ping_decision.ldpc_decode_succeeded ? 1 : 0,
                  ping_decision.ldpc_magic_valid ? 1 : 0,
                  pingGapNoiseSummary(ping_decision.gap_noise).c_str(),
                  ping_decision.gap_is_noise ? 1 : 0,
                  ping_decision.gap_test_informative ? 1 : 0,
                  ping_decision.ping_by_silence ? 1 : 0,
                  ping_decision.ping_by_chirp_lock ? 1 : 0);

        // A frame that carries the M-FSK handshake signature is a handshake frame that failed to
        // decode (a weak CONNECT / CONNECT_ACK, kept for combining), not a PING: no PONG for it
        // (INV-HANDSHAKE-COMBINE-001). In the decoder, so the GUI, the TNC and the tools all agree;
        // the GUI's 20 s responder window (app.cpp) covered only the GUI and only one retry.
        if (ping_decision.is_ping &&
            last_handshake_signature_z_ >= handshake_mfsk::kSignatureFrameZ) {
            LOG_MODEM(INFO, "[%s] Not a PING: the frame carries the M-FSK handshake signature "
                            "(z=%.1f) - a handshake frame that did not decode",
                      log_prefix_.c_str(), last_handshake_signature_z_);
        } else if (ping_decision.is_ping) {
            emitPingFrame(ctx, ping_decision, true);
            return true;
        }
    }
    return false;
}

// The frame's decode time and outcome into the stats, and its quality metrics into the result.
void StreamingDecoder::recordDecodeTimeAndMetrics(FrameDecodeAttempt& ctx) {
    DecodeResult& result = ctx.result;
    auto decode_end = std::chrono::steady_clock::now();
    float ms = std::chrono::duration<float, std::milli>(decode_end - ctx.decode_start).count();

    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        if (result.success) stats_.frames_decoded++;
        else stats_.frames_failed++;
        stats_.avg_decode_time_ms = 0.9f * stats_.avg_decode_time_ms + 0.1f * ms;
    }

    if (ctx.is_ofdm && waveform_) {
        populateDecodeMetrics(result, ctx.is_ofdm, waveform_->estimatedCFO());
    } else {
        populateDecodeMetrics(result, ctx.is_ofdm, sync_cfo_);
    }
}

// Feeds the fading meter from a frame whose measurement is clean (a handshake frame, or a connected
// OFDM data frame with clean LTS timing) and logs why a data frame's reading is held.
void StreamingDecoder::noteDecodedFrameFadingIndex(const FrameDecodeAttempt& ctx) {
    const DecodeResult& result = ctx.result;
    const bool clean_fading_timing = hasCleanFadingMeasurementTiming(result);
    const bool initial_link_quality_frame =
        result.success && !connected_ && waveform_;
    const bool measurement_quality_data_frame =
        result.success && connected_ && ctx.is_ofdm && !ctx.is_non_data_frame &&
        clean_fading_timing;
    if (initial_link_quality_frame) {
        noteFadingIndex(sessionFadingIndex(/*channel_evidence_ok=*/false));
    } else if (measurement_quality_data_frame) {
        noteFadingIndex(result.lts_fading_index);
    } else if (result.success && connected_ && ctx.is_ofdm && !ctx.is_non_data_frame &&
               sync_from_full_anchor_fallback_) {
        LOG_MODEM(INFO,
                  "[%s] Fading measurement held: decoded via full-anchor DATA fallback "
                  "(candidate=%.3f, keeping %.3f)",
                  log_prefix_.c_str(), result.lts_fading_index,
                  last_fading_index_.load());
    } else if (result.success && connected_ && ctx.is_ofdm && !ctx.is_non_data_frame &&
               !clean_fading_timing) {
        LOG_MODEM(INFO,
                  "[%s] Fading measurement held: LTS timing offset %.1f samples "
                  "contaminates magnitude-CV (candidate=%.3f, keeping %.3f, "
                  "pilot_freq_cv=%.3f pilot_temporal_cv=%.3f pilot_symbol_cv=%.3f)",
                  log_prefix_.c_str(), result.lts_timing_offset_samples,
                  result.lts_fading_index, last_fading_index_.load(),
                  result.pilot_frequency_cv, result.pilot_temporal_cv,
                  result.pilot_symbol_mean_cv);
    }
}

// Delivers a frame with decoded codewords (queue, frame callback), first settling the physical
// turn's end for the half-duplex air gate; logs a failed decode. True when the delivery reset the
// decoder (the caller stops).
bool StreamingDecoder::deliverDecodedFrame(FrameDecodeAttempt& ctx) {
    DecodeResult& result = ctx.result;
    if (result.success || result.codewords_ok > 0) {
        // Decoded codewords are SUBSTANTIVE peer-TX evidence (noise
        // candidates never survive LDPC) — feeds the ack-repeat cancel gate.
        stampRxSubstantive();
        const bool physical_burst_end =
            frame_policy::hasPhysicalBurstEndMarker(
                result.success, connected_, ctx.is_ofdm, burst_transport_rx_,
                result.frame_data) ||
            frame_policy::hasMcDpskTurnEndMarker(
                result.success, connected_, mode_ == protocol::WaveformMode::MC_DPSK,
                result.frame_data);
        if (result.success && anchored_burst_backstop_armed_ &&
            v2::isDataFrame(result.frame_type)) {
            // Descriptor/group framing can fail while independently-decodable
            // Good-channel DATA survives. Preserve that positive evidence for
            // the timer fallback: it may still owe an async cumulative SACK if
            // the marked tail dies, but it must never report a fabricated 0/N.
            anchored_burst_payload_seen_ = true;
        }
        result.physical_turn_complete =
            physical_burst_end ||
            frame_policy::shouldClearProvisionalBurstAirGate(
                result.success, ctx.is_non_data_frame,
                burst_air_end_provisional_.load(std::memory_order_relaxed),
                provisional_burst_anchor_full_chirp_.load(std::memory_order_relaxed),
                provisional_burst_anchor_abs_.load(std::memory_order_relaxed),
                static_cast<uint64_t>(ctx.frame_sync_abs));
        if (result.physical_turn_complete) {
            // A successful classic decode at the accepted anchor is a standalone
            // frame. A CRC-protected physical-end marker likewise proves that a
            // later fallback DATA member is the actual wire tail. By contrast, an
            // unmarked later member keeps the conservative ceiling. A protocol
            // FINAL remains only a logical boundary. Clear before the callback so
            // its cumulative ACK carries safe reverse-egress provenance.
            clearProvisionalBurstAirGate();
        } else if (result.success && result.physical_count > 0 &&
                   result.physical_index < result.physical_count - 1 && ctx.frame_len > 0) {
            // INV-OFDM-FRAME-001: an unmarked member that says which of its turn's frames it is
            // replaces the descriptorless ceiling (~11 s after the anchor) with the turn's real
            // end: the frames that follow it at this frame's stride. Its ACK then waits exactly
            // for the burst, not for the sender's whole ACK window. The end is kept: a later
            // anchor inside it is a member of this turn (armProvisionalBurstAirGate).
            const uint64_t following = static_cast<uint64_t>(
                result.physical_count - 1 - result.physical_index);
            const uint64_t exact_end = static_cast<uint64_t>(ctx.frame_sync_abs) +
                                       (following + 1) * static_cast<uint64_t>(ctx.frame_len);
            position_turn_end_abs_.store(exact_end, std::memory_order_relaxed);
            if (burst_air_end_provisional_.load(std::memory_order_relaxed) &&
                exact_end < burst_air_end_abs_.load(std::memory_order_relaxed)) {
                burst_air_end_abs_.store(exact_end, std::memory_order_relaxed);
                LOG_MODEM(INFO,
                          "[%s] [POSITION] frame %d of %d: the turn ends %llu frame(s) after it - "
                          "air gate set to its end",
                          log_prefix_.c_str(), result.physical_index + 1, result.physical_count,
                          static_cast<unsigned long long>(following));
            }
        }
        {
            std::lock_guard<std::mutex> qlock(queue_mutex_);
            frame_queue_.push(result);
        }
        if (mode_ == protocol::WaveformMode::MC_DPSK) {
            captureConstellationSnapshot();  // the GUI's view (OFDM paths capture their own)
        }
        if (result.success && frame_callback_) {
            frame_callback_(result);
        }
        if (resetDuringDecode(ctx)) {
            return true;
        }

        if (result.success && connected_ && ctx.is_ofdm) {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_from_warm_timed_window_ = false;
        }

        if (last_physical_snr_valid_.load()) {
            // Two SNRs, two questions: physical = the CHANNEL's in-band S:N
            // (power ratio vs the burst-time noise ref); the routed SNR is the
            // demod-usable EFFECTIVE S:N (coherence-weighted — CFO/clock/jitter
            // wander lands in its residual). Their gap IS the hardware chain's
            // implementation loss, visible per frame.
            LOG_MODEM(INFO, "[%s] StreamingDecoder: Frame decoded, %d/%d CWs, SNR=%.1f dB (%s) [physical %.1f dB in-band], CFO=%.1f Hz",
                      log_prefix_.c_str(), result.codewords_ok, result.codewords_ok + result.codewords_failed,
                      result.snr_db, snrSourceToString(result.snr_source),
                      last_physical_snr_db_.load(), result.cfo_hz);
        } else {
            LOG_MODEM(INFO, "[%s] StreamingDecoder: Frame decoded, %d/%d CWs, SNR=%.1f dB (%s), CFO=%.1f Hz",
                      log_prefix_.c_str(), result.codewords_ok, result.codewords_ok + result.codewords_failed,
                      result.snr_db, snrSourceToString(result.snr_source), result.cfo_hz);
        }
    } else {
        LOG_MODEM(WARN, "[%s] StreamingDecoder: Decode failed (cw_ok=%d, cw_fail=%d, is_ping=%d)",
                  log_prefix_.c_str(), result.codewords_ok, result.codewords_failed, result.is_ping ? 1 : 0);
    }
    return false;
}

// How far the search moves past this frame: a decoded frame's own span, or just past the training
// of a failed MC-DPSK decode.
size_t StreamingDecoder::samplesConsumedByFrame(const FrameDecodeAttempt& ctx) {
    const DecodeResult& result = ctx.result;
    // Calculate consumed samples based on actual frame content
    // For non-data frames (control/connect), use exact sample count to avoid eating into next frame
    size_t consumed = ctx.frame_len;
    if (result.success && ctx.is_ofdm && waveform_) {
        // Use exact sample count for decoded OFDM frames when the copied buffer
        // was larger than the frame. This matters when a header-derived CW count
        // is smaller than a configured/probe-sized buffer.
        const int actual_cw = result.codewords_ok + result.codewords_failed;
        if (actual_cw > 0) {
            const size_t exact_consumed =
                static_cast<size_t>(waveform_->getMinSamplesForCWCount(actual_cw));
            if (ctx.is_non_data_frame) {
                const size_t adjusted_consumed = frame_policy::consumedSamplesForDecodedFrame(
                    result.success, ctx.is_ofdm, ctx.is_non_data_frame, actual_cw, consumed, exact_consumed);
                if (adjusted_consumed < consumed) {
                    LOG_MODEM(INFO, "[%s] Non-data frame (%d CWs): advancing %zu samples (not %zu)",
                              log_prefix_.c_str(), actual_cw, adjusted_consumed, consumed);
                    consumed = adjusted_consumed;
                }
            } else if (exact_consumed < consumed) {
                LOG_MODEM(INFO, "[%s] DATA frame (%d CWs): advancing %zu samples (not %zu)",
                          log_prefix_.c_str(), actual_cw, exact_consumed, consumed);
                consumed = exact_consumed;
            }
        }
    }
    if (result.success && !ctx.is_ofdm && waveform_) {
        // The look-ahead can be longer than the frame (it covers a DBPSK codeword, or a whole
        // compact frame): a decoded MC-DPSK frame advances by its own span.
        const int actual_cw = result.codewords_ok + result.codewords_failed;
        if (actual_cw > 0) {
            const size_t own_span =
                static_cast<size_t>(waveform_->getMinSamplesForCWCount(actual_cw));
            LOG_MODEM(DEBUG, "[%s] Decoded MC-DPSK frame (%d CWs, %s): advancing min(%zu, %zu)",
                      log_prefix_.c_str(), actual_cw, modulationToString(waveform_->getModulation()),
                      consumed, own_span);
            consumed = std::min(consumed, own_span);
        }
    }
    // A FAILED MC-DPSK decode proves nothing about the audio after its chirp: resume the search
    // just past the training start the chirp proved, not at the end of the longest frame the
    // decode hypothesized (a 16-FSK look-ahead is 506880 samples, 10.5 s). A connected listener locks
    // every OFDM frame's dual chirp (the same chirp) and fails it; skipping each failed span would
    // hide the frames after it - an MC-DPSK DISCONNECT 5 s behind an OFDM control frame would never
    // be searched (BUG-MCDPSK-FAILED-SPAN-SKIP, StreamingMCDPSK runControlFrameAtListener). Starting past the
    // training start cannot re-lock the same chirp (it precedes the training).
    if (!ctx.is_ofdm && !result.success && !result.is_ping && mode_ == protocol::WaveformMode::MC_DPSK) {
        const size_t past_training = std::min<size_t>(consumed, CORRELATION_STEP);
        if (past_training < consumed) {
            LOG_MODEM(DEBUG, "[%s] Failed MC-DPSK decode: resuming the search %zu samples past "
                      "its training (not %zu)", log_prefix_.c_str(), past_training, consumed);
            consumed = past_training;
        }
    }
    return consumed;
}

// Warm-sync bookkeeping after a connected OFDM decode: a success extends frame-arrival tracking; a
// 0-CW failure with no frame evidence forces a full chirp+LTS re-anchor (not while this station
// listens for a tone ACK: that is its own burst's echo).
void StreamingDecoder::updateFrameArrivalAfterDecode(const FrameDecodeAttempt& ctx,
                                                     size_t next_search_abs) {
    const DecodeResult& result = ctx.result;
    if (result.success && connected_ && ctx.is_ofdm) {
        noteFrameArrivalSuccess(ctx.frame_sync_abs, next_search_abs);
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (!ctx.is_non_data_frame) {
            sync_controller_.expect_full_ofdm_anchor_ = false;
        }
    } else if (!result.success && result.codewords_ok == 0 && !result.frame_evidence &&
               connected_ && ctx.is_ofdm) {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (sync_from_warm_timed_window_) {
            noteFrameArrivalSyncMissLocked();
            sync_from_warm_timed_window_ = false;
        }
        // SELF-ECHO GUARD: while the tone-burst ACK monitor is ARMED we are the
        // DATA-SENDER in our post-burst ACK-listen turnaround — the peer emits ONLY a
        // tone-burst ACK, never OFDM data. A 0-CW OFDM "decode" here is our OWN
        // transmitted burst echoing back through the medium (self-echo; corr 0.96-0.98 at sample
        // positions inside our just-transmitted span). Forcing a full chirp+LTS
        // re-anchor on it re-arms a 120000-sample blind search that consumes the RX
        // path so we MISS the receiver's crater-demote tone-ACK (the fast path that
        // resolves a 16QAM crater in ~3.5 s), dropping us to a
        // 2x-RTO collapse (~36 s). Suppress the destructive
        // re-anchor during the ACK window; the tone monitor keeps running and hears
        // the ACK, so the existing fast demote fires. A genuine receiver decoding
        // real peer OFDM data does NOT arm the monitor -> isArmed()==false ->
        // legitimate crater re-anchoring is untouched. Sender-local, no wire change.
        const bool ack_listen_self_echo = toneMonitorArmed();
        if (protocol::isOFDMMode(mode_) && !ack_listen_self_echo) {
            resetFrameArrivalTrackingLocked();
            sync_controller_.expect_full_ofdm_anchor_ = true;
            sync_controller_.clearRejectStreak();
            LOG_MODEM(WARN,
                      "[%s] OFDM decode failed with 0/%d CWs; forcing full chirp+LTS re-anchor",
                      log_prefix_.c_str(), result.codewords_failed);
        } else if (ack_listen_self_echo) {
            LOG_MODEM(INFO,
                      "[%s] SELF-ECHO 0-CW during ACK-listen (monitor armed) — "
                      "skipping re-anchor so the crater-demote tone-ACK is heard",
                      log_prefix_.c_str());
        }
    }
}

// The frame no stage kept: the search resumes past the samples it consumed, after the warm-sync
// bookkeeping - unless it is a lost compact MC-DPSK first frame whose burst continues.
void StreamingDecoder::advancePastDecodedFrame(const FrameDecodeAttempt& ctx) {
    const size_t consumed = samplesConsumedByFrame(ctx);
    size_t next_block_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    size_t next_search_abs = ctx.frame_sync_abs + consumed;
    updateFrameArrivalAfterDecode(ctx, next_search_abs);

    // An MC-DPSK burst continues only behind a compact DATA first frame
    // (deliverMcDpskCompactFirstFrame) or a lost one (below): this path decodes no MC-DPSK DATA
    // (decodeMCDPSKFrameImpl: control and handshake frames only).
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: a lost compact DATA first frame (no v2 decode either)
    // does not lose the rest of its burst: it continues at its fixed positions, as after a lost
    // middle frame (INV-MCDPSK-FRAME-001).
    if (!ctx.result.success && ctx.mc_lost_compact_first_frame &&
        continueMcDpskCompactBurstAfterLostFirstFrame(ctx.frame_sync_abs, ctx.decode_cfo,
                                                      next_block_pos, next_search_abs)) {
        return;
    }
    // Burst over (or non-burst) - skip past everything we decoded and return to SEARCHING
    if (!ctx.is_ofdm) {
        pending_total_cw_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(next_block_pos);
        sync_controller_.ring_.setSearchFloorLocked(next_search_abs);
        last_decoded_sync_pos_ = sync_position_;
        // A failed MC-DPSK decode resumes just past its training (samplesConsumedByFrame), seconds
        // inside the span it held (a stage, the 16-FSK look-ahead: up to 10.5 s). That audio waited
        // on the decoder, not on a slow search: walk it. The load-shed took it as a backlog and threw
        // away the frames it was rewound to find (BUG-MCDPSK-REWIND-SHED).
        if (!ctx.is_ofdm) {
            sync_controller_.protectFromLoadShedUntilLocked(ctx.frame_sync_abs + ctx.frame_len);
        }
    }

    state_ = DecoderState::SEARCHING;
}
// ============================================================================
// HELPERS
// ============================================================================

float StreamingDecoder::chirpSyncQualityDb(float corr) {
    float snr = (corr - 0.15f) / 0.03f;
    return std::max(-5.0f, std::min(30.0f, snr));
}


DecodeResult StreamingDecoder::decodeFrame(const std::vector<float>& soft_bits, float snr, float cfo) {
    DecodeResult result;
    result.snr_db = snr;
    result.snr_source = SNRSource::SYNC_QUALITY;
    result.sync_quality_db = snr;
    result.cfo_hz = cfo;

    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;

    if (soft_bits.size() < LDPC_BLOCK) return result;

    CodeRate rate = connected_ ? code_rate_ : CodeRate::R1_4;
    size_t bytes_per_cw = v2::getBytesPerCodeword(rate);
    frame_decoder_.codec_->setRate(rate);

    // ========================================================================
    // MC-DPSK: Simple sequential decode (no frame interleaving ever)
    // OFDM: a 1-CW LDPC control frame first, else the fixed-CW turbo DATA frame
    // ========================================================================

    // For MC-DPSK, ALWAYS use simple sequential decode - skip all frame interleaving logic
    if (mode_ == protocol::WaveformMode::MC_DPSK) {
        return decodeMcDpskFrameWithUntrackedFallback(soft_bits, rate, bytes_per_cw, snr, cfo);
    }

    // ========================================================================
    // OFDM: control frame first, then the fixed-CW DATA frame
    // ========================================================================
    // 1. First, try to decode the first 648 bits as an LDPC codeword (CW0)
    // 2. If it's a valid 1-CW control frame → done
    // 3. If CW0 is no LDPC codeword → decode the turbo DATA frame
    // Every OFDM frame is one of the two: a control frame is ONE R1/4 LDPC codeword, a DATA
    // frame ONE turbo codeword.
    // ========================================================================

    // Skip single-CW control probes when we already know this is a fixed-CW data
    // frame. Frames latched by the connected-OFDM escalation are data-only; probing
    // them as R1/4 control burns LDPC time on the Pi before the real fixed-frame
    // decode starts.
    const bool pending_fixed_cw = isFixedFrameCwCount(pending_total_cw_);
    const bool known_fixed_cw = pending_fixed_cw;

    // R1/4 fast-path: control frames are always encoded at R1/4 (hardened)
    // Try R1/4 first — if it's a valid 1-CW control frame, return immediately.
    if (!known_fixed_cw && rate != CodeRate::R1_4 && soft_bits.size() >= LDPC_BLOCK) {
        if (tryOfdmControlFastPath(soft_bits, rate, result)) {
            return result;
        }
    }

    // Step 1: Try to decode CW0 as an LDPC codeword at the session rate.
    // A fixed-CW DATA frame is one turbo codeword, so CW0 fails here and we fall
    // through to the turbo decode below.
    //
    // Skip the probe entirely when the connected-OFDM escalation already set
    // pending_total_cw_ to a fixed-frame CW count (the frame is fixed-CW data, never a
    // control frame).
    if (probeOfdmFirstCodeword(soft_bits, known_fixed_cw, bytes_per_cw, result)) {
        return result;
    }
    // CW0 decode failed or invalid magic (or the probe was skipped): the turbo DATA frame
    LOG_MODEM(DEBUG, "[%s] CW0 decode failed/invalid - trying frame deinterleave", log_prefix_.c_str());

    // Step 2: decode the fixed-CW DATA frame: ONE turbo codeword over cw x 648 air bits.
    int decode_cw_count = pending_fixed_cw ? pending_total_cw_ : dataFrameCodewords();

    const size_t frame_air_bits =
        static_cast<size_t>(v2::sanitizeFixedFrameCodewords(decode_cw_count)) * LDPC_BLOCK;
    if (soft_bits.size() < frame_air_bits) {
        return result;
    }
    LOG_MODEM(DEBUG, "[%s] Attempting %d-CW frame decode",
              log_prefix_.c_str(), decode_cw_count);

    const auto _profile_fs_start_ = std::chrono::steady_clock::now();
    auto cw_status = decodeOfdmTurboFrame(soft_bits, rate, decode_cw_count);

    const int header_cw_count = fixedFrameHeaderCwCount(cw_status);
    if (header_cw_count > 0 && header_cw_count != decode_cw_count) {
        const size_t header_frame_bits =
            static_cast<size_t>(header_cw_count) * LDPC_BLOCK;
        if (soft_bits.size() >= header_frame_bits) {
            LOG_MODEM(INFO, "[%s] Fixed-frame header says %d CWs; retrying decode (was %d)",
                      log_prefix_.c_str(), header_cw_count, decode_cw_count);
            decode_cw_count = header_cw_count;
            cw_status = decodeOfdmTurboFrame(soft_bits, rate, decode_cw_count);
        }
    }
    retryLoneDataFrameAtLowerRates(soft_bits, rate, decode_cw_count, cw_status);
    copyCodewordDiagnostics(result, cw_status);
    if (!cw_status.allSuccess() && waveform_) {
        result.frame_evidence = waveform_->getLastLTSPairChi() >= kFrameEvidenceChi;
    }

    // Record duration into failed_4cw_after_peek if this attempt failed.
    // Note: this duration also counts inside decode_fixed_frame_total — it's an
    // approximate subset.
    if (!cw_status.allSuccess()) {
        const uint64_t _profile_fs_us_ = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - _profile_fs_start_).count());
        ultra::timing::globalDecoderProfile()
            .failed_4cw_after_peek.addSample(_profile_fs_us_);
    }

    result.codewords_ok = 0;
    result.codewords_failed = 0;
    for (size_t i = 0; i < cw_status.decoded.size(); ++i) {
        if (cw_status.decoded[i]) {
            result.codewords_ok++;
        } else {
            result.codewords_failed++;
        }
    }

    if (cw_status.allSuccess()) {
        result.success = true;
        last_decoded_data_rate_ = rate;  // after a lone frame's lower-rate retry, that rate
        result.frame_data = cw_status.reassemble();
        if (last_turbo_position_count_ > 0) {
            // A compact frame's place in its physical turn (INV-OFDM-FRAME-001).
            result.physical_index = last_turbo_position_index_;
            result.physical_count = last_turbo_position_count_;
        }

        if (result.frame_data.empty()) {
            // The turbo CRC passed but reassemble failed (bad header)
            result.success = false;
            LOG_MODEM(WARN, "[%s] Frame decode: %d/%zu CWs OK but reassemble FAILED",
                      log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size());
        } else {
            // Parse header to get frame type
            if (result.frame_data.size() >= 3) {
                result.frame_type = static_cast<v2::FrameType>(result.frame_data[2]);
            }
        }

        LOG_MODEM(INFO, "[%s] Frame deinterleave decode SUCCESS (%d/%zu CWs, data=%zu bytes)",
                  log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size(),
                  result.frame_data.size());
        return result;
    } else {
        LOG_MODEM(DEBUG, "[%s] Frame deinterleave decode FAILED (%d/%zu CWs)",
                  log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size());

        // Step 2b: If the frame decode failed, check if it's a 1-CW control frame
        // Catches ACK frames that were escalated to fixed-frame decode by a failed peek
        // Try R1/4 first (control frames hardened), then code_rate_ fallback
        if (salvageOneCodewordControlFrame(soft_bits, CodeRate::R1_4, result))
            return result;
        if (rate != CodeRate::R1_4 && salvageOneCodewordControlFrame(soft_bits, rate, result))
            return result;
    }

    return result;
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
                DecodeResult plain = decodeMCDPSKFrame(untracked, rate, bytes_per_cw, snr, cfo);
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

// R1/4 fast path: control frames are always encoded at R1/4 (hardened). True when the first codeword
// is a valid 1-CW control frame (the result is filled); otherwise the codec is back at the session
// rate.
bool StreamingDecoder::tryOfdmControlFastPath(const std::vector<float>& soft_bits, CodeRate rate,
                                              DecodeResult& result) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    frame_decoder_.codec_->setRate(CodeRate::R1_4);
    std::vector<float> cw0_r14(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
    std::pair<bool, Bytes> probe;
    {
        ultra::timing::ScopedTimer _profile_(
            ultra::timing::globalDecoderProfile().ofdm_cw0_probe_decode);
        probe = frame_decoder_.codec_->decode(cw0_r14);
    }
    auto [ok_r14, data_r14] = probe;
    size_t bpc_r14 = v2::getBytesPerCodeword(CodeRate::R1_4);

    if (ok_r14 && data_r14.size() >= 2
        && data_r14[0] == 0x55 && data_r14[1] == 0x4C) {
        if (data_r14.size() > bpc_r14) data_r14.resize(bpc_r14);
        auto hdr_r14 = v2::parseHeader(data_r14);
        if (hdr_r14.valid && hdr_r14.total_cw == 1) {
            LOG_MODEM(INFO, "[%s] R1/4 control fast-path OK", log_prefix_.c_str());
            result.success = true;
            result.codewords_ok = 1;
            result.frame_data = data_r14;
            result.frame_type = hdr_r14.type;
            return true;
        }
    }
    // Restore rate for remaining decode paths
    frame_decoder_.codec_->setRate(rate);
    return false;
}

// The first codeword as an LDPC codeword at the session rate (skipped when the frame is known to be
// fixed-CW data). True when it decoded to a frame header: the result is then final (a 1-CW control
// frame, or a failed frame).
bool StreamingDecoder::probeOfdmFirstCodeword(const std::vector<float>& soft_bits,
                                              bool known_fixed_cw, size_t bytes_per_cw,
                                              DecodeResult& result) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    std::pair<bool, Bytes> raw_probe;
    bool ok0 = false;
    Bytes data0;
    if (known_fixed_cw) {
        ultra::timing::globalDecoderProfile()
            .raw_cw0_probe_skipped.fetch_add(1, std::memory_order_relaxed);
        // Fall through directly to the fixed-CW frame decode below.
    } else {
        std::vector<float> cw0_bits(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
        {
            ultra::timing::ScopedTimer _profile_(
                ultra::timing::globalDecoderProfile().ofdm_cw0_probe_decode);
            raw_probe = frame_decoder_.codec_->decode(cw0_bits);
        }
        ok0 = raw_probe.first;
        data0 = std::move(raw_probe.second);
    }

    if (ok0 && data0.size() >= 2 && data0[0] == 0x55 && data0[1] == 0x4C) {
        // CW0 decoded and has valid magic - check if it's a control frame
        if (data0.size() > bytes_per_cw) data0.resize(bytes_per_cw);

        auto hdr = v2::parseHeader(data0);
        if (!hdr.valid) {
            // The codeword decoded, its header did not: a failed frame with one codeword good.
            result.codewords_ok = 1;
            return true;
        }
        result.frame_type = hdr.type;

        if (hdr.total_cw == 1) {
            // === Control frame (1 CW) - no frame interleaving ===
            LOG_MODEM(DEBUG, "[%s] Control frame decoded (1 CW)", log_prefix_.c_str());
            result.success = true;
            result.codewords_ok = 1;
            result.frame_data = data0;
            return true;
        }
        // A header naming more than one LDPC codeword: no OFDM frame is one (control frames are
        // one R1/4 codeword, DATA frames one turbo codeword, whose CW0 is no LDPC codeword).
        LOG_MODEM(DEBUG, "[%s] CW0 header declares %d CWs - no such OFDM frame",
                  log_prefix_.c_str(), hdr.total_cw);
        return true;
    }
    return false;
}

// The fixed-CW DATA frame: ONE turbo codeword over cw x 648 air bits, then whole-frame chase
// combining with earlier receptions of the same frame.
v2::CodewordStatus StreamingDecoder::decodeOfdmTurboFrame(const std::vector<float>& soft_bits,
                                                          CodeRate rate, int cw_count) {
    // One turbo codeword over the whole frame. Same air bits, same status vector shape
    // as a per-codeword decode (see frame_v2.hpp). Both layouts in one decode
    // (INV-OFDM-FRAME-001): the compact one for this session's direction (peer -> us)
    // and the v2 one.
    const uint32_t session_peer = mc_compact_peer_hash_.load();
    const uint32_t session_local = mc_compact_local_hash_.load();
    const bool session_known = session_peer != 0 && session_local != 0;
    if (!session_known) {
        std::shared_ptr<MonitorSeedBook> book;
        {
            std::lock_guard<std::mutex> lock(monitor_mutex_);
            book = monitor_seed_book_;
        }
        if (book) return decodeOfdmTurboFrameSeedSearch(*book, soft_bits, rate, cw_count);
    }
    protocol::ofdm_frame::DecodeResult frame_detail;
    auto st = protocol::ofdm_frame::decodeStatus(
        soft_bits, rate, cw_count, session_peer, session_local,
        session_known, &frame_detail);
    LOG_MODEM(DEBUG, "[%s] OFDM turbo decode: %s, session peer=0x%06X local=0x%06X "
              "known=%d, rate=%s cw=%d, %zu soft bits, %d iterations",
              log_prefix_.c_str(), st.allSuccess() ? "OK" : "FAILED",
              session_peer & 0xFFFFFFu, session_local & 0xFFFFFFu, session_known ? 1 : 0,
              codeRateToString(rate), cw_count, soft_bits.size(),
              frame_detail.iterations);
    last_turbo_position_index_ = -1;
    last_turbo_position_count_ = 0;
    if (frame_detail.ok && frame_detail.compact && frame_detail.position.known()) {
        last_turbo_position_index_ = frame_detail.position.index;
        last_turbo_position_count_ = frame_detail.position.count;
    }
    const Bytes& hard_info = frame_detail.hard_info;
    return chaseCombineTurboFrame(soft_bits, rate, cw_count, session_peer, session_local,
                                  session_known, frame_detail.compact, hard_info, std::move(st));
}

// Monitor only (INV-MONITOR-SEED-001, monitor_seed_book.hpp): a receiver without the session's
// addresses decodes against the monitor's direction seeds; a frame none verifies, whose solved seed
// its own header confirms, goes to the book as a candidate - and stays a FAILED decode here: a
// candidate moves no receiver state. No chase combining: without the session's addresses a failed
// frame has no key two receptions would share.
v2::CodewordStatus StreamingDecoder::decodeOfdmTurboFrameSeedSearch(
    MonitorSeedBook& book, const std::vector<float>& soft_bits, CodeRate rate, int cw_count) {
    bool solve = false;
    const auto hypotheses = book.hypotheses(solve);
    protocol::ofdm_frame::SeedSearchResult detail;
    auto st = protocol::ofdm_frame::decodeStatusSeedSearch(
        soft_bits, rate, cw_count,
        std::span<const protocol::ofdm_frame::SeedHypothesis>(hypotheses.data(), hypotheses.size()),
        solve, &detail);
    LOG_MODEM(DEBUG, "[%s] OFDM turbo decode (monitor seed search, %zu seeds%s): %s%s, rate=%s "
              "cw=%d, %d iterations",
              log_prefix_.c_str(), hypotheses.size(), solve ? ", solving" : "",
              st.allSuccess() ? "OK" : "FAILED", detail.candidate ? " (seed candidate)" : "",
              codeRateToString(rate), cw_count, detail.decoded.iterations);
    last_turbo_position_index_ = -1;
    last_turbo_position_count_ = 0;
    if (detail.decoded.ok && detail.decoded.compact && detail.decoded.position.known()) {
        last_turbo_position_index_ = detail.decoded.position.index;
        last_turbo_position_count_ = detail.decoded.position.count;
    }
    if (detail.candidate) {
        MonitorSeedBook::Candidate c;
        c.seed = detail.candidate_seed;
        c.header = detail.candidate_header;
        c.info = std::move(detail.candidate_info);
        c.rate = rate;
        c.cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
        c.modulation = current_modulation_;
        c.waveform = mode_;
        c.snr_db = sync_snr_;
        c.cfo_hz = sync_cfo_;
        c.burst_index = burst_logical_index_;
        book.reportCandidate(std::move(c));
        monitor_candidate_this_frame_ = true;  // the frame's rung is found: no rung ladder
    }
    return st;
}

// The turbo frame's HARQ: a failed reception is combined with the stored ones of the same frame
// (keyed by its header) and decoded again; a decoded frame drops its history.
v2::CodewordStatus StreamingDecoder::chaseCombineTurboFrame(
    const std::vector<float>& soft_bits, CodeRate rate, int cw_count, uint32_t session_peer,
    uint32_t session_local, bool session_known, bool frame_compact, const Bytes& hard_info,
    v2::CodewordStatus st) {
    // Whole-frame chase combining. FRESH decode first (above), so a stored
    // history can never block a decode the fresh reception manages alone.
    const size_t air_bits =
        static_cast<size_t>(v2::sanitizeFixedFrameCodewords(cw_count)) *
        v2::LDPC_CODEWORD_BITS;
    if (!harq_buffer_ || !harq_buffer_->enabled() || soft_bits.size() < air_bits) {
        return st;
    }
    // Key from the decoded frame on success, or from the failed decode's hard
    // decisions when their header passes its own CRC (v2: magic + 16-bit HCRC;
    // compact: the session-seeded header CRC). Both receptions of one frame must
    // build the same key, so a compact frame keys on its compact header either way.
    struct KeyHeader {
        uint32_t src = 0, dst = 0;
        uint16_t seq = 0, hcrc = 0;
        uint8_t flags = 0;
    };
    std::optional<KeyHeader> kh;
    if (session_known && (!st.allSuccess() || frame_compact)) {
        if (const auto ch = protocol::ofdm_frame::parseHeader(
                hard_info, rate, cw_count, session_peer,
                session_local)) {
            kh = KeyHeader{session_peer & 0xFFFFFFu, session_local & 0xFFFFFFu,
                           ch->seq, ch->header_crc, ch->flags};
        }
    }
    if (!kh) {
        const Bytes& hsrc = st.allSuccess() ? st.data[0] : hard_info;
        if (hsrc.size() >= v2::DataFrame::HEADER_SIZE) {
            const auto hdr = v2::parseHeader(hsrc);
            if (hdr.valid && !hdr.is_control &&
                hdr.total_cw == v2::sanitizeFixedFrameCodewords(cw_count) &&
                !v2::isOFDMBurstPadHeader(hdr)) {
                kh = KeyHeader{hdr.src_hash, hdr.dst_hash, hdr.seq,
                               static_cast<uint16_t>(
                                   (static_cast<uint16_t>(hsrc[15]) << 8) | hsrc[16]),
                               hsrc[3]};
            }
        }
    }
    if (!kh) {
        return st;
    }
    fec::SoftCombineBuffer::HarqKeyInputs ki;
    ki.sender_hash = kh->src;
    ki.dst_hash = kh->dst;
    ki.seq = kh->seq;
    ki.rate = rate;
    ki.cw_count = static_cast<uint8_t>(v2::sanitizeFixedFrameCodewords(cw_count));
    ki.cw_index = fec::SoftCombineBuffer::kWholeFrameCwIndex;
    ki.modulation = current_modulation_;
    ki.physical_burst_end = (kh->flags & v2::Flags::PHYSICAL_BURST_END) != 0;
    ki.waveform_mode = static_cast<int>(mode_);
    ki.ofdm_data_carriers = ofdm_data_carriers_;
    ki.header_crc = kh->hcrc;
    const auto key = fec::SoftCombineBuffer::makeKey(ki);
    if (st.allSuccess()) {
        harq_buffer_->drop(key);
        return st;
    }
    constexpr int64_t kTurboHarqSameReceptionMs = 3000;
    const int64_t now_fed = audioClockSamples();
    if (key == turbo_harq_last_key_ &&
        audioClockMs(now_fed - turbo_harq_last_fed_) < kTurboHarqSameReceptionMs) {
        return st;  // same reception (timing retry) — never self-combine
    }
    turbo_harq_last_key_ = key;
    turbo_harq_last_fed_ = now_fed;
    std::vector<float> fresh(soft_bits.begin(),
                             soft_bits.begin() + static_cast<std::ptrdiff_t>(air_bits));
    std::vector<float> combined;
    const int attempts = harq_buffer_->combine(key, fresh, combined);
    if (attempts > 1) {
        protocol::ofdm_frame::DecodeResult detail2;
        auto st2 = protocol::ofdm_frame::decodeStatus(
            combined, rate, cw_count, session_peer, session_local,
            session_known, &detail2);
        if (st2.allSuccess()) {
            const auto h2 = v2::parseHeader(st2.data[0]);
            if (h2.valid && h2.seq == kh->seq && h2.src_hash == kh->src &&
                h2.dst_hash == kh->dst) {
                harq_buffer_->drop(key);
                std::fill(st2.harq_attempts.begin(), st2.harq_attempts.end(), attempts);
                if (detail2.compact && detail2.position.known()) {
                    last_turbo_position_index_ = detail2.position.index;
                    last_turbo_position_count_ = detail2.position.count;
                }
                LOG_MODEM(INFO, "[%s] Turbo HARQ: seq=%u recovered from %d combined receptions",
                          log_prefix_.c_str(), static_cast<unsigned>(kh->seq), attempts);
                return st2;
            }
        }
        harq_buffer_->retain(key, std::move(combined));
    } else {
        harq_buffer_->retain(key, std::move(fresh));
    }
    return st;
}

// A DATA frame outside a burst group has no descriptor to declare its rate: the sender
// codes a lone frame at the lowest rate on the session's pilot grid that holds it
// (INV-LONE-RATE-001). Same soft bits, so decode them at each of those rates, but only
// when the LTS says a frame is really there (no extra decodes on noise).
void StreamingDecoder::retryLoneDataFrameAtLowerRates(const std::vector<float>& soft_bits,
                                                      CodeRate& rate, int decode_cw_count,
                                                      v2::CodewordStatus& cw_status) {
    if (!cw_status.allSuccess() && connected_ &&
        burst_logical_index_ < 0 && mode_ == protocol::WaveformMode::OFDM_CHIRP &&
        waveform_ && waveform_->getLastLTSPairChi() >= kFrameEvidenceChi) {
        const CodeRate session_rate = rate;
        for (CodeRate lone_rate :
             ofdm_link_adaptation::sameGridLowerRates(current_modulation_, session_rate)) {
            rate = lone_rate;
            auto lone_status = decodeOfdmTurboFrame(soft_bits, rate, decode_cw_count);
            if (lone_status.allSuccess()) {
                LOG_MODEM(INFO, "[%s] Lone DATA frame decoded at %s (session %s)",
                          log_prefix_.c_str(), codeRateToString(lone_rate),
                          codeRateToString(session_rate));
                cw_status = std::move(lone_status);
                break;
            }
        }
        if (!cw_status.allSuccess()) rate = session_rate;
    }
}

// Step 2b: a failed fixed-frame decode may be a 1-CW control frame (an ACK escalated to a
// fixed-frame decode by a failed peek). True when the first codeword at rate sr is one (the result
// is filled).
bool StreamingDecoder::salvageOneCodewordControlFrame(const std::vector<float>& soft_bits,
                                                      CodeRate sr, DecodeResult& result) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    size_t bpc = v2::getBytesPerCodeword(sr);
    auto [rec_ok, rec_data] = robustDecodeSingleCW(
        soft_bits.data(), LDPC_BLOCK, sr, log_prefix_.c_str());
    if (rec_ok && rec_data.size() >= 2
        && rec_data[0] == 0x55 && rec_data[1] == 0x4C) {
        if (rec_data.size() > bpc) rec_data.resize(bpc);
        auto hdr = v2::parseHeader(rec_data);
        if (hdr.valid && hdr.total_cw == 1) {
            g_salvage_hits.fetch_add(1, std::memory_order_relaxed);
            LOG_MODEM(INFO, "[%s] Salvaged 1-CW control (rate=%d, total_hits=%d)",
                      log_prefix_.c_str(), static_cast<int>(sr),
                      g_salvage_hits.load(std::memory_order_relaxed));
            result.success = true;
            result.codewords_ok = 1;
            result.codewords_failed = 0;
            result.frame_data = rec_data;
            result.frame_type = hdr.type;
            return true;
        }
    }
    return false;
}

// ============================================================================
// DESCRIPTORLESS RUNG HYPOTHESES (INV-DESC-RUNG-PRIOR-001)
// ============================================================================
// A burst's descriptor names its rung. When the descriptor is lost the receiver still knows the
// rung's most likely value: the one it commanded in its last tone ACK (receiver authority: the
// sender obeys at its next burst), with the rung in use as the alternative (that ACK may not have
// been heard). A frame that arrives without its descriptor while the two differ is demodulated at
// the commanded rung first and at the rung in use second, each judged by its CRC: at most one
// extra demodulation per frame, none once a DATA frame decoded (that settles the burst's rung).
// The codeword count travels with the rung (the sender's rule on this channel), so each rung's
// frame is sliced at its own length. Until 2026-12-05 such a frame was demodulated at the rung in
// use only, and a burst whose switch descriptor was lost was lost whole - and its RTO resend too
// when that descriptor fell in the receiver's own ACK (BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG).

void StreamingDecoder::setCommandedRungPrior(const std::optional<RungProfile>& prior) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    rung_prior_ = prior;
    if (rung_prior_) {
        rung_prior_->cw = rung_prior_->cw > 0 ? v2::sanitizeFixedFrameCodewords(rung_prior_->cw) : 0;
    }
    ++rung_prior_epoch_;  // a new ACK: its burst may come at either rung
}

std::optional<StreamingDecoder::RungProfile> StreamingDecoder::commandedRungInDoubtLocked() const {
    if (!rung_prior_ || rung_prior_->cw <= 0 || rung_prior_epoch_ == rung_prior_settled_epoch_) {
        return std::nullopt;
    }
    if (rung_prior_->mod == current_modulation_ && rung_prior_->rate == code_rate_) {
        return std::nullopt;  // the rung in use: no switch was commanded
    }
    return rung_prior_;
}

void StreamingDecoder::syncStructurePriorGridLocked() {
    if (!waveform_) return;
    int spacing = 0;
    if (connected_ && protocol::isOFDMMode(mode_) && !rung_trial_.active) {
        if (const auto prior = commandedRungInDoubtLocked()) {
            spacing = ofdm_link_adaptation::recommendedPilotSpacing(prior->mod, prior->rate);
        }
    }
    waveform_->setStructurePriorPilotSpacing(spacing);
    // Monitor only (setMonitorRungLadder): while the session's rung is unknown, the structure search
    // tests the pilot grid of every rung of the ladder - a frame on a grid the receiver does not
    // template is never acquired, so the rung ladder never sees it (500 Hz, where the detector
    // rests on the pilots: BUG-MONITOR-LONE-FRAME-NO-PICK). Every template enters the detector's
    // union bound. A station never sets the ladder: the list stays empty.
    std::vector<int> ladder_grids;
    if (monitor_rung_ladder_.load(std::memory_order_relaxed) && connected_ &&
        protocol::isOFDMMode(mode_)) {
        for (const auto& g : monitorRungGroups()) {
            if (std::find(ladder_grids.begin(), ladder_grids.end(), g.spacing) == ladder_grids.end()) {
                ladder_grids.push_back(g.spacing);
            }
        }
        std::sort(ladder_grids.begin(), ladder_grids.end());
    }
    if (ladder_grids != structure_ladder_grids_ || waveform_.get() != structure_ladder_waveform_) {
        structure_ladder_grids_ = ladder_grids;
        structure_ladder_waveform_ = waveform_.get();  // a new waveform (setMode) starts empty
        waveform_->setStructureLadderPilotSpacings(structure_ladder_grids_);
    }
}

int StreamingDecoder::dataFrameCodewords() const {
    if (rung_trial_.active && !rung_trial_.fell_back) return rung_trial_.commanded.cw;
    return fixed_frame_codewords_.load();
}

size_t StreamingDecoder::rungTrialSpanSamples() const {
    if (!rung_trial_.active) return 0;
    if (rung_trial_.fell_back) return rung_trial_.in_use_samples;
    return std::max(rung_trial_.commanded_samples, rung_trial_.in_use_samples);
}

bool StreamingDecoder::rungTrialHoldsCfoFeedback() const {
    return rung_trial_.active && !rung_trial_.fell_back && !rung_trial_.same_grid;
}

void StreamingDecoder::setDecodeProfileLocked(Modulation mod, CodeRate rate) {
    current_modulation_ = mod;
    code_rate_ = rate;
    if (waveform_ && protocol::isOFDMMode(mode_)) {
        waveform_->configure(mod, rate);
        const int pilot_spacing = waveform_->getPilotSpacing();
        ofdm_data_carriers_ = ofdm_link_adaptation::dataCarrierCount(
            ofdm_carriers_, pilot_spacing > 0, pilot_spacing);
    }
}

void StreamingDecoder::endRungTrialLocked() {
    if (!rung_trial_.active) return;
    if (!rung_trial_.fell_back) {
        setDecodeProfileLocked(rung_trial_.in_use.mod, rung_trial_.in_use.rate);
    }
    rung_trial_.active = false;
}

void StreamingDecoder::endRungTrial() {
    if (!rung_trial_.active) return;
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    endRungTrialLocked();
}

void StreamingDecoder::dropRungTrialLocked() {
    rung_trial_.active = false;
}

void StreamingDecoder::settleRungPrior(const char* why, Modulation mod, CodeRate rate) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    const auto in_doubt = commandedRungInDoubtLocked();
    rung_prior_settled_epoch_ = rung_prior_epoch_;
    if (in_doubt) {
        LOG_MODEM(INFO, "[%s] Commanded rung %s %s no longer in doubt until the next ACK: %s (%s %s)",
                  log_prefix_.c_str(), modulationToString(in_doubt->mod),
                  codeRateToString(in_doubt->rate), why, modulationToString(mod),
                  codeRateToString(rate));
    }
}

bool StreamingDecoder::beginRungTrial(FrameDecodeAttempt& ctx) {
    const size_t frame_key = sync_position_ + 1;
    if (rung_trial_.active) {
        if (rung_trial_.frame_key == frame_key) return false;  // this frame's trial goes on
        endRungTrial();                                       // left behind by another frame
    }
    // A connected OFDM frame outside any declared group, at its first pass (a descriptor's group
    // and a group being collected have their rung).
    if (!ctx.is_ofdm || !connected_ || !waveform_ || ctx.control_only_receive ||
        pending_total_cw_ != 0 || burst_logical_index_ >= 0 ||
        sync_controller_.have_burst_descriptor_) {
        return false;
    }
    RungProfile commanded;
    const RungProfile in_use{current_modulation_, code_rate_, fixed_frame_codewords_.load()};
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        const auto prior = commandedRungInDoubtLocked();
        if (!prior) return false;
        commanded = *prior;
    }
    const int carriers = waveform_->getCarrierCount();
    const int samples_per_symbol = waveform_->getSamplesPerSymbol();
    auto frameSpan = [&](const RungProfile& r) {
        return static_cast<size_t>(std::max(0, ofdm_link_adaptation::minSamplesForCWCountExplicit(
            r.cw, r.mod, carriers, /*use_pilots=*/true,
            ofdm_link_adaptation::recommendedPilotSpacing(r.mod, r.rate), samples_per_symbol)));
    };
    rung_trial_ = RungTrial{};
    rung_trial_.active = true;
    rung_trial_.frame_key = frame_key;
    rung_trial_.commanded = commanded;
    rung_trial_.in_use = in_use;
    rung_trial_.commanded_samples = frameSpan(commanded);
    rung_trial_.in_use_samples = frameSpan(in_use);
    rung_trial_.same_grid =
        ofdm_link_adaptation::recommendedPilotSpacing(commanded.mod, commanded.rate) ==
        ofdm_link_adaptation::recommendedPilotSpacing(in_use.mod, in_use.rate);
    ++rung_trials_;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        setDecodeProfileLocked(commanded.mod, commanded.rate);
    }
    LOG_MODEM(INFO,
              "[%s] Frame without its descriptor while %s %s is commanded (in use %s %s): "
              "demodulated at the commanded rung first (cw=%d), then at the rung in use (cw=%d), "
              "each judged by its CRC",
              log_prefix_.c_str(), modulationToString(commanded.mod),
              codeRateToString(commanded.rate), modulationToString(in_use.mod),
              codeRateToString(in_use.rate), commanded.cw, in_use.cw);
    // A marked head's slice was cut for the rung in use: the commanded rung's frame may be longer.
    if (decode_policy::isFullFrameRequirement(ctx.requirement.mode) &&
        ctx.frame_len < rung_trial_.commanded_samples) {
        state_ = DecoderState::SYNC_FOUND;
        return true;
    }
    return false;
}

void StreamingDecoder::narrowSliceToRungTrial(FrameDecodeAttempt& ctx) {
    if (!rung_trial_.active || !decode_policy::isFullFrameRequirement(ctx.requirement.mode)) {
        return;
    }
    const size_t span =
        rung_trial_.fell_back ? rung_trial_.in_use_samples : rung_trial_.commanded_samples;
    if (span > 0 && ctx.frame_buffer.size() > span) {
        ctx.frame_buffer.resize(span);
        ctx.frame_len = span;
    }
}

bool StreamingDecoder::fallBackFromRungTrial(FrameDecodeAttempt& ctx, const char* why) {
    if (!rung_trial_.active || rung_trial_.fell_back) return true;
    LOG_MODEM(INFO,
              "[%s] Frame at the commanded rung %s %s: %s - demodulating it at the rung in use "
              "%s %s (cw=%d)",
              log_prefix_.c_str(), modulationToString(rung_trial_.commanded.mod),
              codeRateToString(rung_trial_.commanded.rate), why,
              modulationToString(rung_trial_.in_use.mod),
              codeRateToString(rung_trial_.in_use.rate), rung_trial_.in_use.cw);
    rung_trial_.fell_back = true;
    ++rung_fallbacks_;
    if (pending_total_cw_ > 0) pending_total_cw_ = rung_trial_.in_use.cw;
    // The slice again, from the frame's start (a marker timing retry may have moved it), at the
    // length of the in-use rung's frame.
    size_t want = decode_policy::isFullFrameRequirement(ctx.requirement.mode)
                      ? rung_trial_.in_use_samples
                      : ctx.frame_len;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        setDecodeProfileLocked(rung_trial_.in_use.mod, rung_trial_.in_use.rate);
        auto& ring = sync_controller_.ring_;
        const size_t available =
            ring.write_pos_ >= sync_position_
                ? ring.write_pos_ - sync_position_
                : ring.buffer_capacity_samples_ - sync_position_ + ring.write_pos_;
        want = std::min(want, available);
        ctx.frame_buffer.resize(want);
        for (size_t i = 0; i < want; ++i) {
            ctx.frame_buffer[i] = ring.buffer_[ring.wrapRingIndexLocked(sync_position_ + i)];
        }
        ctx.frame_len = want;
    }
    if (ctx.burst_marker) {
        // The marker (LTS1 negated) was consumed by the first demodulation: undo it here, as the
        // marker timing retry does.
        const size_t lts_len = static_cast<size_t>(waveform_->getSamplesPerSymbol());
        for (size_t i = 0; i < lts_len && i < ctx.frame_buffer.size(); ++i) {
            ctx.frame_buffer[i] = -ctx.frame_buffer[i];
        }
    }
    return demodulateDataFrame(ctx);
}

void StreamingDecoder::adoptCommandedRung() {
    const RungProfile commanded = rung_trial_.commanded;
    const RungProfile in_use = rung_trial_.in_use;
    rung_trial_.active = false;  // the decode profile stays at the commanded rung
    fixed_frame_codewords_ = commanded.cw;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        rung_adopted_ = commanded;
        rung_adopted_pending_ = true;
        rung_prior_settled_epoch_ = rung_prior_epoch_;
    }
    ++rung_adoptions_;
    LOG_MODEM(INFO,
              "[%s] DESC-SWITCH by CRC: a frame without its descriptor decoded at the commanded "
              "rung %s %s cw=%d (in use was %s %s cw=%d) - the sender switched; adopted",
              log_prefix_.c_str(), modulationToString(commanded.mod),
              codeRateToString(commanded.rate), commanded.cw, modulationToString(in_use.mod),
              codeRateToString(in_use.rate), in_use.cw);
    // The protocol follows as for a mode-hop descriptor (window, timers, the rung the rate
    // selector judges), before the frame itself is delivered.
    if (descriptor_mode_change_callback_) {
        descriptor_mode_change_callback_(commanded.mod, commanded.rate, commanded.cw);
    }
}

bool StreamingDecoder::resolveRungTrial(FrameDecodeAttempt& ctx) {
    if (!rung_trial_.active) return true;
    if (!rung_trial_.fell_back) {
        const bool decoded_data = ctx.result.success && v2::isDataFrame(ctx.result.frame_type);
        if (decoded_data) {
            const RungProfile& c = rung_trial_.commanded;
            const RungProfile& u = rung_trial_.in_use;
            // Whose session the frame is from: its constellation, and its rate (a lone frame
            // rides a lower rate of its session's constellation, INV-LONE-RATE-001).
            const bool commanded_session = last_decoded_data_rate_ == c.rate || c.mod != u.mod;
            const bool in_use_session = !commanded_session && last_decoded_data_rate_ == u.rate;
            if (rungTrialHoldsCfoFeedback()) {
                feedBackOfdmPilotCfo();  // the commanded grid's pilots are the frame's
            }
            if (commanded_session) {
                adoptCommandedRung();
                return !resetDuringDecode(ctx);
            }
            if (in_use_session) {
                settleRungPrior("a frame decoded at the rung in use", u.mod, u.rate);
            }
            endRungTrial();  // a lone frame's lower rate on a shared constellation proves neither
            return true;
        }
        if (ctx.result.success) {
            endRungTrial();  // a control frame: nothing about the data rung
            return true;
        }
        if (!fallBackFromRungTrial(ctx, "its CRC failed")) {
            return false;
        }
        feedBackOfdmPilotCfo();
        ctx.result = decodeFrame(ctx.soft_bits, sync_snr_, sync_cfo_);
    }
    if (ctx.result.success && v2::isDataFrame(ctx.result.frame_type)) {
        settleRungPrior("a frame decoded at the rung in use", rung_trial_.in_use.mod,
                        rung_trial_.in_use.rate);
    }
    return true;
}

// ============================================================================
// MONITOR RUNG LADDER (BUG-MONITOR-LONE-FRAME-NO-PICK; monitor only, setMonitorRungLadder)
// ============================================================================
// A station knows the rung its peer's frames ride from the connect pick (CONNECT_ACK) and from
// each burst descriptor; a monitor that missed the CONNECT_ACK, or tuned in mid-QSO, has neither
// until a descriptor arrives, and a lone frame (a message, a turn's first frame) brings none. The
// rungs it can ride are the session ladder's: the rungs a receiver may command
// (coherentRungLocallyEnabled; a 500 Hz session climbs the same set up to narrowRungCap), each at
// the codeword count its sender derives without a channel measurement
// (receiverRateCommandCandidateCWCount, the frame-duration rule). A wideband sender on a fading
// channel may shorten that frame (recommendCWCountForFading): such frames stay unrecovered here.
// Acquisition comes first: while the ladder is on, the frame-structure search tests every pilot
// grid of the ladder too (syncStructurePriorGridLocked), or a frame on a grid the receiver's own
// rung does not use is never found (500 Hz QPSK R2/3 on its 8-symbol grid, a receiver at the
// control grid: gate nb_good10_bidi_cfo7, 0 of 5 DATA frames acquired).
// Rungs that share a constellation, a pilot grid and a frame length share one demodulation; each
// decode is judged by its CRC-32C, the check a station applies to every frame (one more
// hypothesis per decode, no new kind of acceptance). Wideband decodes only the highest rate of
// each such group: decodeFrame's lone-rate retry (INV-LONE-RATE-001) walks the lower rates on that
// grid. A rung that decodes stays in use (the sender's next lone frame is most likely at it);
// descriptors and the connect pick move it as on a station.
// The cost (monitorRungGroups, today's ladder): per lone frame with LTS evidence that failed at
// the rung in use, at most 7 demodulations (+1: a ladder that finds nothing demodulates the frame
// at the rung in use again) and 7 turbo decodes wideband (plus the lone-rate retry's same-grid
// lower rates) or 10 at 500 Hz; none for a frame of a declared group.

std::vector<StreamingDecoder::MonitorRungGroup> StreamingDecoder::monitorRungGroups() const {
    std::vector<MonitorRungGroup> groups;
    if (!protocol::isOFDMMode(mode_)) return groups;
    for (int i = static_cast<int>(protocol::kRungIdxCount) - 1;
         i >= static_cast<int>(protocol::kRungIdxQpskR14); --i) {
        const protocol::CoherentPick pick = protocol::coherentRungFromIndex(static_cast<uint8_t>(i));
        if (!protocol::coherentRungLocallyEnabled(pick.mod, pick.rate)) continue;
        const int cw = v2::sanitizeFixedFrameCodewords(
            protocol::connection_policy::receiverRateCommandCandidateCWCount(pick.mod, pick.rate,
                                                                             mode_));
        const int spacing = ofdm_link_adaptation::recommendedPilotSpacing(pick.mod, pick.rate);
        auto it = std::find_if(groups.begin(), groups.end(), [&](const MonitorRungGroup& g) {
            return g.mod == pick.mod && g.spacing == spacing && g.cw == cw;
        });
        if (it == groups.end()) {
            MonitorRungGroup g;
            g.mod = pick.mod;
            g.spacing = spacing;
            g.cw = cw;
            groups.push_back(std::move(g));
            it = groups.end() - 1;
        }
        if (mode_ != protocol::WaveformMode::OFDM_CHIRP || it->rates.empty()) {
            it->rates.push_back(pick.rate);  // canonical order: highest rate first
        }
    }
    return groups;
}

bool StreamingDecoder::monitorLadderMayRun() const {
    return monitor_rung_ladder_.load(std::memory_order_relaxed) && connected_ && waveform_ &&
           protocol::isOFDMMode(mode_) && !rung_trial_.active && burst_logical_index_ < 0 &&
           !sync_controller_.have_burst_descriptor_ &&
           !control_only_receive_.load(std::memory_order_acquire);
}

size_t StreamingDecoder::monitorLadderSpanSamples() const {
    if (!monitorLadderMayRun()) return 0;
    const int carriers = waveform_->getCarrierCount();
    const int samples_per_symbol = waveform_->getSamplesPerSymbol();
    size_t span = 0;
    for (const auto& g : monitorRungGroups()) {
        span = std::max(span, static_cast<size_t>(std::max(
                                  0, ofdm_link_adaptation::minSamplesForCWCountExplicit(
                                         g.cw, g.mod, carriers, /*use_pilots=*/true, g.spacing,
                                         samples_per_symbol))));
    }
    return span;
}

bool StreamingDecoder::recoverLoneFrameAtMonitorRungs(FrameDecodeAttempt& ctx) {
    if (ctx.result.success || !ctx.is_ofdm || ctx.control_only_receive || ctx.burst_marker ||
        monitor_candidate_this_frame_ || !monitorLadderMayRun() ||
        !(waveform_->getLastLTSPairChi() >= kFrameEvidenceChi)) {
        return false;
    }
    const Modulation in_mod = current_modulation_;
    const CodeRate in_rate = code_rate_;
    const int in_cw = fixed_frame_codewords_.load();
    const int in_pending = pending_total_cw_;
    const int in_spacing = waveform_->getPilotSpacing();
    // The constellation this frame was demodulated with (the waveform demodulates a decode profile
    // it has no constellation for, a receiver's DBPSK default, as QPSK).
    const Modulation in_demod_mod = waveform_->getModulation();
    const int in_decode_cw = v2::sanitizeFixedFrameCodewords(in_pending > 0 ? in_pending : in_cw);
    const int carriers = waveform_->getCarrierCount();
    const int samples_per_symbol = waveform_->getSamplesPerSymbol();
    MonitorLadderStats spent;
    spent.frames = 1;
    bool recovered = false;
    for (const auto& g : monitorRungGroups()) {
        if (recovered || monitor_candidate_this_frame_ || resetDuringDecode(ctx)) break;
        const bool in_use_demod =
            g.mod == in_demod_mod && g.spacing == in_spacing && g.cw == in_decode_cw;
        const size_t span = static_cast<size_t>(std::max(
            0, ofdm_link_adaptation::minSamplesForCWCountExplicit(
                   g.cw, g.mod, carriers, /*use_pilots=*/true, g.spacing, samples_per_symbol)));
        std::vector<float> slice;
        std::vector<float> soft;
        if (in_use_demod) {
            soft = ctx.soft_bits;  // this frame's own demodulation at the rung in use
        } else {
            {
                std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
                auto& ring = sync_controller_.ring_;
                const size_t available =
                    ring.write_pos_ >= sync_position_
                        ? ring.write_pos_ - sync_position_
                        : ring.buffer_capacity_samples_ - sync_position_ + ring.write_pos_;
                if (available < span) continue;  // the audio ended inside this rung's frame
                slice.resize(span);
                for (size_t i = 0; i < span; ++i) {
                    slice[i] = ring.buffer_[ring.wrapRingIndexLocked(sync_position_ + i)];
                }
                setDecodeProfileLocked(g.mod, g.rates.front());
            }
            waveform_->setFrequencyOffset(ctx.decode_cfo);
            ++spent.demodulations;
            if (!processWaveformForCodewords(SampleSpan(slice.data(), slice.size()),
                                             expectedOFDMCodewordsForSamples(slice.size()))) {
                continue;
            }
            soft = waveform_->getSoftBits();
        }
        fixed_frame_codewords_ = g.cw;
        pending_total_cw_ = g.cw;
        for (CodeRate rate : g.rates) {
            if (in_use_demod && rate == in_rate && g.mod == in_mod) continue;  // decoded already
            {
                // The decode profile only: every rate of the group rides this demodulation's
                // grid (the waveform knows the rate only for its pilot grid), and reconfiguring
                // the waveform would drop this frame's measurements - among them the LTS pair
                // evidence the lone-rate retry inside decodeFrame requires.
                std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
                current_modulation_ = g.mod;
                code_rate_ = rate;
            }
            ++spent.decodes;
            DecodeResult res = decodeFrame(soft, sync_snr_, sync_cfo_);
            if (res.success) {
                LOG_MODEM(INFO,
                          "[%s] Monitor rung ladder: lone frame decoded at %s %s cw=%d (rung in "
                          "use was %s %s cw=%d); this rung stays in use",
                          log_prefix_.c_str(), modulationToString(current_modulation_),
                          codeRateToString(code_rate_), g.cw, modulationToString(in_mod),
                          codeRateToString(in_rate), in_decode_cw);
                ctx.result = std::move(res);
                ctx.soft_bits = std::move(soft);
                if (!in_use_demod) {
                    ctx.frame_buffer = std::move(slice);
                    ctx.frame_len = ctx.frame_buffer.size();
                    feedBackOfdmPilotCfo();  // this demodulation's pilots are the frame's
                }
                pending_total_cw_ = in_pending;
                recovered = true;
                break;
            }
            if (monitor_candidate_this_frame_) break;
        }
    }
    if (!recovered) {
        fixed_frame_codewords_ = in_cw;
        pending_total_cw_ = in_pending;
        if (spent.demodulations == 0) {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            current_modulation_ = in_mod;
            code_rate_ = in_rate;
        } else if (!resetDuringDecode(ctx)) {
            // Back to the rung in use, and the frame demodulated there once more (as a station's
            // rung trial falls back): the recoveries after this one, the frame's metrics and its
            // report read the waveform's measurements of THIS frame at the rung in use, not those
            // of the ladder's last rung.
            {
                std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
                setDecodeProfileLocked(in_mod, in_rate);
            }
            waveform_->setFrequencyOffset(ctx.decode_cfo);
            ++spent.demodulations;
            processWaveformForCodewords(SampleSpan(ctx.frame_buffer.data(), ctx.frame_buffer.size()),
                                        expectedOFDMCodewordsForSamples(ctx.frame_buffer.size()));
        }
    }
    spent.recovered = recovered ? 1 : 0;
    {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        monitor_ladder_stats_.frames += spent.frames;
        monitor_ladder_stats_.demodulations += spent.demodulations;
        monitor_ladder_stats_.decodes += spent.decodes;
        monitor_ladder_stats_.recovered += spent.recovered;
    }
    LOG_MODEM(DEBUG, "[%s] Monitor rung ladder: %llu demodulations, %llu decodes, %s",
              log_prefix_.c_str(), static_cast<unsigned long long>(spent.demodulations),
              static_cast<unsigned long long>(spent.decodes),
              recovered ? "recovered" : "nothing");
    return recovered;
}

} // namespace gui
} // namespace ultra
