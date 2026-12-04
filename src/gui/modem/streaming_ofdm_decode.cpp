// StreamingDecoder module

#include "ofdm/genie_tx_capture.hpp"
#include "ofdm/lts_cfo_update.hpp"
#include "streaming_decoder.hpp"
#include "handshake_mfsk.hpp"
#include "protocol/connection_policy.hpp"  // MC-DPSK data constellations
#include "protocol/descriptor_window_anchor.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "streaming_buffer_policy.hpp"
#include "streaming_control_profile.hpp"
#include "streaming_decode_policy.hpp"
#include "streaming_frame_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "fec/frame_interleaver.hpp"
#include "ultra/fec.hpp"
#include "fec/ldpc_codec.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/timing_profiler.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include "ultra/phy_diagnostics.hpp"
#include "streaming_decode_internal.hpp"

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
    // The public coherent fading meter is an LTS magnitude-CV measurement. If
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

bool failureAttributionEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("ULTRA_FAILURE_ATTRIBUTION");
        return value && value[0] != '\0' && !(value[0] == '0' && value[1] == '\0');
    }();
    return enabled;
}

bool qam16GenieTimingCfoEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("ULTRA_QAM16_GENIE_TIMING_CFO");
        return value && value[0] != '\0' && !(value[0] == '0' && value[1] == '\0');
    }();
    return enabled;
}

std::string formatU8Vector(const std::vector<uint8_t>& values) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) oss << ",";
        oss << static_cast<int>(values[i]);
    }
    oss << "]";
    return oss.str();
}

std::string formatIntVector(const std::vector<int>& values) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) oss << ",";
        oss << values[i];
    }
    oss << "]";
    return oss.str();
}

std::string formatFloatVector(const std::vector<float>& values) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) oss << ",";
        oss << values[i];
    }
    oss << "]";
    return oss.str();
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

void logFailureAttributionFrame(const char* prefix,
                                const DecodeResult& result,
                                IWaveform* waveform,
                                bool is_ofdm,
                                bool connected,
                                size_t frame_sync_abs,
                                size_t frame_len,
                                Modulation modulation,
                                CodeRate rate,
                                float sync_correlation) {
    if (!failureAttributionEnabled() || !is_ofdm || !connected) {
        return;
    }
    const int attempted_codewords = result.codewords_ok + result.codewords_failed;
    if (attempted_codewords < v2::kMinFixedFrameCodewords || result.cw_decoded.empty()) {
        return;
    }

    const char* outcome = result.success ? "PASS" : "FAIL";
    const auto cw_decoded = formatU8Vector(result.cw_decoded);
    const auto cw_iters = formatIntVector(result.cw_iterations);
    const auto cw_unsat = formatIntVector(result.cw_unsatisfied_checks);
    const auto cw_llr_mean = formatFloatVector(result.cw_llr_abs_mean);
    const auto cw_llr_min = formatFloatVector(result.cw_llr_abs_min);
    const auto cw_llr_p10 = formatFloatVector(result.cw_llr_abs_p10);
    const auto cw_llr_p50 = formatFloatVector(result.cw_llr_abs_p50);
    const auto cw_llr_p90 = formatFloatVector(result.cw_llr_abs_p90);
    const auto perturb = formatU8Vector(result.cw_used_perturbation);
    const auto harq_attempts = formatIntVector(result.cw_harq_attempts);

    if (result.success) {
        LOG_MODEM(WARN,
                  "[%s] FAIL_ATTR frame outcome=%s mod=%s rate=%s sync_abs=%zu frame_len=%zu cw_ok=%d cw_fail=%d snr=%.2f snr_src=%s cfo=%.2f corr=%.3f "
                  "cw_decoded=%s cw_iters=%s cw_unsat=%s cw_llr_mean=%s cw_llr_min=%s cw_llr_p10=%s cw_llr_p50=%s cw_llr_p90=%s perturb=%s harq_attempts=%s",
                  prefix, outcome, modulationToString(modulation), codeRateToString(rate),
                  frame_sync_abs, frame_len, result.codewords_ok, result.codewords_failed,
                  result.snr_db, snrSourceToString(result.snr_source), result.cfo_hz,
                  sync_correlation, cw_decoded.c_str(), cw_iters.c_str(),
                  cw_unsat.c_str(), cw_llr_mean.c_str(), cw_llr_min.c_str(),
                  cw_llr_p10.c_str(), cw_llr_p50.c_str(), cw_llr_p90.c_str(),
                  perturb.c_str(), harq_attempts.c_str());
    } else {
        LOG_MODEM(WARN,
                  "[%s] FAIL_ATTR frame outcome=%s mod=%s rate=%s sync_abs=%zu frame_len=%zu cw_ok=%d cw_fail=%d snr=%.2f snr_src=%s cfo=%.2f corr=%.3f "
                  "cw_decoded=%s cw_iters=%s cw_unsat=%s cw_llr_mean=%s cw_llr_min=%s cw_llr_p10=%s cw_llr_p50=%s cw_llr_p90=%s perturb=%s harq_attempts=%s",
                  prefix, outcome, modulationToString(modulation), codeRateToString(rate),
                  frame_sync_abs, frame_len, result.codewords_ok, result.codewords_failed,
                  result.snr_db, snrSourceToString(result.snr_source), result.cfo_hz,
                  sync_correlation, cw_decoded.c_str(), cw_iters.c_str(),
                  cw_unsat.c_str(), cw_llr_mean.c_str(), cw_llr_min.c_str(),
                  cw_llr_p10.c_str(), cw_llr_p50.c_str(), cw_llr_p90.c_str(),
                  perturb.c_str(), harq_attempts.c_str());
    }

    if (!result.success && waveform) {
        const auto eq_diag = waveform->getFailureAttributionDiagnosticsText();
        LOG_MODEM(WARN, "[%s] FAIL_ATTR %s", prefix, eq_diag.c_str());
    }
}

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

// Robust single-CW LDPC decode with Phase 0 decoder diversity (up to 4 retries)
// Uses standalone LDPCDecoder for setMinSumFactor (not available via ICodec interface)
// Pattern matches decodeFixedFrame() Phase 0 (frame_v2.cpp:1378-1395)
//
// max_retries: caps the retry budget (0..4). Default 4 = full diversity sweep.
//   ControlFirst (ACK decode) calls this with max_retries=2 — ACK loss is
//   recoverable via ARQ, but ACK decode CPU isn't. See profiling plan v5.
//
// call_site: routes per-call-site retry-attempt histogram. See timing_profiler.hpp.
static std::pair<bool, Bytes> robustDecodeSingleCW(
    const float* cw_data, size_t cw_size, CodeRate rate, const char* log_prefix = nullptr,
    ultra::timing::SingleCWCallSite call_site = ultra::timing::SingleCWCallSite::Default,
    int max_retries = 4, int lifting_z = 27)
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
        int lifting_z = 0;
    };
    static thread_local CachedDecoder cache;
    lifting_z = (lifting_z == 81) ? 81 : 27;
    if (!cache.decoder || cache.rate != rate || cache.lifting_z != lifting_z) {
        cache.decoder = std::make_unique<LDPCDecoder>(rate, lifting_z);
        cache.rate = rate;
        cache.lifting_z = lifting_z;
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
            case ultra::timing::SingleCWCallSite::Cw0Peek:
                hist = &dp.robust_cw_cw0_peek; break;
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

    const int max_cw = v2::sanitizeFixedFrameCodewords(fixed_frame_codewords_);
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
    waveform_->setCfoPriorCertified(cfo_tracker_.pilotSeeded());
    return waveform_->process(samples);
}

bool StreamingDecoder::mcBurstAudioStalled(size_t samples_needed) {
    const auto now = std::chrono::steady_clock::now();
    const size_t fed = sync_controller_.ring_.total_fed_;
    if (fed != mc_burst_wait_fed_) {
        mc_burst_wait_fed_ = fed;
        mc_burst_wait_start_time_ = now;
        return false;
    }
    // (In real time the feed advances every block, so this is the old wall-clock bound measured
    // across a stopped feed; a feed behind real time never trips it.)
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - mc_burst_wait_start_time_)
            .count();
    constexpr long long kRateHz = 48000;  // the decoder's fixed audio rate
    const long long needed_ms =
        (static_cast<long long>(samples_needed) * 1000 + kRateHz - 1) / kRateHz;
    return elapsed_ms > needed_ms + 1000;
}

void StreamingDecoder::decodeCurrentFrame() {
    if (!waveform_) {
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + 4800);
        }
        state_ = DecoderState::SEARCHING;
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

    const uint32_t gen_at_start = reset_generation_.load(std::memory_order_acquire);
    auto resetDuringDecode = [this, gen_at_start]() {
        return reset_generation_.load(std::memory_order_acquire) != gen_at_start;
    };
    bool is_ofdm = protocol::isOFDMMode(mode_);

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
    const bool control_only_receive =
        is_ofdm && connected_ &&
        control_only_receive_.load(std::memory_order_acquire);
    // A speculative DATA peek may have armed a fixed-CW continuation immediately
    // before the lifecycle entered DISCONNECTING.  Retire that decoder-owned
    // continuation at this decode-thread boundary so teardown always starts with
    // the normal hardened control peek.  Likewise, ignore a sign-only burst marker:
    // DATA groups are not legal during this phase.
    if (control_only_receive && pending_total_cw_ > 0) {
        LOG_MODEM(INFO,
                  "[%s] Control-only RX: discarding pending %d-CW DATA escalation",
                  log_prefix_.c_str(), pending_total_cw_);
        pending_total_cw_ = 0;
    }
    const bool burst_latched =
        !control_only_receive && waveform_ && waveform_->groupStartMarkerLatched();
    const bool burst_regime_active = burst_transport_rx_;
    const size_t pending_samples = pending_total_cw_ > 0
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(pending_total_cw_))
        : 0;
    const size_t ofdm_control_samples = (is_ofdm && connected_)
        ? getOFDMControlFrameSamplesForCurrentMode()
        : 0;
    const size_t full_frame_samples = (is_ofdm && connected_)
        ? static_cast<size_t>(waveform_->getMinSamplesForCWCount(fixed_frame_codewords_))
        : 0;
    const size_t control_frame_samples = mcDpskControlPeekSamples();
    auto requirement = decode_policy::selectDecodeSampleRequirement(
        pending_total_cw_,
        is_ofdm,
        connected_,
        burst_regime_active,
        burst_latched,
        pending_samples,
        ofdm_control_samples,
        full_frame_samples,
        control_frame_samples);
    // A 16-FSK lookahead outranks a pending codeword count: a frame that failed at the DPSK rungs
    // may first have been taken for a fixed CONNECT (pending_total_cw_ = 2), and that 2-CW span
    // would cut the 16-FSK frame the lookahead waits for short again, on every resend
    // (BUG-MFSK-LOOKAHEAD-CUT-BY-CONNECT-WAIT, TNC marathon ITU Good 10 dB: 9 resends lost).
    if (mc_mfsk_lookahead_pending_ && !is_ofdm && control_frame_samples > requirement.samples) {
        requirement.samples = control_frame_samples;
    }
    size_t frame_len = requirement.samples;

    // DIAGNOSTIC (ULTRA_EQ_TRACE=1)
    if (ultra::genie::eqTrace().enabled) {
        std::fprintf(stderr,
                     "[eqtrace] >>> decodeCurrentFrame sync_pos=%zu pending_cw=%d fixed_cw=%d "
                     "req_mode=%d req_samples=%zu ctrl_samples=%zu burst_regime=%d latched=%d\n",
                     sync_position_, pending_total_cw_, fixed_frame_codewords_.load(),
                     static_cast<int>(requirement.mode), requirement.samples,
                     control_frame_samples, burst_regime_active ? 1 : 0,
                     burst_latched ? 1 : 0);
    }

    // Copy frame samples from buffer
    std::vector<float> frame_buffer;
    size_t frame_sync_abs = 0;
    bool frame_truncated = false;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        frame_sync_abs = sync_controller_.ring_.ringPosToAbsoluteLocked(sync_position_);
        {
            const uint64_t fed = sync_controller_.ring_.total_fed_;
            const uint64_t behind = fed >= frame_sync_abs ? fed - frame_sync_abs : 0;
            current_frame_stream_pos_ = lifetime_fed_ >= behind ? lifetime_fed_ - behind : 0;
        }

        size_t available;
        if (sync_controller_.ring_.write_pos_ >= sync_position_) {
            available = sync_controller_.ring_.write_pos_ - sync_position_;
        } else {
            available = sync_controller_.ring_.buffer_capacity_samples_ - sync_position_ + sync_controller_.ring_.write_pos_;
        }

        frame_len = std::min(frame_len, available);
        frame_truncated = frame_len < requirement.samples;

        frame_buffer.resize(frame_len);
        for (size_t i = 0; i < frame_len; i++) {
            frame_buffer[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + i)];
        }
    }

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
    if (!frame_truncated && truncation_hold_sync_pos_ != 0) {
        truncation_hold_sync_pos_ = 0;
        truncation_hold_frame_len_ = 0;
    }

    if (frame_truncated && is_ofdm && connected_ && burst_regime_active &&
        (requirement.mode == decode_policy::DecodeSampleMode::ConnectedOFDMBurst ||
         requirement.mode == decode_policy::DecodeSampleMode::PendingCodewords)) {
        const bool same_episode = (truncation_hold_sync_pos_ == sync_position_ + 1);
        const bool progressing = !same_episode || frame_len > truncation_hold_frame_len_;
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
                          log_prefix_.c_str(), frame_len, requirement.samples,
                          truncated_burst_holds_);
            }
            truncation_hold_frame_len_ = frame_len;
            state_ = DecoderState::SYNC_FOUND;
            return;
        }
        LOG_MODEM(WARN,
                  "[%s] Burst group-start frame still TRUNCATED (%zu < %zu) and the "
                  "audio STOPPED arriving — proceeding with the short slice so the "
                  "group still arms and still ACKs (a silent drop would cost a full RTO)",
                  log_prefix_.c_str(), frame_len, requirement.samples);
        truncation_hold_sync_pos_ = 0;
        truncation_hold_frame_len_ = 0;
    }

    // CFO pre-correction: remove known CFO from raw samples so the entire
    // demodulation chain sees a clean, CFO-free signal.  The waveform/demodulator
    // is then told CFO=0 and only needs to handle small residuals.
    const bool timing_cfo_genie =
        qam16GenieTimingCfoEnabled() &&
        is_ofdm &&
        connected_ &&
        current_modulation_ == Modulation::QAM16;
    if (timing_cfo_genie) {
        frame_demodulator_.resetPreCorrection();
        LOG_MODEM(WARN,
                  "[%s] DIAG genie-timing-cfo: bypassing CFO pre-correction "
                  "and forcing demod CFO to 0 Hz",
                  log_prefix_.c_str());
    } else if (is_ofdm && !frame_buffer.empty()) {
        frame_demodulator_.applyCFOPreCorrection(frame_buffer, sync_cfo_, frame_sync_abs, log_prefix_.c_str());
    }

    // After pre-correction, tell waveform CFO=0 (already removed from samples).
    // For non-OFDM (MC-DPSK), no pre-correction — pass original sync_cfo_.
    const float decode_cfo = timing_cfo_genie ? 0.0f
        : ((is_ofdm && std::abs(frame_demodulator_.preCorrectionCfo()) > 0.01f) ? 0.0f : sync_cfo_);

    if (frame_buffer.empty()) {
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + 4800);
            sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + 4800);
        }
        state_ = DecoderState::SEARCHING;
        return;
    }

    // Invalid connected-OFDM LTS locks are often silence/payload autocorr peaks
    // just before the next real LTS. Advancing by a whole frame can skip the real
    // frame; advance only far enough to avoid re-locking the same false peak.
    auto advancePastFalseOFDMLock = [&]() {
        const int data_preamble = waveform_ ? waveform_->getDataPreambleSamples() : 0;
        const size_t advance = frame_policy::falseOFDMLockAdvanceSamples(
            frame_len, data_preamble);

        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + advance);
        sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + advance);
        if (sync_from_warm_timed_window_) {
            noteFrameArrivalSyncMissLocked();
            sync_from_warm_timed_window_ = false;
        }
    };

    // PING is a disconnected MC-DPSK chirp-only presence probe. Do not run this
    // RMS heuristic for connected OFDM light-preamble frames: valid data/control
    // frames must be accepted or rejected by the demodulator + CRC/FEC path.
    const bool allow_ping_detection = !connected_ && mode_ == protocol::WaveformMode::MC_DPSK;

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
    // noise-relative data-bearing test below (strong high-SNR false-syncs read ~10x the
    // floor and are rejected by the same test).
    const size_t mc_dpsk_symbol_samples =
        (allow_ping_detection && waveform_)
            ? static_cast<size_t>(std::max(1, waveform_->getSamplesPerSymbol()))
            : 512;
    const size_t ping_training_skip = 9 * mc_dpsk_symbol_samples;
    const size_t ping_check_samples = std::max(
        frame_policy::kPingRMSCheckSamples, 3 * mc_dpsk_symbol_samples);
    // pingWindowSamples() must equal this span (the readiness gate releases the frame there).
    assert(!allow_ping_detection || ping_training_skip + ping_check_samples == pingWindowSamples());
    auto evaluatePingDecision = [&](bool ldpc_attempted,
                                    bool ldpc_decode_succeeded,
                                    bool ldpc_magic_valid) {
        // #70 stage 1.5: give the classifier the receiver's idle noise floor so
        // ping_by_chirp_lock can use the level-invariant noise-relative gap test
        // (a flooded PING gap reads ≈ the noise floor at any SNR; the absolute
        // 0.16 floor fails above ~8 dB of broadband noise). BOTH sides in-band:
        // the ambient reference is the estimator's post-FIR value, and the gap
        // RMS is measured through an identical FIR here. In the raw domain the
        // out-of-band noise fraction compresses payload-vs-noise separation to
        // ~1.5x at good@10 (a real CONNECT misclassified as PING); in-band the
        // separation is sqrt(1+SNR_lin) ≈ 3.3x. Passing 0 disables the
        // noise arm inside evaluatePingFrame.
        float idle_noise_rms = 0.0f;
        float data_inband_rms = 0.0f;
        float training_inband_rms = 0.0f;
        // PROTOCOL-STATE GATE: the noise-relative
        // chirp-lock arm may only classify PING when a bare chirp is PLAUSIBLE
        // (idle / probing — bare_chirp_expected_). While CONNECTING the only
        // chirp-locked frame we expect is the CONNECT_ACK; a deep fade makes its
        // payload read at the noise floor, and PONGing it away destroys the
        // handshake the peer is retrying (a PONG'd faded CONNECT_ACK -> CONNECT
        // retries -> half-open). With the arm off the frame is a plain decode
        // failure -> retries/HARQ do their job. Applied at the single choke point
        // (idle_noise_rms=0 disables the arm in evaluatePingFrame).
        if (bare_chirp_expected_.load(std::memory_order_relaxed)) {
            // Reference preference: (1) THIS frame's inter-chirp-gap RMS —
            // burst-time, same channel-noise state and fade state as the frame
            // (S:N-holding channel sims scale idle noise differently from
            // burst noise); (2) fallback: idle min-statistics floor.
            // A noise estimate can only read falsely LOW (S:N-tracking noise "breathes": the
            // inter-chirp gap can read up to 6 dB under the steady floor), so with both available the
            // reference is the larger, as for the physical SNR at sync. No absolute RMS arm: it
            // would read the level, not the noise (BUG-RX-ABSOLUTE-LEVEL).
            {
                const auto ns = idle_noise_snr_estimator_.snapshot();
                const float floor_rms = ns.valid ? ns.floor_noise_rms : 0.0f;
                if (sync_noise_ref_rms_ > frame_policy::kMinIdleNoiseRMSForPingGap) {
                    idle_noise_rms = std::max(sync_noise_ref_rms_, floor_rms);
                } else {
                    idle_noise_rms = floor_rms;
                }
            }
            if (idle_noise_rms > 0.0f && !frame_buffer.empty()) {
                // Same design as IdleNoiseSNREstimator's reference filter.
                // ONE filter pass over [0, check_end): the training span
                // [0, training_skip) feeds the PHYSICAL channel-SNR estimate
                // (power ratio vs the burst-time noise ref — no phase model,
                // so unlike the coherence-weighted mcdpsk_in_band estimator it
                // reads the CHANNEL, not the demod's usable margin), and the
                // filter is fully settled by the gap window it doubles as
                // priming for.
                FIRFilter gap_filter = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
                const size_t check_start =
                    std::min(ping_training_skip, frame_buffer.size());
                const size_t check_len =
                    std::min(frame_buffer.size() - check_start, ping_check_samples);
                // The same pass measures the training's in-band level: the yardstick
                // for whether a noise-level gap can prove "no payload"
                // (kPingGapInformativeMarginDb, BUG-PONG-JAMS-WEAK-CONNECT). The first
                // 101 outputs are the filter's own start-up transient.
                constexpr size_t kGapFilterSettle = 101;
                double train_sum_sq = 0.0;
                size_t train_count = 0;
                for (size_t i = 0; i < check_start; ++i) {
                    const float y = gap_filter.process(frame_buffer[i]);
                    if (i >= kGapFilterSettle) {
                        train_sum_sq += static_cast<double>(y) * static_cast<double>(y);
                        ++train_count;
                    }
                }
                if (train_count > 0) {
                    training_inband_rms = static_cast<float>(
                        std::sqrt(train_sum_sq / static_cast<double>(train_count)));
                }
                if (check_len > 0) {
                    double sum_sq = 0.0;
                    for (size_t i = check_start; i < check_start + check_len; ++i) {
                        const float y = gap_filter.process(frame_buffer[i]);
                        sum_sq += static_cast<double>(y) * static_cast<double>(y);
                    }
                    data_inband_rms = static_cast<float>(
                        std::sqrt(sum_sq / static_cast<double>(check_len)));
                }
            }
        }
        return frame_policy::evaluatePingFrame(
            frame_buffer.data(), frame_buffer.size(), ping_training_skip,
            ping_check_samples, sync_correlation_, sync_chirp_cfo_hz_,
            ldpc_decode_succeeded, ldpc_magic_valid, ldpc_attempted,
            idle_noise_rms, data_inband_rms, training_inband_rms, cfoAcquisitionRangeHz());
    };
    auto emitPingFrame = [&](const frame_policy::PingFrameDecision& ping_decision,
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
        ping.ping_ldpc_attempted = ldpc_attempted;
        ping.ping_ldpc_decode_succeeded = ping_decision.ldpc_decode_succeeded;
        ping.ping_ldpc_magic_valid = ping_decision.ldpc_magic_valid;

        {
            std::lock_guard<std::mutex> qlock(queue_mutex_);
            frame_queue_.push(ping);
        }

        if (frame_callback_) {
            frame_callback_(ping);
            if (resetDuringDecode()) {
                return true;
            }
        }
        if (ping_callback_) {
            ping_callback_(sync_snr_, sync_cfo_);
            if (resetDuringDecode()) {
                return true;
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
            const size_t park_abs = std::min(frame_sync_abs + min_frame, live_abs);
            sync_controller_.ring_.correlation_pos_ =
                sync_controller_.ring_.absoluteToRingLocked(park_abs);
            sync_controller_.ring_.setSearchFloorLocked(park_abs);
            last_decoded_sync_pos_ = sync_position_;
        }

        state_ = DecoderState::SEARCHING;
        return true;
    };
    auto tryEmitPingByChirpLock = [&](const char* reason, bool ldpc_attempted) {
        const auto ping_decision = evaluatePingDecision(ldpc_attempted, false, false);

        LOG_MODEM(INFO, "[%s] PING check PATH2: ratio=%.3f, "
                  "chirp_corr=%.3f (floor=%.2f), gap_error=%.1f chirp_cfo=%.2f Hz (max=%.0f Hz), "
                  "valid_frame=0, reason=%s, inband_rms=%.4f noise_rms=%.4f train_inband_rms=%.4f "
                  "gap_is_noise=%d informative=%d, path1=%d, path2=%d",
                  log_prefix_.c_str(), ping_decision.ratio,
                  ping_decision.chirp_corr, frame_policy::kPingCorrFloor,
                  sync_gap_error_samples_, ping_decision.chirp_cfo_hz,
                  cfoAcquisitionRangeHz(),
                  reason,
                  ping_decision.data_inband_rms, ping_decision.idle_noise_rms,
                  ping_decision.training_inband_rms,
                  ping_decision.gap_is_noise ? 1 : 0,
                  ping_decision.gap_test_informative ? 1 : 0,
                  ping_decision.ping_by_silence ? 1 : 0,
                  ping_decision.ping_by_chirp_lock ? 1 : 0);

        if (ping_decision.ping_by_chirp_lock) {
            emitPingFrame(ping_decision, ldpc_attempted);
            return true;
        }
        return false;
    };

    if (allow_ping_detection) {
        // PATH 1: clean-cable/AWGN silence after training. LDPC inputs are set
        // true here only to keep the PATH 2 fallback disabled until LDPC has
        // actually been attempted below.
        const auto ping_decision = evaluatePingDecision(false, true, true);

        LOG_MODEM(INFO, "[%s] PING check: RMS=%.4f, train_RMS=%.4f, "
                  "ratio=%.3f in-band=%.3f (threshold=%.1f), chirp_corr=%.3f, "
                  "gap_error=%.1f, path1=%d, skip=%zu, sync_pos=%zu",
                  log_prefix_.c_str(), ping_decision.data_rms,
                  ping_decision.training_rms, ping_decision.ratio, ping_decision.inband_ratio,
                  frame_policy::kPingMaxDataToTrainingRMSRatio,
                  ping_decision.chirp_corr, sync_gap_error_samples_,
                  ping_decision.ping_by_silence ? 1 : 0,
                  ping_training_skip, sync_position_);

        if (ping_decision.ping_by_silence) {
            emitPingFrame(ping_decision, false);
            return;
        }
        // The noise-relative verdict on the same window, without waiting a codeword for it: the gap
        // reads as this receiver's own noise, and either no CONNECT can be on the air yet (this
        // receiver has neither PONGed nor keyed a PING of its own - in a call collision the peer may
        // answer our PING with a CONNECT) or a payload would have stood out above it. Until 2026-12-04 this verdict was
        // reached only after the CW0 slice arrived and failed to decode: below the silence ratio's
        // reach (training under ~5 dB in its band, AWGN <= ~10 dB) every PING and PONG waited one
        // handshake codeword more - 3.4 s per side on 500 Hz, 1.6 s on wideband
        // (BUG-PING-NOISE-VERDICT-AFTER-CW0).
        {
            const auto noise_gap = evaluatePingDecision(false, false, false);
            const bool connect_may_be_on_air =
                connect_frame_plausible_.load(std::memory_order_relaxed) ||
                own_ping_keyed_.load(std::memory_order_relaxed);
            if (frame_policy::pingVerdictBeforeDecodeAllowed(noise_gap, connect_may_be_on_air) &&
                frame_policy::chirpSignatureReal(noise_gap.chirp_corr, noise_gap.chirp_cfo_hz,
                                                 cfoAcquisitionRangeHz())) {
                LOG_MODEM(INFO, "[%s] PING by noise gap at the window (inband_rms=%.4f "
                          "noise_rms=%.4f train_inband_rms=%.4f informative=%d)",
                          log_prefix_.c_str(), noise_gap.data_inband_rms,
                          noise_gap.idle_noise_rms, noise_gap.training_inband_rms,
                          noise_gap.gap_test_informative ? 1 : 0);
                if (!frame_truncated) ping_window_checked_sync_pos_ = 0;
                emitPingFrame(noise_gap, false);
                return;
            }
        }
        // EARLY PING VERDICT: this slice is only the PING window. Not a silent PING, so hold
        // the frame (sync_position_ untouched) for the full control requirement; the CW0 /
        // fixed-CONNECT decode and PATH2 then run exactly as before on the full slice.
        if (frame_truncated && pending_total_cw_ == 0 &&
            ping_window_checked_sync_pos_ != sync_position_ + 1) {
            ping_window_checked_sync_pos_ = sync_position_ + 1;
            state_ = DecoderState::SYNC_FOUND;
            return;
        }
        // Full slice: the episode is over. Clear the ring-position key so a later sync at the
        // same ring index (after a wrap) gets its own early check.
        if (!frame_truncated) ping_window_checked_sync_pos_ = 0;
    }

    // Connected OFDM control-first hypothesis:
    // Try the control profile before using the data profile. OFDM is coherent-only,
    // so control always rides coherent QPSK R1/4 (same receiver family as the data).
    const bool first_pass_ofdm_peek = frame_policy::shouldRunControlFirstOFDMPeek(
        pending_total_cw_, is_ofdm, connected_, frame_len,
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

        if (switched_profile) {
            LOG_MODEM(DEBUG, "[%s] OFDM control-first profile: %s %s (data=%s %s)",
                      log_prefix_.c_str(),
                      modulationToString(control_profile.modulation),
                      codeRateToString(control_profile.rate),
                      modulationToString(saved_mod), codeRateToString(saved_rate));
            waveform_->configure(control_profile.modulation, control_profile.rate);
        }

        waveform_->setFrequencyOffset(decode_cfo);
        ultra::genie::eqTrace().site = "ctrl-first-peek";
        bool control_ok = processWaveformForCodewords(
            SampleSpan(frame_buffer.data(), frame_buffer.size()), 1);
        if (control_ok) {
            float lts_signal_power = 1.0f;
            float lts_channel_mag = 1.0f;
            if (hasInvalidOFDMTraining(waveform_.get(), is_ofdm, connected_,
                                       lts_signal_power, lts_channel_mag)) {
                LOG_MODEM(INFO, "[%s] False control chirp lock rejected: "
                          "lts_signal=%.6f, |H|_avg=%.4f — re-searching",
                          log_prefix_.c_str(), lts_signal_power, lts_channel_mag);
                if (switched_profile) {
                    waveform_->configure(saved_mod, saved_rate);
                }
                advancePastFalseOFDMLock();
                state_ = DecoderState::SEARCHING;
                return;
            }

            captureConstellationSnapshot();
            auto control_soft_bits = waveform_->getSoftBits();
            if (control_soft_bits.size() >= CONTROL_LDPC_BLOCK) {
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
                const bool prescreen_applies = !(connected_ && is_ofdm);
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
                    // Reduced retry budget (2 instead of 4) for ACK decode path:
                    // ACK loss is recoverable via ARQ, but the 4-retry sweep was
                    // costing ~22ms × 2 extra attempts × hundreds of ACKs per
                    // transfer. Profiling plan v5 + ChatGPT 5.5 review.
                    control_decode = robustDecodeSingleCW(
                        control_soft_bits.data(), CONTROL_LDPC_BLOCK,
                        CodeRate::R1_4, log_prefix_.c_str(),
                        ultra::timing::SingleCWCallSite::ControlFirst,
                        /*max_retries=*/2);
                    ultra::timing::globalDecoderProfile()
                        .llr_dist_control_first.record(llr_avg, control_decode.first);
                }
                auto [ok_r14, data_r14] = control_decode;
                size_t bpc_r14 = v2::getBytesPerCodeword(CodeRate::R1_4);
                // INV-DESC-KNOWN-001: a group's descriptor that the plain decode lost gets a
                // second decode with its protocol-fixed bits pinned (~2 dB on a fading channel).
                // Connected OFDM only: descriptors exist nowhere else.
                const bool plain_control_frame =
                    ok_r14 && data_r14.size() >= 4 && data_r14[0] == 0x55 && data_r14[1] == 0x4C;
                if (!plain_control_frame && connected_ && is_ofdm &&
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
                        // demodulation, not the CFO to a certificate's precision. With the
                        // per-symbol pilot CFO tracker off, the frame's CFO is its prior plus any
                        // LTS correction, and CPE correction lets one R1/4 codeword decode ~2 Hz
                        // off. What the frame does measure is its common-phase slope
                        // (cpe_cfo.hpp): significant, it corrects the value; and the value is
                        // certified only when that measurement is fine enough for a certificate
                        // (K_LTS <= 0.1, cpe_cfo::certifies). A coarser frame keeps the value
                        // tracked, uncertified, so the LTS stage still corrects it.
                        const auto control_measured = waveform_->getFrameCfoMeasurement();
                        const bool control_cpe_significant = cpe_cfo::significant(
                            control_measured.cpe,
                            lts_cfo::significanceThreshold(control_measured.cpe.symbols - 1));
                        const float control_residual_cfo =
                            waveform_->estimatedCFO() +
                            (control_cpe_significant
                                 ? static_cast<float>(control_measured.cpe.cfo_hz) : 0.0f);
                        const float control_current_cfo = cfo_tracker_.tracked();
                        const auto control_cfo_update = cfo_tracker_.ingestPilotResidual(
                            frame_demodulator_.preCorrectionCfo(), control_residual_cfo,
                            control_current_cfo, /*clamp_drift=*/false);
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
                                  "(pre_corr=%.2f residual=%.2f, CPE %+.2f +- %.2f Hz over %d "
                                  "symbols%s, LTS sigma %.2f Hz)",
                                  log_prefix_.c_str(),
                                  control_certifies ? "certified" : "kept uncertified",
                                  sync_cfo_, frame_demodulator_.preCorrectionCfo(),
                                  control_residual_cfo, control_measured.cpe.cfo_hz,
                                  control_measured.cpe.sigma_hz, control_measured.cpe.symbols,
                                  control_cpe_significant ? " applied" : "",
                                  control_measured.lts_sigma_hz);
                        // Self-describing burst (design §14.17): a BURST_HEADER
                        // descriptor configures THIS receiver's group decode from
                        // the SENDER's declaration (group size, CW/frame, interleave
                        // flags), then is consumed internally — not surfaced as a
                        // user frame. This is the fix for the cross-station 0/8: the
                        // receiver stops guessing the structure from local config.
                        if (hdr.type == v2::FrameType::BURST_HEADER) {
                            // DESC-SWITCH Phase 1 (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §5.1 step 4):
                            // a descriptor whose mod/rate differs from the current data
                            // mode is a MODE-HOP announcement. Captured here, consumed
                            // below at (a) the warm-handoff decision (demote: the pilot/
                            // carrier geometry changed, stale |H| would be garbage — expect
                            // the full anchor the sender is guaranteed to have sent) and
                            // (b) the decoder→protocol notification, fired after all
                            // decoder-local locks are released.
                            bool descriptor_mode_hop = false;
                            bool descriptor_current_group_full_anchor = false;
                            protocol::descriptor_window_anchor::Anchor descriptor_window_anchor;
                            Modulation descriptor_hop_mod = current_modulation_;
                            CodeRate descriptor_hop_rate = code_rate_;
                            int descriptor_hop_cw = 0;
                            if (auto cf = v2::ControlFrame::deserialize(data_r14)) {
                                const auto bi = cf->getBurstHeaderInfo();
                                descriptor_current_group_full_anchor =
                                    bi.current_group_full_anchor;
                                if (bi.group_size >= 2) {
                                    setBurstGroupSizeFromDescriptor(bi.group_size);
                                }
                                if (bi.cw_per_frame >= 1) {
                                    setFixedFrameCodewords(bi.cw_per_frame);
                                }
                                setCarrierLdpcInterleaver(bi.carrier_ldpc);
                                // §14.36 Phase 5c: the descriptor's declared rate is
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
                                    // DESC-SWITCH: same differ-condition = the hop.
                                    descriptor_mode_hop = true;
                                    descriptor_hop_mod = bi.modulation;
                                    descriptor_hop_rate = bi.code_rate;
                                    descriptor_hop_cw =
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
                                // Backstop-NACK window: HEADNULL
                                // drops count PER descriptor-declared group.
                                headnull_resync_drop_count_ = 0;
                                // Anchor-skip: stash the sender's announcement of the NEXT
                                // group's anchor type so noteGroupDelivered arms the right search
                                // (full-search chirp groups, light-search announced-skip groups).
                                sync_controller_.setNextGroupLightAnchor(bi.next_light_anchor);
                                // The descriptor's header seq carries the sender's
                                // window anchor (INV-DESC-WINDOW-001): its move epoch
                                // and tx base, handed to the protocol below. The group
                                // number the logs and the GUI show is that base (it
                                // advances with delivery); a descriptor without an
                                // anchor keeps the old field as it was.
                                descriptor_window_anchor =
                                    protocol::descriptor_window_anchor::unpack(hdr.seq);
                                last_burst_group_seq_ =
                                    descriptor_window_anchor.present
                                        ? static_cast<uint16_t>(
                                              descriptor_window_anchor.base_low & 0x3Fu)
                                        : hdr.seq;
                                ++descriptors_consumed_;
                                LOG_MODEM(INFO,
                                    "[%s] Burst descriptor RX: group=%u cw/frame=%u cldpc=%d current_anchor=%s",
                                    log_prefix_.c_str(), bi.group_size, bi.cw_per_frame,
                                    bi.carrier_ldpc ? 1 : 0,
                                    bi.current_group_full_anchor ? "FULL" : "LIGHT");
                            }
                            {
                                std::lock_guard<std::mutex> slock(stats_mutex_);
                                stats_.frames_decoded++;
                            }
                            noteFrameArrivalSuccess(frame_sync_abs, frame_sync_abs + frame_len);
                            if (resetDuringDecode()) {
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
                            if (switched_profile) {
                                waveform_->configure(saved_mod, saved_rate);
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
                            // §16.8 step 1: BURST_HEADER-consume snapshot (instrumentation).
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
                                static_cast<unsigned long long>(frame_sync_abs),
                                frame_len);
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
                                    descriptor_current_group_full_anchor,
                                    descriptor_mode_hop);
                            {
                                std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
                                if (warm_handoff_eligible) {
                                    // KEEP warm state. Just advance the search
                                    // window past the BURST_HEADER so the data
                                    // group is picked up next.
                                    sync_controller_.expect_full_ofdm_anchor_ = false;
                                    sync_controller_.clearRejectStreak();
                                    sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
                                        sync_position_ + frame_len);
                                    sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
                                    sync_controller_.protectFromLoadShedUntilLocked(
                                        frame_sync_abs + frame_len + descriptor_group_anchor_span);
                                    last_decoded_sync_pos_ = sync_position_;
                                } else {
                                    sync_from_warm_timed_window_ = false;
                                    resetFrameArrivalTrackingLocked();
                                    sync_controller_.expect_full_ofdm_anchor_ = true;
                                    sync_controller_.announced_chirp_anchor_ =
                                        descriptor_current_group_full_anchor;
                                    sync_controller_.clearRejectStreak();
                                    sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(
                                        sync_position_ + frame_len);
                                    sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
                                    sync_controller_.protectFromLoadShedUntilLocked(
                                        frame_sync_abs + frame_len + descriptor_group_anchor_span);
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
                            } else if (descriptor_current_group_full_anchor) {
                                LOG_MODEM(INFO,
                                    "[%s] BURST_HEADER announces full chirp+LTS for "
                                    "current DATA group; arming full-anchor search",
                                    log_prefix_.c_str());
                            }
                            // §16.8 step 1: post-reset snapshot. What did we throw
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
                            // DESC-SWITCH §5.1 step 4b (knob-gated): a mode-hop descriptor
                            // drives the PROTOCOL layer too (RX applyDataMode: window/
                            // timers/chunk capacity follow the announced mode). Fired here
                            // — after every decoder-local lock scope above has closed —
                            // into the same decoder-thread → ProtocolEngine-mutex path
                            // burst_group_callback_ uses (§6 row 11: no new concurrency
                            // class; the demod config itself applies at the top of the
                            // next processBuffer via the pending_descriptor_* channel).
                            // The sender's window anchor first: the era this group's
                            // frames belong to is fixed before any of them is processed.
                            if (descriptor_window_anchor.present &&
                                burst_window_anchor_callback_) {
                                burst_window_anchor_callback_(descriptor_window_anchor.epoch,
                                                              descriptor_window_anchor.base_low);
                            }
                            if (descriptor_mode_hop && descriptor_mode_change_callback_) {
                                descriptor_mode_change_callback_(
                                    descriptor_hop_mod, descriptor_hop_rate,
                                    descriptor_hop_cw);
                            }
                            state_ = DecoderState::SEARCHING;
                            return;  // consumed; the data group follows next
                        }
                        DecodeResult control_result;
                        control_result.success = true;
                        control_result.frame_data = data_r14;
                        control_result.frame_type = hdr.type;
                        control_result.snr_db = sync_snr_;
                        control_result.cfo_hz = sync_cfo_;
                        control_result.codewords_ok = 1;
                        control_result.codewords_failed = 0;
                        populateDecodeMetrics(control_result, is_ofdm,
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
                        if (resetDuringDecode()) {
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
                            noteFadingIndex(waveform_->getFadingIndex());
                        }

                        if (switched_profile) {
                            waveform_->configure(saved_mod, saved_rate);
                        }

                        const bool file_cancel_control =
                            hdr.type == v2::FrameType::FILE_CANCEL;
                        if (!file_cancel_control) {
                            noteFrameArrivalSuccess(frame_sync_abs, frame_sync_abs + frame_len);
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
                            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + frame_len);
                            sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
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
                        return;
                    }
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
        if (control_only_receive) {
            LOG_MODEM(INFO,
                      "[%s] Control-only RX: invalid control candidate rejected; "
                      "DATA fallback suppressed",
                      log_prefix_.c_str());
            pending_total_cw_ = 0;
            advancePastFalseOFDMLock();
            state_ = DecoderState::SEARCHING;
            return;
        }

        // The control-first peek ran and found no valid control frame. INSIDE an
        // active burst group ALL data is decoded at the descriptor-declared size
        // (pending_total_cw_, set on BURST_HEADER), so it never reaches this
        // control-sized peek — a control-sized frame here that is not a valid
        // control frame is noise / a false sync, not a data frame to
        // speculatively decode. Re-search instead of the legacy fall-through to
        // a multi-CW data decode (whose control-profile probe + double-demod
        // poisoned the *burst's shared* coherent channel estimate — §14.24/§14.25).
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
            // LATE-JOIN recovery (docs/DESC_ARMED_ACCUMULATION_DESIGN_2026_07_05.md): instead of
            // dropping this clean group-member, arm accumulation AT it using the
            // latched descriptor geometry; finalize tail-anchors with head
            // erasures. Falls through to the legacy drop when the member's full
            // data frame is not yet in the ring (the next member retries).
            if (lateJoinBurstAccumulation(frame_sync_abs)) {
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
                sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + frame_len);
                sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
            }
            state_ = DecoderState::SEARCHING;
            return;
        }
    }

    // Data frame - process audio to get soft bits
    waveform_->setFrequencyOffset(decode_cfo);

    auto decode_start = std::chrono::steady_clock::now();
    last_handshake_signature_z_ = 0.0;  // set by this frame's M-FSK handshake attempt, if any
    const int expected_codewords = expectedOFDMCodewordsForSamples(frame_buffer.size());
    ultra::genie::eqTrace().site = "data-main";
    bool ok = processWaveformForCodewords(
        SampleSpan(frame_buffer.data(), frame_buffer.size()), expected_codewords);

    if (!ok) {
        LOG_MODEM(DEBUG, "[%s] process() failed", log_prefix_.c_str());
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + frame_len);
            sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
        }
        state_ = DecoderState::SEARCHING;
        return;
    }

    // If the LTS detector locked early on a marked burst group, the first
    // physical block is the one most likely to poison the deinterleaver. Retry
    // that block from the timing-slope-corrected origin before collecting LLRs.
    // The negated-LTS marker signals a burst GROUP-START, which the encoder emits for
    // every group. Group accumulation triggers on the marker inside the burst-transport
    // regime (never a stray non-file frame); each physical frame is one logical frame,
    // so per-frame survival is meaningful.
    bool burst_marker = connected_ && is_ofdm
                        && protocol::isOFDMMode(mode_)
                        && waveform_->groupStartMarkerLatched()
                        && burst_transport_rx_;
    if (ultra::phyDiagnosticsEnabled() && connected_ && is_ofdm
        && mode_ == protocol::WaveformMode::OFDM_CHIRP) {
        std::ostringstream oss;
        oss << "burst_rx_check was_bi=" << (waveform_->groupStartMarkerLatched() ? 1 : 0)
            << " marker=" << (burst_marker ? 1 : 0);
        ultra::phyDiagLine(oss.str());
    }
    if (burst_marker) {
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
                    ? frame_sync_abs + static_cast<size_t>(sample_correction)
                    : (frame_sync_abs > static_cast<size_t>(-sample_correction)
                           ? frame_sync_abs - static_cast<size_t>(-sample_correction)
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
                have_corrected_frame = corrected_available >= frame_len;
                if (have_corrected_frame) {
                    frame_buffer.assign(frame_len, 0.0f);
                    for (size_t i = 0; i < frame_len; i++) {
                        frame_buffer[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(corrected_sync_pos + i)];
                    }
                }
            }

            if (have_corrected_frame) {
                frame_demodulator_.applyCFOPreCorrection(frame_buffer, sync_cfo_, corrected_sync_abs, log_prefix_.c_str());

                // The marker flag was consumed by the first process() call.
                // Normalize the first LTS symbol manually for this retry so
                // channel estimation sees two same-polarity training symbols.
                const size_t lts_sym_len = static_cast<size_t>(waveform_->getSamplesPerSymbol());
                for (size_t i = 0; i < lts_sym_len && i < frame_buffer.size(); ++i) {
                    frame_buffer[i] = -frame_buffer[i];
                }

                waveform_->setAbsoluteTrainingPosition(corrected_sync_abs);
                waveform_->setFrequencyOffset(decode_cfo);
                ultra::genie::eqTrace().site = "marker-retry";
                bool retry_ok = processWaveformForCodewords(
                    SampleSpan(frame_buffer.data(), frame_buffer.size()), expected_codewords);
                if (retry_ok) {
                    sync_position_ = corrected_sync_pos;
                    frame_sync_abs = corrected_sync_abs;
                    LOG_MODEM(WARN, "[%s] Burst marker frame timing retry: %.1f samples, sync_pos=%zu",
                              log_prefix_.c_str(), burst_timing_offset, sync_position_);
                } else {
                    LOG_MODEM(WARN, "[%s] Burst marker frame timing retry failed: %.1f samples",
                              log_prefix_.c_str(), burst_timing_offset);
                }
            } else {
                LOG_MODEM(INFO, "[%s] Burst marker frame timing retry deferred: %.1f samples, need %zu",
                          log_prefix_.c_str(), burst_timing_offset, frame_len);
            }
        }
    }

    float lts_signal_power = 1.0f;
    float lts_channel_mag = 1.0f;
    if (hasInvalidOFDMTraining(waveform_.get(), is_ofdm, connected_,
                               lts_signal_power, lts_channel_mag)) {
        LOG_MODEM(INFO, "[%s] False chirp lock rejected: "
                  "lts_signal=%.6f, |H|_avg=%.4f — re-searching",
                  log_prefix_.c_str(), lts_signal_power, lts_channel_mag);
        advancePastFalseOFDMLock();
        state_ = DecoderState::SEARCHING;
        return;
    }

    captureConstellationSnapshot();

    auto soft_bits = waveform_->getSoftBits();
    // MC-DPSK rate change: the sender changes constellation between bursts (on the receiver's
    // command, or by itself after a timeout) and a lost command leaves either one on the air. A
    // first frame whose first codeword fails here is re-demodulated at the other constellation
    // BEFORE the false-lock and PING verdicts: a DBPSK frame read as DQPSK has near-zero soft
    // bits and would be thrown away as a false lock.
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: set when this burst's first frame is a lost compact
    // DATA frame (a frame's energy, no decode at any rung); the burst then continues at its fixed
    // positions once the v2 path below has also failed (a 16-FSK control frame decodes there).
    bool mc_lost_compact_first_frame = false;
        const bool mc_staged_slice = !is_ofdm && connected_ &&
        mode_ == protocol::WaveformMode::MC_DPSK && !soft_bits.empty() &&
        requirement.mode == decode_policy::DecodeSampleMode::ControlPeek &&
        frame_len < mcDpskFullFirstFrameSamples();
    if (mc_staged_slice) {
        // BUG-MCDPSK-CONTROL-WAITS-DATA-SPAN / BUG-MCDPSK-FIRST-FRAME-LOOKAHEAD-LATENCY: a slice
        // shorter than the longest frame the peer may send. A frame header goes on to the v2 path
        // (a control frame); a compact data frame that decodes is delivered; anything else waits
        // for the next stage and is decoded there as before.
        if (mcDpskCw0IsFrameHeader(soft_bits, code_rate_)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK control frame decoded from its own span (%zu samples)",
                      log_prefix_.c_str(), frame_len);
        } else {
            if (auto compact = decodeMcDpskCompactFirstFrame(frame_buffer, decode_cfo, soft_bits)) {
                LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame decoded from a %zu-sample span",
                          log_prefix_.c_str(), frame_len);
                mc_first_frame_failures_in_row_ = 0;
                const int rung = protocol::connection_policy::mcDpskRungIndexFor(
                    waveform_->getModulation());
                if (mc_dpsk_margin_callback_ && rung >= 0 &&
                    rung + 1 < protocol::connection_policy::kMcDpskRungCount) {
                    mc_dpsk_margin_callback_(mcDpskUpperRungMarginTest(frame_buffer, decode_cfo));
                }
                deliverMcDpskCompactFirstFrame(std::move(*compact), frame_sync_abs, gen_at_start);
                return;
            }
            mc_stage_index_ = mcDpskStageIndex() + 1;
            mc_stage_sync_pos_ = sync_position_ + 1;
            state_ = DecoderState::SYNC_FOUND;
            return;
        }
    } else if (!is_ofdm && connected_ && mode_ == protocol::WaveformMode::MC_DPSK &&
        !soft_bits.empty()) {
        // Compact DATA frame first (one turbo codeword, fixed length); anything else — a control
        // frame, a PING, a lost frame — goes on to the v2 path with the constellation retry.
        if (mcDpskCompactActive()) {
            if (auto compact = decodeMcDpskCompactFirstFrame(frame_buffer, decode_cfo, soft_bits)) {
                mc_mfsk_lookahead_pending_ = false;
                mc_first_frame_failures_in_row_ = 0;
                // Evidence for the receiver's up-step, before the frame (and the burst's ACK) is
                // delivered: only at a rung with one above it.
                const int rung = protocol::connection_policy::mcDpskRungIndexFor(
                    waveform_->getModulation());
                if (mc_dpsk_margin_callback_ && rung >= 0 &&
                    rung + 1 < protocol::connection_policy::kMcDpskRungCount) {
                    mc_dpsk_margin_callback_(mcDpskUpperRungMarginTest(frame_buffer, decode_cfo));
                }
                deliverMcDpskCompactFirstFrame(std::move(*compact), frame_sync_abs, gen_at_start);
                return;
            }
        }
        // The frame failed at every DPSK rung in a DPSK-sized window. If the session can drop to
        // 16-FSK below the configured rung and the data section carries energy, wait for a 16-FSK
        // frame's span and try again (the compact first-frame decode iterates every rung).
        if (!mc_mfsk_lookahead_pending_ && mcDpskCompactActive() &&
            mcDpskMfskLookaheadWanted(frame_buffer)) {
            mc_mfsk_lookahead_pending_ = true;
            state_ = DecoderState::SYNC_FOUND;
            LOG_MODEM(INFO, "[%s] MC-DPSK first frame failed at the DPSK rungs with data energy: "
                      "waiting for a 16-FSK frame's span", log_prefix_.c_str());
            return;
        }
        mc_mfsk_lookahead_pending_ = false;
        const bool lost_data_frame =
            retryMcDpskFirstFrameConstellation(frame_buffer, decode_cfo, soft_bits, frame_sync_abs);
        if (mcDpskCompactActive() && !mcDpskCw0IsFrameHeader(soft_bits, code_rate_)) {
            ++mc_first_frame_failures_in_row_;
            mc_lost_compact_first_frame = lost_data_frame;
        }
    }
    if (soft_bits.empty()) {
        LOG_MODEM(DEBUG, "[%s] getSoftBits() returned empty", log_prefix_.c_str());
        {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + frame_len);
            sync_controller_.ring_.setSearchFloorLocked(frame_sync_abs + frame_len);
        }
        state_ = DecoderState::SEARCHING;
        return;
    }

    // Reject false chirp locks before paying for full LDPC decode. Low average
    // confidence is a reliable false-lock signature. A near-zero population is
    // only decisive when it dominates the CW; valid short/tail DATA frames can
    // show a modest near-zero tail after a strong LTS and still decode cleanly.
    {
        const auto llr_quality = signal_policy::evaluatePreSyncLLR(
            soft_bits.data(), soft_bits.size(), v2::LDPC_CODEWORD_BITS);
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
            if (!is_ofdm && allow_ping_detection) {
                const auto reject_ping = evaluatePingDecision(false, false, false);
                data_bearing_mcdpsk = !reject_ping.ping_by_silence;
                // When the data region only LOOKS data-bearing because low-SNR
                // noise floods a bare PING's silent gap, a solid chirp signature is the
                // trustworthy discriminator (it carries the chirp's processing gain).
                // Emit the PING on chirp-lock alone instead of waiting for a CONNECT.
                // HIGH-SNR-SAFE GATE: the data/train RATIO cannot separate a flooded
                // PING from a strong false-sync-on-data (BOTH read ratio ~1.0), and an
                // absolute data-region level breaks on real radios (RX level varies).
                // The NOISE-RELATIVE gap test does: a bare PING's gap IS the ambient
                // noise (gap_rms/noise_rms ≈ 1) at EVERY level and SNR; a real CONNECT's
                // 4-CW data rides ≥ ~3x above the floor even at 10 dB, and a high-SNR
                // spurious lock reads ~10x — both rejected by the same test.
                // Level-invariant and high-SNR-safe by construction.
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
                              "(ratio=%.2f corr=%.2f chirp_cfo=%.2f Hz inband_rms=%.4f "
                              "noise_rms=%.4f) — gap is NOISE, not data",
                              log_prefix_.c_str(), reject_ping.ratio,
                              reject_ping.chirp_corr, reject_ping.chirp_cfo_hz,
                              reject_ping.data_inband_rms,
                              reject_ping.idle_noise_rms);
                    emitPingFrame(reject_ping, false);
                    return;
                }
                if (data_bearing_mcdpsk) {
                    LOG_MODEM(INFO, "[%s] MC-DPSK weak 1-CW LLRs but data-bearing "
                              "(ratio=%.2f >= silence, gap_is_noise=%d informative=%d "
                              "train_inband_rms=%.4f noise_rms=%.4f) — not a PING yet; "
                              "falling through to fixed-frame wait",
                              log_prefix_.c_str(), reject_ping.ratio,
                              reject_ping.gap_is_noise ? 1 : 0,
                              reject_ping.gap_test_informative ? 1 : 0,
                              reject_ping.training_inband_rms, reject_ping.idle_noise_rms);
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
                is_ofdm && connected_ &&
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
                if (allow_ping_detection &&
                    tryEmitPingByChirpLock("pre_ldpc_llr_reject", false)) {
                    return;
                }
                LOG_MODEM(INFO, "[%s] False chirp lock rejected: |llr|_avg=%.2f, "
                          "near_zero=%zu/%zu (%.1f%%), soft_bits=%zu — re-searching",
                          log_prefix_.c_str(), llr_quality.mean_abs,
                          llr_quality.near_zero_count, llr_quality.count,
                          llr_quality.near_zero_fraction * 100.0f, soft_bits.size());
                advancePastFalseOFDMLock();
                state_ = DecoderState::SEARCHING;
                return;
            }
            // data_bearing_mcdpsk: fall through to the CW0 peek / 4-CW wait gate below.
        }
    }

    LOG_MODEM(INFO, "[%s] Got %zu soft bits (%zu samples), proceeding to decode",
              log_prefix_.c_str(), soft_bits.size(), frame_buffer.size());

    // FAST handshake frame stage (set by the fixed-CONNECT wait below): the slice is one DBPSK
    // codeword at the handshake profile. A decode is the whole frame; otherwise wait for the 2-CW one.
    // Honoured only while provably live - a disconnected MC-DPSK decoder awaiting exactly the one
    // codeword the stage asked for - so a stage left over by a reset elsewhere never resizes an
    // unrelated frame. Not keyed on the handshake-profile switch: a wideband idle decoder already runs
    // DBPSK and never switches (keyed on it, the stage was dropped there, the 1-CW slice decoded at
    // R1/4 and the 2-CW wait never came: every CONNECT failed, M-FSK retries included - GUI, knob on).
    const bool fast_stage_live = mc_handshake_fast_stage_ && !is_ofdm && !connected_ &&
                                 pending_total_cw_ == v2::kHandshakeMfskCodewords;
    mc_handshake_fast_stage_ = false;
    if (fast_stage_live) {
        mc_handshake_fast_frame_.clear();
        constexpr size_t kFastBits = v2::LDPC_CODEWORD_BITS;
        if (soft_bits.size() >= kFastBits) {
            std::vector<float> cw(soft_bits.begin(), soft_bits.begin() + kFastBits);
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
            return;
        }
        LOG_MODEM(INFO, "[%s] FAST handshake frame decoded at one codeword", log_prefix_.c_str());
    }

    if (burst_marker) {
        LOG_MODEM(INFO, "[%s] Burst group-start marker detected, entering accumulation",
                  log_prefix_.c_str());

        // The descriptor set pending_total_cw_ to size THIS group-start frame as a
        // full data frame (bypassing the control peek). Clear it now: the rest of
        // the group is sliced by burst_min_block_ in tryDemodulateNextBurstFrame,
        // and a stale pending count must not leak onto the next post-burst frame.
        pending_total_cw_ = 0;

        // Initialize accumulation state with first frame's soft bits
        burst_soft_buffer_.clear();
        burst_predecoded_.clear();
        descriptor_group_size_locked_ = false;  // group ended/aborted — cfg writes may apply again
        burst_metric_templates_.clear();
        const bool descriptor_provenance = sync_controller_.have_burst_descriptor_;
        burst_arm_provenance_ = descriptor_provenance
            ? BurstArmProvenance::DESCRIPTOR
            : BurstArmProvenance::UNPROVEN_MARKER;
        burst_substantive_members_ = 1u;
        burst_position_proven_ = false;
        burst_position_count_ = 0;
        burst_unproven_start_abs_ =
            burst_arm_provenance_ == BurstArmProvenance::UNPROVEN_MARKER
                ? static_cast<uint64_t>(frame_sync_abs)
                : 0u;
        burst_soft_buffer_.push_back(std::move(soft_bits));
        burst_min_block_ = static_cast<size_t>(
            waveform_->getMinSamplesForCWCount(fixed_frame_codewords_));
        // Keep the early-decode cache positionally identical to the physical
        // soft-buffer from the instant accumulation arms. Continuation members
        // append their decoded results in tryDemodulateNextBurstFrame(); without
        // this frame-1 placeholder the cache is always N-1 entries, so finalize
        // rejects the whole cache and LDPC-decodes every continuation a second
        // time at the turnaround boundary.
        burst_predecoded_.emplace_back();
        burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + frame_len);
        // Geometric gate: data frames begin just past this header; the air-end is
        // published by refreshBurstAirEnd() once the group's ACTUAL per-frame
        // sample count is live (frame_len here is the HEADER's length — using
        // it would declare a long low-rate burst as a fraction of its air).
        burst_data_start_abs_ =
            static_cast<uint64_t>(frame_sync_abs) + static_cast<uint64_t>(frame_len);
        burst_air_end_provisional_.store(false, std::memory_order_relaxed);
        provisional_burst_anchor_abs_.store(0, std::memory_order_relaxed);
        provisional_burst_anchor_full_chirp_.store(false, std::memory_order_relaxed);
        // The group publishes its exact N-based span after the first continuation
        // establishes the live member stride.
        burst_air_end_abs_.store(0, std::memory_order_relaxed);
        burst_snr_ = sync_snr_;
        burst_cfo_ = sync_cfo_;
        burst_start_time_ = std::chrono::steady_clock::now();

        // Feed back CFO from first frame (add pre-correction amount back)
        const float residual_cfo = waveform_->estimatedCFO();
        DecodeResult first_metrics;
        populateDecodeMetrics(first_metrics, is_ofdm, residual_cfo);
        burst_metric_templates_.push_back(first_metrics);
        accumulateBurstCarrierGamma();
        const float current_cfo = cfo_tracker_.tracked();
        const auto cfo_update = cfo_tracker_.ingestPilotResidual(
            frame_demodulator_.preCorrectionCfo(), residual_cfo, current_cfo, /*clamp_drift=*/true);
        burst_cfo_ = cfo_update.accepted_cfo;
        const float anchor_rms = sampleRMS(frame_buffer);
        burst_anchor_rms_ = anchor_rms;  // relative-erasure-gate reference for this group
        // Software-ALC: fresh per-group level accumulator (kept data frames 2..N only;
        // the chirp-anchored frame 1 rides 6-7 dB hotter under per-burst peak
        // normalization and would bias the data-segment level).
        burst_level_sum_sq_ = 0.0;
        burst_level_sample_count_ = 0;
        burst_level_peak_ = 0.0f;
        beginBurstDiagnosticsGroup(frame_sync_abs, burst_soft_buffer_.back(),
                                   anchor_rms,
                                   frame_demodulator_.preCorrectionCfo(), residual_cfo,
                                   cfo_update.accepted_cfo);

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
        scoBeginGroup(static_cast<double>(frame_len), burst_timing_offset,
                      std::abs(burst_timing_offset) <= sync::ScoTracker::kMaxPointOffsetSamples);

        // A sign-only marker with no descriptor provenance is not a group yet:
        // defer its group-start stamp until a second substantive member proves
        // physical cadence.
        if (burst_arm_provenance_ != BurstArmProvenance::UNPROVEN_MARKER) {
            noteGroupStartAbs(static_cast<uint64_t>(frame_sync_abs));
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
        return;  // processBuffer() will call accumulateBurstFrames() on next iteration
    }

    // Feed back pilot-corrected CFO to cached value (OFDM only).
    // MC-DPSK does not have pilot-based tracking; keep chirp-derived CFO.
    if (is_ofdm) {
        // After pre-correction, the demodulator sees near-zero CFO.
        // waveform_->estimatedCFO() returns the RESIDUAL (pre-correction error).
        // Add back the pre-correction amount to get the true total CFO.
        const float residual_cfo = waveform_->estimatedCFO();
        const float current_cfo = cfo_tracker_.tracked();
        const auto cfo_update = cfo_tracker_.ingestPilotResidual(
            frame_demodulator_.preCorrectionCfo(), residual_cfo, current_cfo, connected_);
        if (cfo_update.clamped) {
            LOG_MODEM(WARN, "[%s] Pilot CFO drift clamped: %.2f → %.2f Hz (drift=%.2f, max=%.1f)",
                      log_prefix_.c_str(), current_cfo, cfo_update.unclamped_cfo,
                      cfo_update.drift_hz, signal_policy::kMaxPilotCFODriftHz);
        }

        if (std::abs(cfo_update.accepted_cfo - current_cfo) > 0.1f) {
            LOG_MODEM(INFO, "[%s] CFO updated: %.2f → %.2f Hz (pre_corr=%.2f + residual=%.2f)",
                      log_prefix_.c_str(), current_cfo, cfo_update.accepted_cfo,
                      frame_demodulator_.preCorrectionCfo(), residual_cfo);
        }
        sync_cfo_ = cfo_update.accepted_cfo;
    }

    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    CodeRate rate = connected_ ? code_rate_ : CodeRate::R1_4;

    // ========================================================================
    // CW0 peek for MC-DPSK (non-OFDM, 1-CW buffer)
    // MC-DPSK starts with 1-CW buffer, needs to check total_cw before decode
    // ========================================================================

    if (pending_total_cw_ == 0 && !is_ofdm && soft_bits.size() >= LDPC_BLOCK) {
        std::vector<float> cw0(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
        frame_decoder_.codec_->setRate(rate);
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
                int avail_cw = static_cast<int>(soft_bits.size() / LDPC_BLOCK);
                if (avail_cw < hdr.total_cw) {
                    pending_total_cw_ = hdr.total_cw;
                    state_ = DecoderState::SYNC_FOUND;
                    LOG_MODEM(INFO, "[%s] CW0 peek: need %d CWs (have %d) — waiting for %d samples",
                              log_prefix_.c_str(), hdr.total_cw, avail_cw,
                              waveform_->getMinSamplesForCWCount(hdr.total_cw));
                    return;
                }
            }
        } else {
            const bool wait_for_fixed_connect = [&]() {
                if (!allow_ping_detection) {
                    return true;
                }
                const auto ping_decision = evaluatePingDecision(true, false, false);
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
                // #70 stage 1.5: gap_is_noise is the NOISE-RELATIVE arm — the
                // payload region reads at the receiver's own measured ambient
                // floor (within kPingNoiseGapFactor), i.e. there is nothing to
                // decode. Unlike the absolute floor this does NOT re-create the
                // hardware regression above: a real low-level CONNECT still
                // rides well above its own chain's floor, fails this test, and
                // proceeds to the 4-CW decode. Without this arm, every noise-
                // flooded probe (ratio > 0.5 once broadband noise fills the gap,
                // ~10 dB and below) costs the full multi-second 4-CW wait before
                // PATH2 can classify it — the responder half of the #70
                // handshake floor.
                //
                // BUG-PONG-JAMS-WEAK-CONNECT: the noise-relative arm decides
                // here only where it can see a payload (gap_test_informative). The 1.5x
                // gate calls every payload under +1 dB in-band noise; skipping the decode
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
                // own default constellation (DQPSK), sized the CONNECT at 90 symbols instead of 171
                // and never decoded the next caller's (BUG-SECOND-SESSION-CONNECT-GEOMETRY; the
                // TNC's second session never connected).
                const auto handshake = streaming_control_profile::profileForMCDPSK();
                if (auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
                    mc && mc->getModulation() != handshake.modulation) {
                    mc_handshake_saved_waveform_mod_ = mc->getModulation();
                    mc_handshake_saved_session_mod_ = current_modulation_;
                    mc->configure(handshake.modulation, handshake.rate);
                    mc_handshake_profile_frame_ = true;
                }
                // FAST handshake frame first (handshake_mfsk::fastHandshakeMode): one R1/2 codeword on
                // the same DBPSK carriers is due at the first codeword's span; the 2-CW frame after.
                // Only on a disconnected decoder: only an initiator's FIRST CONNECT goes fast, and a
                // connected listener waits for CONNECT retries (half-open replay) - staged there, the
                // stage was dropped and the retry never decoded (GUI wideband Good 5, knob on: the fast
                // CONNECT_ACK faded, every 16-FSK retry went unanswered, no connection).
                if (!connected_) {  // receiving is always on; ULTRA_FAST_HANDSHAKE gates sending only
                    pending_total_cw_ = v2::kHandshakeMfskCodewords;
                    mc_handshake_fast_stage_ = true;
                }
                state_ = DecoderState::SYNC_FOUND;
                LOG_MODEM(INFO,
                          "[%s] MC-DPSK CW0 failed with data energy; waiting for %d-CW fixed CONNECT frame (%d samples)",
                          log_prefix_.c_str(), pending_total_cw_,
                          waveform_->getMinSamplesForCWCount(pending_total_cw_));
                return;
            }
        }
    }

    // ========================================================================
    // CW0 peek for connected OFDM (control-sized initial buffer)
    // Was: try a 1-CW R1/4 decode + code_rate_ fallback to short-circuit
    //      control frames or read the multi-CW total_cw from the header.
    // Now: removed the decode attempts. Profiling (LLR distribution histogram,
    //      see plan v5) showed the R1/4 1-CW decode at this site succeeds 0
    //      times in 1300+ calls across multiple seeds, even at |LLR|>=6.
    //      Real 1-CW control frames are always R1/4 (hardened) and are
    //      caught upstream by the control-first hypothesis at line ~1136.
    //      Cost of the dead branch: ~36 s of decode CPU per 50 KB transfer.
    // Kept: LLR pre-empt as a coarse false-sync gate and the fixed-frame escalation
    //       that drives the actual data-frame decode.
    //
    // For high-order OFDM data modes, the robust control-sized window can demap
    // more than one full LDPC block while still being short of the fixed frame.
    // QAM16 R1/2 on 59 carriers produces exactly two CWs from the first
    // 10368-sample peek, so the old "< 2 CW" guard skipped escalation and the
    // fixed-frame decoder returned cw_ok=0/cw_fail=0 with insufficient bits.
    // ========================================================================
    constexpr int peek_lifting_z = 27;
    constexpr size_t peek_ldpc_block = LDPC_BLOCK;
    const bool legacy_single_cw_peek =
        soft_bits.size() >= peek_ldpc_block &&
        soft_bits.size() < 2 * peek_ldpc_block;
    const bool ofdm_subfixed_peek =
        decode_policy::hasSubFixedFrameSoftBits(
            soft_bits.size(), fixed_frame_codewords_, peek_ldpc_block);
    if (pending_total_cw_ == 0 && is_ofdm && connected_
        && (legacy_single_cw_peek || ofdm_subfixed_peek)) {

        // Large OFDM FILE_BLOCK frames use variable-CW encoding without the
        // fixed-frame interleaver. Give raw CW0 one chance to declare the
        // true frame length before defaulting to the fixed-frame path.
        frame_decoder_.codec_->setRate(rate);
        {
            ultra::timing::ScopedTimer _profile_(
                ultra::timing::globalDecoderProfile().ofdm_cw0_probe_decode);
            auto [peek_ok, peek_data] = frame_decoder_.codec_->decode(
                std::vector<float>(soft_bits.begin(),
                                   soft_bits.begin() + peek_ldpc_block));
            const size_t bytes_per_cw =
                v2::getBytesPerCodewordZ(rate, peek_lifting_z);
            if (peek_ok && peek_data.size() >= bytes_per_cw) {
                if (peek_data.size() > bytes_per_cw) {
                    peek_data.resize(bytes_per_cw);
                }
                auto hdr = v2::parseHeader(peek_data);
                if (hdr.valid && !hdr.is_control &&
                    isFixedFrameCwCount(hdr.total_cw)) {
                    pending_total_cw_ = hdr.total_cw;
                    state_ = DecoderState::SYNC_FOUND;
                    LOG_MODEM(INFO, "[%s] OFDM fixed CW0: need %d CWs, waiting for %d samples",
                              log_prefix_.c_str(), pending_total_cw_,
                              waveform_->getMinSamplesForCWCount(pending_total_cw_));
                    return;
                }
                if (hdr.valid && !hdr.is_control &&
                    hdr.total_cw > v2::kMaxFixedFrameCodewords) {
                    pending_total_cw_ = hdr.total_cw;
                    state_ = DecoderState::SYNC_FOUND;
                    LOG_MODEM(INFO, "[%s] OFDM variable CW0: need %d CWs, waiting for %d samples",
                              log_prefix_.c_str(), pending_total_cw_,
                              waveform_->getMinSamplesForCWCount(pending_total_cw_));
                    return;
                }
            }
        }

        // Check LLR quality before expensive fixed-frame escalation.
        // False syncs (e.g. from fading-corrupted LTS) cluster near
        // |llr|_avg <= 1.0. Moderate SNR12 tail frames can be real at ~1.7,
        // so this gate stays permissive and lets LDPC be the final arbiter.
        // Escalating on garbage wastes seconds on failed LDPC attempts,
        // blocking the decoder from processing real frames arriving in the buffer.
        const size_t llr_count = std::min(soft_bits.size(), peek_ldpc_block);
        const float llr_abs_avg = signal_policy::meanAbsLLR(soft_bits.data(), llr_count);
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
                advancePastFalseOFDMLock();
                state_ = DecoderState::SEARCHING;
                return;
            }
            LOG_MODEM(WARN,
                      "[%s] OFDM CW0 peek weak (|llr|_avg=%.1f) on EXPECTED full "
                      "anchor — escalating anyway (LDPC arbitrates)",
                      log_prefix_.c_str(), llr_abs_avg);
        }

        pending_total_cw_ = fixed_frame_codewords_;
        state_ = DecoderState::SYNC_FOUND;
        LOG_MODEM(INFO, "[%s] OFDM CW0 peek: |llr|_avg=%.1f, soft_bits=%zu, escalating to %d CWs",
                  log_prefix_.c_str(), llr_abs_avg, soft_bits.size(), pending_total_cw_);
        return;
    }

    // Decode the frame using the soft bits
    DecodeResult result = decodeFrame(soft_bits, sync_snr_, sync_cfo_);

    if (!result.success && result.codewords_ok == 1 && is_ofdm && connected_
        && !result.frame_data.empty()) {
        auto partial_hdr = v2::parseHeader(result.frame_data);
        if (partial_hdr.valid && !partial_hdr.is_control &&
            partial_hdr.total_cw > v2::kMaxFixedFrameCodewords) {
            pending_total_cw_ = partial_hdr.total_cw;
            state_ = DecoderState::SYNC_FOUND;
            LOG_MODEM(INFO, "[%s] OFDM variable frame: need %d CWs, waiting for %d samples",
                      log_prefix_.c_str(), pending_total_cw_,
                      waveform_->getMinSamplesForCWCount(pending_total_cw_));
            return;
        }
    }

    if (!result.success && fixed_frame_header_discovery_ && is_ofdm && connected_
        && pending_total_cw_ > v2::kMinFixedFrameCodewords && waveform_) {
        const int saved_pending_total_cw = pending_total_cw_;
        const CodeRate saved_code_rate = code_rate_;
        const Modulation saved_modulation = current_modulation_;

        std::vector<CodeRate> candidate_rates;
        auto addRate = [&](CodeRate candidate_rate) {
            if (std::find(candidate_rates.begin(), candidate_rates.end(), candidate_rate) ==
                candidate_rates.end()) {
                candidate_rates.push_back(candidate_rate);
            }
        };
        addRate(saved_code_rate);
        addRate(CodeRate::R1_4);
        addRate(CodeRate::R1_2);
        addRate(CodeRate::R2_3);
        addRate(CodeRate::R3_4);

        for (CodeRate candidate_rate : candidate_rates) {
            if (code_rate_ != candidate_rate || current_modulation_ != saved_modulation) {
                setDataMode(saved_modulation, candidate_rate);
            }

            for (int candidate_cw = saved_pending_total_cw - 1;
                 candidate_cw >= v2::kMinFixedFrameCodewords; --candidate_cw) {
                const size_t exact_size =
                    static_cast<size_t>(waveform_->getMinSamplesForCWCount(candidate_cw));
                if (exact_size == 0 || exact_size >= frame_buffer.size()) {
                    continue;
                }

                std::vector<float> exact_buffer(frame_buffer.begin(),
                                                frame_buffer.begin() + exact_size);
                waveform_->reset();
                waveform_->setAbsoluteTrainingPosition(frame_sync_abs);
                waveform_->setFrequencyOffset(decode_cfo);
                pending_total_cw_ = candidate_cw;

                LOG_MODEM(INFO, "[%s] Fixed-frame CW discovery: reprocessing %d-CW audio at %s (%zu samples)",
                          log_prefix_.c_str(), candidate_cw, codeRateToString(candidate_rate), exact_size);

                ultra::genie::eqTrace().site = "cw-discovery";
                if (!processWaveformForCodewords(
                        SampleSpan(exact_buffer.data(), exact_buffer.size()), candidate_cw)) {
                    continue;
                }

                captureConstellationSnapshot();
                auto candidate_bits = waveform_->getSoftBits();
                if (candidate_bits.empty()) {
                    continue;
                }

                auto candidate_result = decodeFrame(candidate_bits, sync_snr_, sync_cfo_);
                if (candidate_result.success) {
                    result = std::move(candidate_result);
                    frame_len = exact_size;
                    LOG_MODEM(INFO, "[%s] Fixed-frame CW discovery decoded %d-CW %s frame",
                              log_prefix_.c_str(), candidate_cw, codeRateToString(candidate_rate));
                    break;
                }
            }

            if (result.success) {
                break;
            }
        }

        if (!result.success) {
            pending_total_cw_ = saved_pending_total_cw;
            if (code_rate_ != saved_code_rate || current_modulation_ != saved_modulation) {
                setDataMode(saved_modulation, saved_code_rate);
            }
        }
    }

    // ========================================================================
    // Small-frame recovery for OFDM connected mode:
    // If full fixed-frame buffer decode failed, the frame might be a small non-data
    // frame (e.g. DISCONNECT = 2 CWs at R1/2) where trailing noise symbols
    // degraded LLR quality. Retry with 1-CW peek to determine actual size.
    // ========================================================================

    if (!result.success && is_ofdm && connected_) {
        size_t one_cw_s = static_cast<size_t>(waveform_->getMinSamplesForControlFrame());
        if (one_cw_s <= frame_buffer.size()) {
            waveform_->setFrequencyOffset(decode_cfo);
            ultra::genie::eqTrace().site = "smallframe-1cw";
            if (processWaveformForCodewords(SampleSpan(frame_buffer.data(), one_cw_s), 1)) {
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
                        result = decodeFrame(short_bits, sync_snr_, sync_cfo_);
                        frame_len = one_cw_s;
                        return true;
                    } else if (hdr2.valid && hdr2.total_cw > 1 &&
                               isFixedFrameCwCount(hdr2.total_cw) &&
                               hdr2.total_cw < fixed_frame_codewords_) {
                        // Variable-CW frame (2-3 CWs) — reprocess with exact size
                        size_t exact_size = static_cast<size_t>(
                            waveform_->getMinSamplesForCWCount(hdr2.total_cw));
                        exact_size = std::min(exact_size, frame_buffer.size());

                        LOG_MODEM(INFO, "[%s] Small-frame recovery: reprocessing %zu samples (%d CWs)",
                                  log_prefix_.c_str(), exact_size, hdr2.total_cw);
                        waveform_->setFrequencyOffset(decode_cfo);
                        ultra::genie::eqTrace().site = "smallframe-exact";
                        if (processWaveformForCodewords(
                                SampleSpan(frame_buffer.data(), exact_size), hdr2.total_cw)) {
                            captureConstellationSnapshot();
                        }
                        auto recovered_bits = waveform_->getSoftBits();
                        result = decodeFrame(recovered_bits, sync_snr_, sync_cfo_);
                        frame_len = exact_size;
                        return true;
                    }
                    return false;
                };

                if (!trySmallFrame(CodeRate::R1_4) && rate != CodeRate::R1_4) {
                    trySmallFrame(rate);
                }
            }
        }
    }

    // Multi-candidate light-sync recovery (connected OFDM):
    // If decode fails at the detected sync point, retry nearby timing candidates.
    // detectDataSync() scans with coarse steps, and clean light-preamble locks can
    // still land late enough to leave only part of a fixed frame decodable.
    const int attempted_codewords = result.codewords_ok + result.codewords_failed;
    const bool partial_fixed_ofdm_failure =
        attempted_codewords >= 2 &&
        attempted_codewords <= v2::kMaxFixedFrameCodewords &&
        result.codewords_ok < attempted_codewords;
    const bool d8psk_data_mode = (current_modulation_ == Modulation::D8PSK);
    if (!result.success && is_ofdm && connected_ &&
        (result.codewords_ok == 0 || (d8psk_data_mode && partial_fixed_ofdm_failure))) {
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
                size_t retry_len = frame_len;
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

                // Pre-correct CFO on retry buffer too
                if (is_ofdm && std::abs(frame_demodulator_.preCorrectionCfo()) > 0.01f) {
                    frame_demodulator_.applyCFOPreCorrection(retry_buffer, sync_cfo_, retry_abs, log_prefix_.c_str());
                }

                waveform_->reset();
                waveform_->setAbsoluteTrainingPosition(retry_abs);
                waveform_->setFrequencyOffset(decode_cfo);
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
                const auto cfo_update = cfo_tracker_.ingestPilotResidual(
                    frame_demodulator_.preCorrectionCfo(), residual_cfo, current_cfo, connected_);
                sync_cfo_ = cfo_update.accepted_cfo;

                sync_position_ = retry_sync;
                frame_len = retry_len;
                result = std::move(retry_result);
                recovered_delta = delta;
                recovered = true;
                break;
            }
        }

        if (recovery_attempts > 0) {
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

        if (!recovered) {
            LOG_MODEM(DEBUG, "[%s] Multi-candidate sync recovery: no nearby offset decoded",
                      log_prefix_.c_str());
        }
    }

    if (allow_ping_detection && !result.success) {
        // PATH 2: real chirp lock plus no valid LDPC frame. This uses only
        // discriminator signals the receiver has already computed: the chirp
        // matched-filter lock/gap and the binary LDPC frame outcome.
        const bool ldpc_decode_succeeded = result.success;
        const bool ldpc_magic_valid =
            ldpc_decode_succeeded && result.frame_data.size() >= 2 &&
            result.frame_data[0] == 0x55 && result.frame_data[1] == 0x4C;
        const auto ping_decision =
            evaluatePingDecision(true, ldpc_decode_succeeded, ldpc_magic_valid);

        LOG_MODEM(INFO, "[%s] PING check PATH2: ratio=%.3f, "
                  "chirp_corr=%.3f (floor=%.2f), gap_error=%.1f chirp_cfo=%.2f Hz (max=%.0f Hz), "
                  "ldpc_ok=%d, magic=%d, inband_rms=%.4f noise_rms=%.4f train_inband_rms=%.4f "
                  "gap_is_noise=%d informative=%d, path1=%d, path2=%d",
                  log_prefix_.c_str(), ping_decision.ratio,
                  ping_decision.chirp_corr, frame_policy::kPingCorrFloor,
                  sync_gap_error_samples_, ping_decision.chirp_cfo_hz,
                  cfoAcquisitionRangeHz(),
                  ping_decision.ldpc_decode_succeeded ? 1 : 0,
                  ping_decision.ldpc_magic_valid ? 1 : 0,
                  ping_decision.data_inband_rms, ping_decision.idle_noise_rms,
                  ping_decision.training_inband_rms,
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
            emitPingFrame(ping_decision, true);
            return;
        }
    }

    auto decode_end = std::chrono::steady_clock::now();
    float ms = std::chrono::duration<float, std::milli>(decode_end - decode_start).count();

    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        if (result.success) stats_.frames_decoded++;
        else stats_.frames_failed++;
        stats_.avg_decode_time_ms = 0.9f * stats_.avg_decode_time_ms + 0.1f * ms;
    }

    if (is_ofdm && waveform_) {
        populateDecodeMetrics(result, is_ofdm, waveform_->estimatedCFO());
    } else {
        populateDecodeMetrics(result, is_ofdm, sync_cfo_);
    }

    logFailureAttributionFrame(log_prefix_.c_str(), result, waveform_.get(),
                               is_ofdm, connected_, frame_sync_abs, frame_len,
                               current_modulation_, code_rate_, sync_correlation_);

    const bool is_non_data_frame = frame_policy::isNonDataFrame(
        result.success, result.frame_data.data(), result.frame_data.size());
    const bool clean_fading_timing = hasCleanFadingMeasurementTiming(result);
    const bool initial_link_quality_frame =
        result.success && !connected_ && waveform_;
    const bool measurement_quality_data_frame =
        result.success && connected_ && is_ofdm && !is_non_data_frame &&
        clean_fading_timing;
    if (initial_link_quality_frame) {
        noteFadingIndex(waveform_->getFadingIndex());
    } else if (measurement_quality_data_frame) {
        noteFadingIndex(result.lts_fading_index);
    } else if (result.success && connected_ && is_ofdm && !is_non_data_frame &&
               sync_from_full_anchor_fallback_) {
        LOG_MODEM(INFO,
                  "[%s] Fading measurement held: decoded via full-anchor DATA fallback "
                  "(candidate=%.3f, keeping %.3f)",
                  log_prefix_.c_str(), result.lts_fading_index,
                  last_fading_index_.load());
    } else if (result.success && connected_ && is_ofdm && !is_non_data_frame &&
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

    const bool deliver_partial_mc_dpsk =
        !result.success && mode_ == protocol::WaveformMode::MC_DPSK &&
        result.has_partial_codewords;
    if (result.success || result.codewords_ok > 0) {
        // Decoded codewords are SUBSTANTIVE peer-TX evidence (noise
        // candidates never survive LDPC) — feeds the ack-repeat cancel gate.
        stampRxSubstantive();
        const bool physical_burst_end =
            frame_policy::hasPhysicalBurstEndMarker(
                result.success, connected_, is_ofdm, burst_transport_rx_,
                result.frame_data) ||
            frame_policy::hasMcDpskTurnEndMarker(
                result.success, connected_, mode_ == protocol::WaveformMode::MC_DPSK,
                result.frame_data);
        if (result.success && anchored_burst_backstop_armed_ &&
            v2::isDataFrame(result.frame_type) &&
            result.frame_type != v2::FrameType::DATA_REPAIR) {
            // Descriptor/group framing can fail while independently-decodable
            // Good-channel DATA survives. Preserve that positive evidence for
            // the timer fallback: it may still owe an async cumulative SACK if
            // the marked tail dies, but it must never report a fabricated 0/N.
            anchored_burst_payload_seen_ = true;
        }
        result.physical_turn_complete =
            physical_burst_end ||
            frame_policy::shouldClearProvisionalBurstAirGate(
                result.success, is_non_data_frame,
                burst_air_end_provisional_.load(std::memory_order_relaxed),
                provisional_burst_anchor_full_chirp_.load(std::memory_order_relaxed),
                provisional_burst_anchor_abs_.load(std::memory_order_relaxed),
                static_cast<uint64_t>(frame_sync_abs));
        if (result.physical_turn_complete) {
            // A successful classic decode at the accepted anchor is a standalone
            // frame. A CRC-protected physical-end marker likewise proves that a
            // later fallback DATA member is the actual wire tail. By contrast, an
            // unmarked later member keeps the conservative ceiling. A protocol
            // FINAL remains only a logical boundary. Clear before the callback so
            // its cumulative ACK carries safe reverse-egress provenance.
            clearProvisionalBurstAirGate();
        } else if (result.success && result.physical_count > 0 &&
                   result.physical_index < result.physical_count - 1 &&
                   burst_air_end_provisional_.load(std::memory_order_relaxed) && frame_len > 0) {
            // INV-OFDM-FRAME-001: an unmarked member that says which of its turn's frames it is
            // replaces the descriptorless ceiling (~11 s after the anchor) with the turn's real
            // end: the frames that follow it at this frame's stride. Its ACK then waits exactly
            // for the burst, not for the sender's whole ACK window.
            const uint64_t following = static_cast<uint64_t>(
                result.physical_count - 1 - result.physical_index);
            const uint64_t exact_end = static_cast<uint64_t>(frame_sync_abs) +
                                       (following + 1) * static_cast<uint64_t>(frame_len);
            if (exact_end < burst_air_end_abs_.load(std::memory_order_relaxed)) {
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
        if ((result.success || deliver_partial_mc_dpsk) && frame_callback_) {
            frame_callback_(result);
        }
        if (resetDuringDecode()) {
            return;
        }

        if (result.success && connected_ && is_ofdm) {
            std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
            sync_from_warm_timed_window_ = false;
        }

        if (last_physical_snr_valid_.load()) {
            // Two SNRs, two questions: physical = the CHANNEL's in-band S:N
            // (power ratio vs the burst-time noise ref); the routed SNR is the
            // demod-usable EFFECTIVE S:N (coherence-weighted — CFO/clock/jitter
            // wander lands in its residual). Their gap IS the hardware chain's
            // implementation loss, now visible per frame.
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

    // Calculate consumed samples based on actual frame content
    // For non-data frames (control/connect), use exact sample count to avoid eating into next frame
    size_t consumed = frame_len;
    if (result.success && is_ofdm && waveform_) {
        // Use exact sample count for decoded OFDM frames when the copied buffer
        // was larger than the frame. This matters when a header-derived CW count
        // is smaller than a configured/probe-sized buffer.
        const int actual_cw = result.codewords_ok + result.codewords_failed;
        if (actual_cw > 0) {
            const size_t exact_consumed =
                static_cast<size_t>(waveform_->getMinSamplesForCWCount(actual_cw));
            if (is_non_data_frame) {
                const size_t adjusted_consumed = frame_policy::consumedSamplesForDecodedFrame(
                    result.success, is_ofdm, is_non_data_frame, actual_cw, consumed, exact_consumed);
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
    if (result.success && !is_ofdm && waveform_) {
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
    // every OFDM frame's dual chirp (the same chirp) and fails it; skipping each failed span hid the
    // frames after it - an MC-DPSK DISCONNECT 5 s behind an OFDM control frame was never searched
    // (BUG-MCDPSK-FAILED-SPAN-SKIP, StreamingMCDPSK runControlFrameAtListener). Starting past the
    // training start cannot re-lock the same chirp (it precedes the training).
    if (!is_ofdm && !result.success && !result.is_ping && mode_ == protocol::WaveformMode::MC_DPSK) {
        const size_t past_training = std::min<size_t>(consumed, CORRELATION_STEP);
        if (past_training < consumed) {
            LOG_MODEM(DEBUG, "[%s] Failed MC-DPSK decode: resuming the search %zu samples past "
                      "its training (not %zu)", log_prefix_.c_str(), past_training, consumed);
            consumed = past_training;
        }
    }
    size_t next_block_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    size_t next_search_abs = frame_sync_abs + consumed;

    if (result.success && connected_ && is_ofdm) {
        noteFrameArrivalSuccess(frame_sync_abs, next_search_abs);
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (!is_non_data_frame) {
            sync_controller_.expect_full_ofdm_anchor_ = false;
        }
    } else if (!result.success && result.codewords_ok == 0 && !result.frame_evidence &&
               connected_ && is_ofdm) {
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
        const bool ack_listen_self_echo = tone_burst_monitor_.isArmed();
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

    // A frame marked as its turn's last (PHYSICAL_BURST_END) has no continuation to wait
    // for; MORE_FRAG only says the FILE continues.
    const bool can_continue_mc_dpsk =
        result.success &&
        connected_ &&
        mode_ == protocol::WaveformMode::MC_DPSK &&
        v2::isDataFrame(result.frame_type) &&
        result.frame_type != v2::FrameType::DATA_REPAIR &&
        decodedFrameHasMoreFrag(result) &&
        !result.physical_turn_complete;
    if (can_continue_mc_dpsk) {
        startMCDPSKBurstContinuation(next_block_pos, next_search_abs,
                                     sync_snr_, sync_cfo_, /*next_slot_proven=*/true);
        return;
    }
    // BUG-MCDPSK-LOST-FIRST-FRAME-LOSES-BURST: a lost compact DATA first frame (no v2 decode either)
    // does not lose the rest of its burst: it continues at its fixed positions, as after a lost
    // middle frame (INV-MCDPSK-FRAME-001).
    if (!result.success && mc_lost_compact_first_frame &&
        continueMcDpskCompactBurstAfterLostFirstFrame(frame_sync_abs, decode_cfo, next_block_pos,
                                                      next_search_abs)) {
        return;
    }
    // Burst over (or non-burst) - skip past everything we decoded and return to SEARCHING
    if (!is_ofdm) {
        pending_total_cw_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = sync_controller_.ring_.wrapRingIndexLocked(next_block_pos);
        sync_controller_.ring_.setSearchFloorLocked(next_search_abs);
        last_decoded_sync_pos_ = sync_position_;
    }

    state_ = DecoderState::SEARCHING;
}
// ============================================================================
// HELPERS
// ============================================================================

float StreamingDecoder::chirpSyncQualityDb(float corr, float /*noise*/) {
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

    // Channel interleaving only applies to OFDM modes, NOT MC-DPSK
    bool is_ofdm = protocol::isOFDMMode(mode_);
    bool apply_channel_deinterleave = use_channel_interleave_ && is_ofdm;

    // Helper to deinterleave a codeword if needed
    auto deinterleave_cw = [&](const std::vector<float>& cw) -> std::vector<float> {
        if (apply_channel_deinterleave) {
            return frame_decoder_.interleaver_->deinterleave(cw);
        }
        return cw;
    };

    // ========================================================================
    // MC-DPSK: Simple sequential decode (no frame interleaving ever)
    // OFDM: "Try Both" strategy with frame interleaving for fixed-CW frames
    // ========================================================================

    // For MC-DPSK, ALWAYS use simple sequential decode - skip all frame interleaving logic
    if (mode_ == protocol::WaveformMode::MC_DPSK) {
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

    // ========================================================================
    // OFDM: "Try Both" Strategy for Frame Interleaving
    // ========================================================================
    // 1. First, try to decode first 648 bits as non-interleaved CW0
    // 2. If it's a valid 1-CW control frame → done
    // 3. If decode fails OR it's a fixed-CW frame → try frame-interleaved decode
    // ========================================================================

    // Skip single-CW control probes when we already know this is a fixed-CW data
    // frame. Frames latched by CW0 peek are data-only; probing them as R1/4 control
    // burns LDPC time on the Pi before the real fixed-frame decode starts.
    const bool pending_fixed_cw = isFixedFrameCwCount(pending_total_cw_);
    const bool known_fixed_cw = pending_fixed_cw;

    // R1/4 fast-path: control frames are always encoded at R1/4 (hardened)
    // Try R1/4 first — if it's a valid 1-CW control frame, return immediately.
    if (!known_fixed_cw && rate != CodeRate::R1_4 && soft_bits.size() >= LDPC_BLOCK) {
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
                return result;
            }
        }
        // Restore rate for remaining decode paths
        frame_decoder_.codec_->setRate(rate);
    }

    // Step 1: Try to decode CW0 RAW (no channel deinterleave)
    // Control frames (ACK etc.) are never channel-interleaved, so probe without it.
    // If this is a fixed-CW data frame (which IS interleaved), CW0 will likely fail here
    // and we'll fall through to decodeFixedFrame() which handles deinterleaving internally.
    //
    // Skip the probe entirely when a prior CW0 peek already set pending_total_cw_ to a
    // fixed-frame CW count (the frame is fixed-CW data, never a control frame).
    std::pair<bool, Bytes> raw_probe;
    bool ok0 = false;
    Bytes data0;
    if (known_fixed_cw) {
        ultra::timing::globalDecoderProfile()
            .raw_cw0_probe_skipped.fetch_add(1, std::memory_order_relaxed);
        // Fall through directly to frame-interleaved decode below.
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

    bool try_frame_interleave = known_fixed_cw;  // skip probe → go straight to interleaved decode
    int probed_fixed_cw_count = 0;

    if (ok0 && data0.size() >= 2 && data0[0] == 0x55 && data0[1] == 0x4C) {
        // CW0 decoded and has valid magic - check if it's a control frame
        if (data0.size() > bytes_per_cw) data0.resize(bytes_per_cw);

        auto hdr = v2::parseHeader(data0);
        if (hdr.valid) {
            result.frame_type = hdr.type;

            if (hdr.total_cw == 1) {
                // === Control frame (1 CW) - no frame interleaving ===
                LOG_MODEM(DEBUG, "[%s] Control frame decoded (1 CW)", log_prefix_.c_str());
                result.success = true;
                result.codewords_ok = 1;
                result.frame_data = data0;
                return result;
            } else if (isFixedFrameCwCount(hdr.total_cw)) {
                // === Fixed-CW frame - try frame interleaving ===
                LOG_MODEM(DEBUG, "[%s] Header shows %d fixed CWs - trying frame deinterleave",
                          log_prefix_.c_str(), hdr.total_cw);
                probed_fixed_cw_count = hdr.total_cw;
                try_frame_interleave = true;
            } else {
                // === Larger multi-CW frame - old/variable format, no frame interleaving ===
                // Fall through to legacy decode path
                LOG_MODEM(DEBUG, "[%s] Multi-CW frame (%d CWs) - legacy decode", log_prefix_.c_str(), hdr.total_cw);
            }
        }
    } else {
        // CW0 decode failed or invalid magic - might be interleaved
        LOG_MODEM(DEBUG, "[%s] CW0 decode failed/invalid - trying frame deinterleave", log_prefix_.c_str());
        try_frame_interleave = true;
    }

    // Step 2: Try frame-interleaved decode if needed
    if (try_frame_interleave) {
        int decode_cw_count = pending_fixed_cw
            ? pending_total_cw_
            : (probed_fixed_cw_count > 0)
                ? probed_fixed_cw_count
            : fixed_frame_codewords_.load();
        size_t bps = static_cast<size_t>(ofdm_data_carriers_) * getBitsPerSymbol(current_modulation_);
        constexpr int active_lifting_z = 27;
        constexpr int active_codeword_bits = static_cast<int>(v2::LDPC_CODEWORD_BITS);

        auto discoverFixedFrameCwCount = [&](int preferred_cw) -> int {
            std::vector<int> candidates;
            auto addCandidate = [&](int cw) {
                if (!isFixedFrameCwCount(cw)) {
                    return;
                }
                if (std::find(candidates.begin(), candidates.end(), cw) == candidates.end()) {
                    candidates.push_back(cw);
                }
            };

            addCandidate(preferred_cw);
            for (int cw = preferred_cw - 1; cw >= v2::kMinFixedFrameCodewords; --cw) {
                addCandidate(cw);
            }
            for (int cw = preferred_cw + 1; cw <= v2::kMaxFixedFrameCodewords; ++cw) {
                addCandidate(cw);
            }

            const size_t bytes_per_fixed_cw =
                v2::getBytesPerCodewordZ(rate, active_lifting_z);
            for (int candidate_cw : candidates) {
                const size_t frame_bits =
                    static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(
                        candidate_cw, active_codeword_bits));
                if (soft_bits.size() < frame_bits) {
                    continue;
                }

                std::vector<float> cw0_bits;
                try {
                    auto cw_soft = fec::FrameInterleaver::deinterleave(
                        soft_bits, candidate_cw, active_codeword_bits);
                    if (cw_soft.empty() ||
                        cw_soft[0].size() < static_cast<size_t>(active_codeword_bits)) {
                        continue;
                    }
                    cw0_bits = std::move(cw_soft[0]);
                } catch (const std::exception&) {
                    continue;
                }

                if (apply_channel_deinterleave) {
                    ChannelInterleaver channel_deinterleaver(
                        bps, static_cast<size_t>(active_codeword_bits));
                    cw0_bits = channel_deinterleaver.deinterleave(cw0_bits);
                }

                auto [peek_ok, peek_data] = robustDecodeSingleCW(
                    cw0_bits.data(), cw0_bits.size(), rate, log_prefix_.c_str(),
                    ultra::timing::SingleCWCallSite::Cw0Peek,
                    /*max_retries=*/4, active_lifting_z);
                if (!peek_ok || peek_data.size() < bytes_per_fixed_cw) {
                    continue;
                }
                if (peek_data.size() > bytes_per_fixed_cw) {
                    peek_data.resize(bytes_per_fixed_cw);
                }

                auto hdr = v2::parseHeader(peek_data);
                if (!hdr.valid || hdr.is_control || !isFixedFrameCwCount(hdr.total_cw)) {
                    continue;
                }

                if (hdr.total_cw != candidate_cw) {
                    LOG_MODEM(WARN, "[%s] Fixed-frame CW discovery rejected mismatch: candidate=%d header=%d",
                              log_prefix_.c_str(), candidate_cw, hdr.total_cw);
                    continue;
                }

                LOG_MODEM(INFO, "[%s] Fixed-frame CW discovery: header total_cw=%d",
                          log_prefix_.c_str(), hdr.total_cw);
                return hdr.total_cw;
            }

            return 0;
        };

        if (fixed_frame_header_discovery_ && probed_fixed_cw_count == 0) {
            const int header_cw_count = discoverFixedFrameCwCount(decode_cw_count);
            if (header_cw_count > 0 && header_cw_count != decode_cw_count) {
                LOG_MODEM(INFO, "[%s] Fixed-frame CW discovery selected %d CWs (was %d)",
                          log_prefix_.c_str(), header_cw_count, decode_cw_count);
                decode_cw_count = header_cw_count;
                pending_total_cw_ = header_cw_count;
            }
        }

        size_t frame_interleave_bits =
            static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(
                decode_cw_count, active_codeword_bits));
        if (soft_bits.size() < frame_interleave_bits) {
            return result;
        }
        LOG_MODEM(DEBUG, "[%s] Attempting %d-CW frame deinterleave decode",
                  log_prefix_.c_str(), decode_cw_count);

        // Use v2::decodeFixedFrame which handles frame + channel deinterleaving + LDPC decode
        // Channel deinterleaving restores the original bit order within each CW
        // Only enable for OFDM modes (MC-DPSK doesn't use channel interleaving)
        bool harq_key_intentionally_ineligible = false;
        auto buildHarqKey = [&](int cw_count, fec::SoftCombineBuffer::Key& out_key) -> bool {
            if (!harq_buffer_ || !harq_buffer_->enabled()) {
                return false;
            }

            cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
            const size_t frame_bits =
                static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(
                    cw_count, active_codeword_bits));
            if (soft_bits.size() < frame_bits) {
                return false;
            }

            auto cw_soft = fec::FrameInterleaver::deinterleave(
                soft_bits, cw_count, active_codeword_bits);
            if (cw_soft.empty() ||
                cw_soft[0].size() < static_cast<size_t>(active_codeword_bits)) {
                return false;
            }

            auto fillKey = [&](uint32_t sender_hash, uint32_t dst_hash,
                               uint16_t seq, int total_cw,
                               bool physical_burst_end) -> bool {
                fec::SoftCombineBuffer::HarqKeyInputs ki;
                ki.sender_hash = sender_hash;
                ki.dst_hash = dst_hash;
                ki.seq = seq;
                ki.rate = rate;
                ki.cw_count = static_cast<uint8_t>(v2::sanitizeFixedFrameCodewords(total_cw));
                ki.lifting_z = active_lifting_z;
                ki.modulation = current_modulation_;
                ki.channel_interleave = apply_channel_deinterleave;
                ki.physical_burst_end = physical_burst_end;
                ki.waveform_mode = static_cast<int>(mode_);
                ki.ofdm_data_carriers = ofdm_data_carriers_;
                out_key = fec::SoftCombineBuffer::makeKey(ki);
                return out_key.sender_hash != 0;
            };

            std::vector<float> cw0_bits = std::move(cw_soft[0]);
            if (apply_channel_deinterleave) {
                ChannelInterleaver channel_deinterleaver(
                    bps, static_cast<size_t>(active_codeword_bits));
                cw0_bits = channel_deinterleaver.deinterleave(cw0_bits);
            }

            auto [peek_ok, peek_data] = robustDecodeSingleCW(
                cw0_bits.data(), cw0_bits.size(), rate, log_prefix_.c_str(),
                ultra::timing::SingleCWCallSite::Cw0Peek,
                /*max_retries=*/4, active_lifting_z);
            const size_t bytes_per_fixed_cw =
                v2::getBytesPerCodewordZ(rate, active_lifting_z);
            if (!peek_ok || peek_data.size() < bytes_per_fixed_cw) {
                // CW0 undecodable -> no header-verified key, no chase combining for
                // this reception. (Keying by the receiver's ARQ-mirror-predicted seq
                // was tried and poison-looped on the rig: real first-attempt fade
                // LLRs are confidently wrong, and the combine replaced fresh LLRs.)
                return false;
            }
            if (peek_data.size() > bytes_per_fixed_cw) {
                peek_data.resize(bytes_per_fixed_cw);
            }

            auto hdr = v2::parseHeader(peek_data);
            if (!hdr.valid || hdr.is_control || !isFixedFrameCwCount(hdr.total_cw)) {
                return false;
            }
            if (hdr.total_cw != cw_count) {
                LOG_MODEM(WARN,
                          "[%s] HARQ key rejected: header total_cw=%d does not match decode cw_count=%d",
                          log_prefix_.c_str(), hdr.total_cw, cw_count);
                return false;
            }

            // ULPAD is physical geometry, not an SR-ARQ member, and has no
            // useful HARQ history of its own. Decode it fresh and keep all HARQ telemetry
            // and storage untouched.
            if (v2::isOFDMBurstPadHeader(hdr)) {
                harq_key_intentionally_ineligible = true;
                LOG_MODEM(DEBUG,
                          "[%s] [HARQKEY] physical ULPAD ignored at pos=%d "
                          "seq=%u dst=0x%06X",
                          log_prefix_.c_str(), burst_logical_index_, hdr.seq,
                          hdr.dst_hash);
                return false;
            }

            const bool physical_burst_end =
                (peek_data[3] & v2::Flags::PHYSICAL_BURST_END) != 0;
            return fillKey(hdr.src_hash, hdr.dst_hash, hdr.seq, hdr.total_cw,
                           physical_burst_end);
        };
        const auto _profile_fs_start_ = std::chrono::steady_clock::now();
        const bool turbo_data_fec = v2::ofdmDataFrameFec() == v2::DataFrameFec::TURBO;
        auto decodeFixed = [&](int cw_count) {
            if (turbo_data_fec) {
                // One turbo codeword over the whole frame (Stage 1). No CW0 peek / HARQ
                // key: there is no independently decodable codeword 0 to read a header
                // from. Same air bits, same status vector shape (see frame_v2.hpp).
                harq_key_intentionally_ineligible = true;
                // Both layouts in one decode (INV-OFDM-FRAME-001): the compact one for this
                // session's direction (peer -> us) and the v2 one.
                const uint32_t session_peer = mc_compact_peer_hash_.load();
                const uint32_t session_local = mc_compact_local_hash_.load();
                const bool session_known = session_peer != 0 && session_local != 0;
                protocol::ofdm_frame::DecodeResult frame_detail;
                auto st = protocol::ofdm_frame::decodeStatus(
                    soft_bits, rate, cw_count, active_lifting_z, session_peer, session_local,
                    session_known, &frame_detail);
                LOG_MODEM(DEBUG, "[%s] OFDM turbo decode: %s, session peer=0x%06X local=0x%06X "
                          "known=%d, rate=%s cw=%d z=%d, %zu soft bits, %d iterations",
                          log_prefix_.c_str(), st.allSuccess() ? "OK" : "FAILED",
                          session_peer & 0xFFFFFFu, session_local & 0xFFFFFFu, session_known ? 1 : 0,
                          codeRateToString(rate), cw_count, active_lifting_z, soft_bits.size(),
                          frame_detail.iterations);
                last_turbo_position_index_ = -1;
                last_turbo_position_count_ = 0;
                if (frame_detail.ok && frame_detail.compact && frame_detail.position.known()) {
                    last_turbo_position_index_ = frame_detail.position.index;
                    last_turbo_position_count_ = frame_detail.position.count;
                }
                const Bytes& hard_info = frame_detail.hard_info;
                // Whole-frame chase combining. FRESH decode first (above), so a stored
                // history can never block a decode the fresh reception manages alone.
                const size_t air_bits =
                    static_cast<size_t>(v2::sanitizeFixedFrameCodewords(cw_count)) * 24u *
                    static_cast<size_t>(active_lifting_z);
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
                if (session_known && (!st.allSuccess() || frame_detail.compact)) {
                    if (const auto ch = protocol::ofdm_frame::parseHeader(
                            hard_info, rate, cw_count, active_lifting_z, session_peer,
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
                ki.lifting_z = active_lifting_z;
                ki.modulation = current_modulation_;
                ki.channel_interleave = false;
                ki.physical_burst_end = (kh->flags & v2::Flags::PHYSICAL_BURST_END) != 0;
                ki.waveform_mode = static_cast<int>(mode_);
                ki.ofdm_data_carriers = ofdm_data_carriers_;
                ki.header_crc = kh->hcrc;
                const auto key = fec::SoftCombineBuffer::makeKey(ki);
                if (st.allSuccess()) {
                    harq_buffer_->drop(key);
                    return st;
                }
                constexpr auto kTurboHarqSameReceptionMs = std::chrono::milliseconds(3000);
                const auto now = std::chrono::steady_clock::now();
                if (key == turbo_harq_last_key_ &&
                    now - turbo_harq_last_time_ < kTurboHarqSameReceptionMs) {
                    return st;  // same reception (timing retry) — never self-combine
                }
                turbo_harq_last_key_ = key;
                turbo_harq_last_time_ = now;
                std::vector<float> fresh(soft_bits.begin(),
                                         soft_bits.begin() + static_cast<std::ptrdiff_t>(air_bits));
                std::vector<float> combined;
                const int attempts = harq_buffer_->combine(key, fresh, combined);
                if (attempts > 1) {
                    protocol::ofdm_frame::DecodeResult detail2;
                    auto st2 = protocol::ofdm_frame::decodeStatus(
                        combined, rate, cw_count, active_lifting_z, session_peer, session_local,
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
            fec::SoftCombineBuffer::Key harq_key;
            fec::SoftCombineBuffer::Key* harq_key_ptr = nullptr;
            fec::SoftCombineBuffer* harq_buffer = nullptr;
            harq_key_intentionally_ineligible = false;
            // Only count when HARQ is actually wanted (buffer enabled).
            // A "failed key build" only matters if HARQ would otherwise
            // have engaged — counting when HARQ is off would make every
            // MC-DPSK or non-fixed-frame decode look like a HARQ miss.
            const bool harq_active = harq_buffer_ && harq_buffer_->enabled();
            if (buildHarqKey(cw_count, harq_key)) {
                harq_key_ptr = &harq_key;
                harq_buffer = harq_buffer_;
                if (harq_active) {
                    ultra::timing::globalDecoderProfile()
                        .harq_key_build_success.fetch_add(
                            1, std::memory_order_relaxed);
                }
            } else if (harq_active && !harq_key_intentionally_ineligible) {
                // HARQ misses every frame whose
                // first-attempt CW0 fails. Count these so we can
                // measure whether a session-context fallback key
                // would actually move the needle.
                ultra::timing::globalDecoderProfile()
                    .harq_key_build_failed.fetch_add(
                        1, std::memory_order_relaxed);
            }
            return v2::decodeFixedFrame(soft_bits, rate, cw_count,
                                        apply_channel_deinterleave, bps,
                                        harq_buffer, harq_key_ptr, active_lifting_z);
        };
        auto cw_status = decodeFixed(decode_cw_count);


        auto headerCwCount = [](const v2::CodewordStatus& status) -> int {
            if (status.decoded.empty() || status.data.empty() ||
                !status.decoded[0] || status.data[0].empty()) {
                return 0;
            }

            auto hdr = v2::parseHeader(status.data[0]);
            if (hdr.valid && !hdr.is_control && isFixedFrameCwCount(hdr.total_cw)) {
                return hdr.total_cw;
            }
            return 0;
        };

        const int header_cw_count = headerCwCount(cw_status);
        if (header_cw_count > 0 && header_cw_count != decode_cw_count) {
            const size_t header_frame_bits =
                static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(
                    header_cw_count, active_codeword_bits));
            if (soft_bits.size() >= header_frame_bits) {
                LOG_MODEM(INFO, "[%s] Fixed-frame header says %d CWs; retrying decode (was %d)",
                          log_prefix_.c_str(), header_cw_count, decode_cw_count);
                decode_cw_count = header_cw_count;
                cw_status = decodeFixed(decode_cw_count);
            }
        }
        // chi ~ Exp(1) under H0 (no aligned frame): P(chi >= T) = e^-T. T = ln(1e3)
        // => 1e-3 chance of calling noise a real frame (a probability constant).
        constexpr float kFrameEvidenceChi = 6.9077553f;  // ln(1000)
        // A DATA frame outside a burst group has no descriptor to declare its rate: the sender
        // codes a lone frame at the lowest rate on the session's pilot grid that holds it
        // (INV-LONE-RATE-001). Same soft bits, so decode them at each of those rates, but only
        // when the LTS says a frame is really there (no extra decodes on noise).
        if (turbo_data_fec && !cw_status.allSuccess() && connected_ &&
            burst_logical_index_ < 0 && mode_ == protocol::WaveformMode::OFDM_CHIRP &&
            waveform_ && waveform_->getLastLTSPairChi() >= kFrameEvidenceChi) {
            const CodeRate session_rate = rate;
            for (CodeRate lone_rate :
                 ofdm_link_adaptation::sameGridLowerRates(current_modulation_, session_rate)) {
                rate = lone_rate;
                auto lone_status = decodeFixed(decode_cw_count);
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
        copyCodewordDiagnostics(result, cw_status);
        if (turbo_data_fec && !cw_status.allSuccess() && waveform_) {
            result.frame_evidence = waveform_->getLastLTSPairChi() >= kFrameEvidenceChi;
        }

        // Record duration into failed_4cw_after_peek if this attempt failed.
        // Note: this duration also counts inside decode_fixed_frame_total
        // (and ldpc_cw_total inside that) — it's an approximate subset.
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
            result.frame_data = cw_status.reassemble();
            if (turbo_data_fec && last_turbo_position_count_ > 0) {
                // A compact frame's place in its physical turn (INV-OFDM-FRAME-001).
                result.physical_index = last_turbo_position_index_;
                result.physical_count = last_turbo_position_count_;
            }

            if (result.frame_data.empty()) {
                // LDPC said all CWs were OK but reassemble failed — likely LDPC false positive
                result.success = false;
                LOG_MODEM(WARN, "[%s] Frame deinterleave: %d/%zu CWs OK but reassemble FAILED (LDPC false positive?)",
                          log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size());
            } else {
                // Parse header to get frame type
                if (result.frame_data.size() >= 3) {
                    result.frame_type = static_cast<v2::FrameType>(result.frame_data[2]);
                }

                // ULTRA_ITERATIVE_CHEST (default OFF): this frame is now VERIFIED —
                // every codeword satisfied its LDPC parity check AND the frame CRC
                // deserialised (decodeFixedFrame's own false-positive block nulls
                // decoded[] otherwise, and reassemble() returns empty on a bad
                // header). So we know EXACTLY what the transmitter sent, and
                // re-running the production encoder on the reassembled bytes
                // reproduces its air stream bit-for-bit: encodeFixedFrame pads to
                // the same length with the same deterministic PRBS, so no pad
                // bookkeeping is needed. Anything less than all-CWs-good is
                // deliberately NOT fed back — a partially decoded frame determines
                // ZERO 16QAM carriers anyway (FrameInterleaver spreads each carrier
                // across all four codewords), and an unverified codeword is
                // confident poison for the estimate.
                if (data_aided_chest_enabled_ && burst_logical_index_ >= 0 &&
                    !cw_status.usedAnyPerturbation()) {
                    constexpr int ldpc_z_da = 27;
                    result.data_aided_air_bytes = turbo_data_fec
                        ? v2::encodeTurboFixedFrame(result.frame_data, rate,
                                                    decode_cw_count, ldpc_z_da)
                        : v2::encodeFixedFrame(result.frame_data, rate, decode_cw_count,
                                               apply_channel_deinterleave, bps, ldpc_z_da);
                }
            }

            LOG_MODEM(INFO, "[%s] Frame deinterleave decode SUCCESS (%d/%zu CWs, data=%zu bytes)",
                      log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size(),
                      result.frame_data.size());
            return result;
        } else {
            LOG_MODEM(DEBUG, "[%s] Frame deinterleave decode FAILED (%d/%zu CWs)",
                      log_prefix_.c_str(), result.codewords_ok, cw_status.decoded.size());

            // Step 2b: If frame deinterleave failed, check if it's a 1-CW control frame
            // Catches ACK frames that were escalated to fixed-frame decode by a failed peek
            // Try R1/4 first (control frames hardened), then code_rate_ fallback
            {
                auto trySalvage = [&](CodeRate sr) -> bool {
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
                };

                if (trySalvage(CodeRate::R1_4))
                    return result;
                if (rate != CodeRate::R1_4 && trySalvage(rate))
                    return result;
            }
        }
    }

    // Step 3: Legacy decode path (non-interleaved multi-CW frames)
    // This handles old-format frames or when frame interleaving is disabled
    if (ok0 && data0.size() >= 2 && data0[0] == 0x55 && data0[1] == 0x4C) {
        if (data0.size() > bytes_per_cw) data0.resize(bytes_per_cw);
        result.codewords_ok = 1;

        auto hdr = v2::parseHeader(data0);
        if (!hdr.valid) return result;

        result.frame_type = hdr.type;
        int total_cw = hdr.total_cw;
        int avail_cw = static_cast<int>(soft_bits.size() / LDPC_BLOCK);
        const bool variable_ofdm_frame =
            is_ofdm && total_cw > v2::kMaxFixedFrameCodewords;

        if (avail_cw < total_cw) {
            result.frame_data = data0;
            return result;
        }

        v2::CodewordStatus cw_status;
        cw_status.decoded.resize(total_cw, false);
        cw_status.data.resize(total_cw);
        cw_status.decoded[0] = true;
        cw_status.data[0] = data0;

        for (int i = 1; i < total_cw; i++) {
            size_t off = i * LDPC_BLOCK;
            std::vector<float> bits(soft_bits.begin() + off, soft_bits.begin() + off + LDPC_BLOCK);
            if (!variable_ofdm_frame) {
                bits = deinterleave_cw(bits);
            }

            auto [ok, data] = frame_decoder_.codec_->decode(bits);
            if (ok && data.size() >= bytes_per_cw) {
                data.resize(bytes_per_cw);
                cw_status.decoded[i] = true;
                cw_status.data[i] = data;
                result.codewords_ok++;
            } else {
                result.codewords_failed++;
            }
        }

        if (cw_status.allSuccess()) {
            result.success = true;
            result.frame_data = cw_status.reassemble();
        }
    }

    return result;
}

} // namespace gui
} // namespace ultra
