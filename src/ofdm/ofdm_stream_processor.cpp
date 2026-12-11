// OFDM demodulator public interface and stream processing

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>
#include "ultra/ofdm.hpp"
#include "cpe_cfo.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "ultra/timing_profiler.hpp"
#include "demodulator_impl.hpp"
#include "demodulator_constants.hpp"
#include "genie_tx_capture.hpp"
#include "effective_snr.hpp"

namespace ultra {

using namespace demod_constants;

namespace {
void clearPerCarrierEvm(std::vector<double>& dd, std::vector<double>& ee, std::vector<double>& de,
                        std::vector<uint32_t>& used, std::vector<uint32_t>& cells) {
    std::fill(dd.begin(), dd.end(), 0.0);
    std::fill(ee.begin(), ee.end(), 0.0);
    std::fill(de.begin(), de.end(), 0.0);
    std::fill(used.begin(), used.end(), 0u);
    std::fill(cells.begin(), cells.end(), 0u);
}
}  // namespace

void OFDMDemodulator::Impl::beginEvmSnrFrame() {
    evm_dd_accum_ = 0.0;
    evm_ee_accum_ = 0.0;
    evm_de_accum_ = 0.0;
    evm_carrier_count_ = 0;
    last_evm_snr_valid_ = false;
    last_evm_snr_db_ = 0.0f;
    last_evm_carrier_count_ = 0;
    clearPerCarrierEvm(evm_pc_dd_, evm_pc_ee_, evm_pc_de_, evm_pc_used_, evm_pc_cells_);
    last_frame_carriers_ = {};
}

void OFDMDemodulator::Impl::finalizeAndResetEvmSnr() {
    // Radio-agnostic decision-directed EVM SNR: finalize THIS pass's
    // gain-corrected EVM (S_dd, S_ee, S_de) before its caller can publish frame
    // metrics.  Finalizing frame j when frame j+1 begins would make the log one
    // frame late and leave the group tail unfinalized at callback.
    if (evm_carrier_count_ > 0) {
        last_evm_snr_db_ = currentEvmSnrDb();
        last_evm_snr_valid_ = true;
        last_evm_carrier_count_ = evm_carrier_count_;
        LOG_DEMOD(INFO, "EVM SNR estimate: %.1f dB (decision-directed, %zu carriers)",
                  last_evm_snr_db_, evm_carrier_count_);
        // The multi-carrier effective SNR of the same cells (effective_snr.hpp): each carrier's
        // gain-corrected reading, weighted by the fraction of its cells that were usable.
        std::vector<CarrierReading> carriers;
        carriers.reserve(64);
        for (size_t b = 0; b < evm_pc_cells_.size(); ++b) {
            if (evm_pc_cells_[b] == 0) continue;
            CarrierReading c;
            if (evm_pc_used_[b] >= 2 && evm_pc_ee_[b] > 0.0) {
                const double noise =
                    evm_pc_dd_[b] - (evm_pc_de_[b] * evm_pc_de_[b]) / evm_pc_ee_[b];
                c.reading_db = noise > 0.0 ? 10.0 * std::log10(evm_pc_dd_[b] / noise) : 60.0;
                c.weight = static_cast<double>(evm_pc_used_[b]) / evm_pc_cells_[b];
            }
            carriers.push_back(c);
        }
        const auto eff = effective_snr::effectiveSnrsDb(evm_frame_mod_, carriers);
        bool any = false;
        for (const float e : eff) any = any || std::isfinite(e);
        last_frame_carriers_ = {};
        if (any) {
            last_frame_carriers_.frame_mod = evm_frame_mod_;
            last_frame_carriers_.carriers = carriers;
            LOG_DEMOD(INFO,
                      "EVM effective SNR (%zu carriers): QPSK %.1f 8PSK %.1f 16QAM %.1f 32QAM %.1f "
                      "64QAM %.1f dB true (pooled reading %.1f = true %.1f, %s)",
                      carriers.size(), eff[0], eff[1], eff[2], eff[3], eff[4], last_evm_snr_db_,
                      effective_snr::trueSnrAtReadingDb(evm_frame_mod_, last_evm_snr_db_),
                      modulationToString(evm_frame_mod_));
        }
    }
    clearPerCarrierEvm(evm_pc_dd_, evm_pc_ee_, evm_pc_de_, evm_pc_used_, evm_pc_cells_);
    evm_dd_accum_ = 0.0;
    evm_ee_accum_ = 0.0;
    evm_de_accum_ = 0.0;
    evm_carrier_count_ = 0;
}

// =============================================================================
// PUBLIC INTERFACE
// =============================================================================

OFDMDemodulator::OFDMDemodulator(const ModemConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

OFDMDemodulator::~OFDMDemodulator() = default;

std::vector<float> OFDMDemodulator::getSoftBits() {
    LOG_DEMOD(DEBUG, "getSoftBits: buffer has %zu soft bits", impl_->soft_bits.size());

    if (g_log_level >= LogLevel::TRACE && g_log_categories.demod && impl_->soft_bits.size() >= 24) {
        char buf[256];
        int pos = 0;
        for (size_t i = 0; i < 24 && pos < 240; ++i) {
            int bit = (impl_->soft_bits[i] < 0) ? 1 : 0;
            pos += snprintf(buf + pos, sizeof(buf) - pos, "%+.1f(%d) ", impl_->soft_bits[i], bit);
            if ((i + 1) % 6 == 0) pos += snprintf(buf + pos, sizeof(buf) - pos, "| ");
        }
        LOG_DEMOD(TRACE, "First 24 LLRs: %s", buf);
    }

    // Return one full codeword's worth (active_ldpc_block_size).
    const size_t block = impl_->active_ldpc_block_size;
    if (impl_->soft_bits.size() <= block) {
        auto bits = std::move(impl_->soft_bits);
        impl_->soft_bits.clear();
        return bits;
    } else {
        std::vector<float> bits(impl_->soft_bits.begin(),
                                impl_->soft_bits.begin() + block);
        impl_->soft_bits.erase(impl_->soft_bits.begin(),
                               impl_->soft_bits.begin() + block);
        return bits;
    }
}

size_t OFDMDemodulator::getActiveLDPCBlockSize() const {
    return impl_->active_ldpc_block_size;
}

float OFDMDemodulator::getEstimatedSNR() const {
    return 10.0f * std::log10(impl_->estimated_snr_linear);
}

bool OFDMDemodulator::hasLastOFDMBroadbandSNREstimate() const {
    return impl_->last_snr_db_estimate_valid;
}

float OFDMDemodulator::getLastOFDMBroadbandSNREstimate() const {
    return impl_->last_snr_db_estimate;
}

bool OFDMDemodulator::frameLtsSnrDb(float& db, float& sd_db) const {
    if (!impl_->lts_frame_reading_valid) return false;
    db = impl_->lts_frame_reading_db;
    sd_db = impl_->lts_frame_reading_sd_db;
    return true;
}

bool OFDMDemodulator::frameLtsSpanPower(double& power, size_t& outputs) const {
    if (!impl_->lts_span_power_valid) return false;
    power = impl_->lts_span_power;
    outputs = impl_->lts_span_outputs;
    return true;
}

bool OFDMDemodulator::takeFrameCarriers(FrameCarrierReadings& out) {
    if (!impl_->last_frame_carriers_.measured()) {
        return false;
    }
    out = std::move(impl_->last_frame_carriers_);
    impl_->last_frame_carriers_ = {};
    return true;
}

bool OFDMDemodulator::takeEvmSnr(float& evm_snr_db, size_t& carrier_count) {
    if (!impl_->last_evm_snr_valid_) {
        return false;
    }
    evm_snr_db = impl_->last_evm_snr_db_;
    carrier_count = impl_->last_evm_carrier_count_;
    impl_->last_evm_snr_valid_ = false;
    return true;
}

float OFDMDemodulator::getFrequencyOffset() const {
    return impl_->freq_offset_hz;
}

float OFDMDemodulator::getLastTimingOffsetSamples() const {
    return impl_->timing_offset_samples;
}

float OFDMDemodulator::getFadingIndex() const {
    return impl_->public_fading_index;
}

uint64_t OFDMDemodulator::getLastLtsPowers(ofdm::fading_index::LtsPowers& out) const {
    if (impl_->last_lts_powers_serial == 0) return 0;
    out = impl_->last_lts_powers;
    return impl_->last_lts_powers_serial;
}

float OFDMDemodulator::getLastPilotFrequencyCV() const {
    return impl_->last_pilot_frequency_cv;
}

float OFDMDemodulator::getLastPilotTemporalAutocov() const {
    return impl_->last_pilot_temporal_autocov;
}

float OFDMDemodulator::getLastPilotTemporalCV() const {
    return impl_->last_pilot_temporal_cv;
}

float OFDMDemodulator::getLastPilotSymbolMeanCV() const {
    return impl_->last_pilot_symbol_mean_cv;
}

void OFDMDemodulator::setWienerChannelParams(float doppler_hz, float delay_spread_s) {
    // Sanity-bound (Doppler below 10 Hz, delay spread below 10 ms); ignore implausible values.
    if (doppler_hz > 0.0f && doppler_hz < 10.0f &&
        delay_spread_s > 0.0f && delay_spread_s < 0.01f) {
        impl_->wiener_doppler_hz_override_ = doppler_hz;
        impl_->wiener_delay_spread_s_override_ = delay_spread_s;
        impl_->wiener_params_override_active_ = true;
    }
}


float OFDMDemodulator::getLastLTSSignalPower() const {
    return impl_->last_lts_signal_power;
}

float OFDMDemodulator::getLastLTSChannelMagnitude() const {
    return impl_->last_lts_channel_magnitude;
}

float OFDMDemodulator::getLastLTSPairChi() const {
    return impl_->last_lts_pair_chi;
}

float OFDMDemodulator::getLastLTSResidualCFOHz() const {
    return impl_->last_lts_residual_cfo_hz;
}

cpe_cfo::FrameMeasurement OFDMDemodulator::getFrameCfoMeasurement() const {
    const double ts = static_cast<double>(impl_->config.getSymbolDuration()) /
                      static_cast<double>(impl_->config.sample_rate);
    cpe_cfo::FrameMeasurement m;
    m.cpe = cpe_cfo::fromTrajectory(impl_->cpe_trajectory, ts);
    m.lts_sigma_hz = impl_->last_lts_residual_sigma_hz;
    m.lts_step_cfo_hz = impl_->last_lts_step_cfo_hz;
    return m;
}

void OFDMDemodulator::setRXCarrierErasureEnabled(bool enabled) {
    impl_->rx_carrier_erasure_enabled_ = enabled;
}

void OFDMDemodulator::setCfoPriorSigmaHz(double sigma_hz) {
    impl_->cfo_prior_sigma_hz = (sigma_hz >= 0.0) ? sigma_hz : 0.0;
}

void OFDMDemodulator::setFrequencyOffset(float cfo_hz) {
    LOG_DEMOD(INFO, "setFrequencyOffset: CFO=%.2f Hz (was %.2f Hz)", cfo_hz, impl_->freq_offset_hz);
    impl_->freq_offset_hz = cfo_hz;
    // Reset correction phase so it starts from 0 with the new offset
    impl_->freq_correction_phase = 0.0f;
    // Mark that CFO was explicitly provided (e.g., from chirp detection)
    // This tells processPresynced() to trust this value instead of re-estimating
    impl_->chirp_cfo_estimated = true;
}

void OFDMDemodulator::setFrequencyOffsetWithPhase(float cfo_hz, float initial_phase_rad) {
    LOG_DEMOD(INFO, "setFrequencyOffsetWithPhase: CFO=%.2f Hz, initial_phase=%.1f° (was CFO=%.2f Hz)",
              cfo_hz, initial_phase_rad * 180.0f / M_PI, impl_->freq_offset_hz);
    impl_->freq_offset_hz = cfo_hz;
    // Set initial correction phase to match accumulated CFO phase at this point
    impl_->freq_correction_phase = initial_phase_rad;
    // Mark that CFO was explicitly provided
    impl_->chirp_cfo_estimated = true;
}

Symbol OFDMDemodulator::getConstellationSymbols() const {
    std::lock_guard<std::mutex> lock(impl_->constellation_mutex);
    return impl_->constellation_symbols;
}

Modulation OFDMDemodulator::getConstellationModulation() const {
    std::lock_guard<std::mutex> lock(impl_->constellation_mutex);
    return impl_->constellation_mod_;
}

bool OFDMDemodulator::isSynced() const {
    return impl_->state.load() == Impl::State::SYNCED;
}

bool OFDMDemodulator::hasPendingData() const {
    if (impl_->state.load() != Impl::State::SYNCED) {
        return false;
    }
    if (!impl_->soft_bits.empty()) {
        return true;
    }
    return impl_->rx_buffer.size() >= impl_->symbol_samples;
}

bool OFDMDemodulator::processPresynced(SampleSpan samples, int training_symbols) {
    // Process samples after external sync (chirp preamble)
    //
    // ROBUST ACQUISITION SEQUENCE:
    // 1. First 'training_symbols' are known LTS sequence - use for channel estimation
    // 2. Remaining symbols are data - demodulate them
    //
    // This mirrors the Schmidl-Cox approach: LTS for channel est, then data.
    // The chirp replaces STS for more robust timing sync at low SNR.

    // This call owns exactly one physical-frame EVM observation.  Invalidate
    // the prior pass before every exit, including the too-short-input path.
    impl_->beginEvmSnrFrame();
    impl_->lts_frame_reading_valid = false;  // and one LTS reading, the same way
    impl_->lts_span_power_valid = false;
    if (samples.size() < impl_->symbol_samples) {
        return false;
    }

    resetFrameState();

    const float* ptr = samples.data();
    size_t remaining = samples.size();

    selectCoarseCfo(ptr, training_symbols);

    if (!estimateChannelFromTraining(ptr, remaining, training_symbols)) {
        return false;
    }

    LOG_SYNC(INFO, "processPresynced: skipped %d training symbols, %zu samples remaining",
             training_symbols, remaining);

    publishPresyncedPassContext(samples, training_symbols, remaining);

    demodulateDataSymbols(ptr, remaining);

    logFirstCodewordLlrStats();

    LOG_DEMOD(DEBUG, "OFDM processPresynced: %d symbols, %zu soft bits, need %d",
              impl_->synced_symbol_count.load(), impl_->soft_bits.size(), impl_->active_ldpc_block_size);

    const bool ready = impl_->soft_bits.size() >= impl_->active_ldpc_block_size;
    if (ready) {
        // Publish only after the last data symbol in this physical frame has
        // contributed.  A non-ready pass remains invalid (fail closed).
        impl_->finalizeAndResetEvmSnr();
    } else {
        impl_->beginEvmSnrFrame();
    }
    return ready;
}

// A new frame's demodulator state: soft bits, buffers, channel estimate, SNR, pilot and Wiener
// history, constellation. The pre-set CFO and its phase are kept. Leaves the demodulator SYNCED.
void OFDMDemodulator::resetFrameState() {
    // Reset state but preserve config
    impl_->soft_bits.clear();
    impl_->rx_buffer.clear();
    impl_->synced_symbol_count.store(0);
    impl_->mixer.reset();

    // Reset channel estimate to unity
    std::fill(impl_->channel_estimate.begin(), impl_->channel_estimate.end(), Complex(1, 0));
    impl_->snr_symbol_count = 0;
    impl_->estimated_snr_linear = 1.0f;
    impl_->last_snr_db_estimate_valid = false;
    impl_->lts_frame_reading_valid = false;
    impl_->lts_span_power_valid = false;
    impl_->last_snr_db_estimate = 0.0f;
    impl_->noise_variance = 0.1f;
    impl_->resetPilotFadingStats();

    // Preserve pre-set CFO and phase (e.g., from chirp-based estimation)
    // If CFO was explicitly set via setFrequencyOffsetWithPhase(), the phase
    // contains the accumulated CFO phase at processing start - DON'T reset it!
    // impl_->freq_offset_hz = 0.0f;  // KEEP the pre-set value!
    // impl_->freq_correction_phase = 0.0f;  // KEEP the pre-set value if explicitly set!
    LOG_SYNC(INFO, "processPresynced: pre-set CFO=%.2f Hz, initial_phase=%.1f°",
             impl_->freq_offset_hz, impl_->freq_correction_phase * 180.0f / M_PI);
    impl_->prev_pilot_phases.clear();
    impl_->prev_pilot_logical_indices.clear();


    impl_->carrier_erasure_flags_.clear();
    impl_->carrier_eq_mag_ema_.clear();
    impl_->resetMeasuredResidual();
    impl_->carrier_eq_mag_var_.clear();
    // Every frame starts its Wiener history from its own LTS (seeded at symbol -1 of this
    // frame's time axis, the frame-relative data-symbol index).
    impl_->resetWienerPilotHistory();
    impl_->current_data_symbol_index_ = 0;
    impl_->carrier_phase_initialized = false;
    impl_->carrier_phase_correction = Complex(1, 0);
    impl_->constellation_air_bit_index_ = 0;
    impl_->constellation_valid_air_bits_ = static_cast<size_t>(-1);
    impl_->constellation_capacity_air_bits_ = 0;

    // Clear constellation symbols so we only show the current frame's data
    {
        std::lock_guard<std::mutex> lock(impl_->constellation_mutex);
        impl_->constellation_symbols.clear();
    }

    // Set state to SYNCED
    impl_->state.store(Impl::State::SYNCED);
}

// The frame's coarse CFO, before the LTS residual correction.
void OFDMDemodulator::selectCoarseCfo(const float* ptr, int training_symbols) {
    // === PHASE 1a: CFO handling ===
    // If chirp-based CFO was provided, TRUST it completely.
    // The training symbol correlation doesn't work well because:
    // 1. Training symbols are identical in freq domain but not time domain
    // 2. Mixer phase advancement between symbols causes spurious phase
    //
    // The second stage is the LTS residual-CFO correction applied after this coarse value
    // (src/ofdm/lts_cfo_update.hpp; the whole chain in docs/CFO_CORRECTION_FLOW.md).
    if (impl_->chirp_cfo_estimated) {
        LOG_SYNC(INFO, "Using chirp CFO: %.1f Hz (trusted)", impl_->freq_offset_hz);
    } else if (training_symbols >= 2 && std::abs(impl_->freq_offset_hz) < 0.1f) {
        // No chirp CFO available - try training estimation (may be inaccurate)
        float cfo = impl_->estimateCFOFromTraining(ptr, training_symbols, 0.0f);
        impl_->freq_offset_hz = cfo;
        LOG_SYNC(INFO, "CFO from training: %.1f Hz (no chirp available)", cfo);
    } else {
        LOG_SYNC(INFO, "Using pre-set CFO: %.1f Hz", impl_->freq_offset_hz);
    }
}

// The frame's initial channel estimate from its LTS training symbols, which it consumes from
// ptr / remaining. False when the input is shorter than the training alone.
bool OFDMDemodulator::estimateChannelFromTraining(const float*& ptr, size_t& remaining,
                                                  int training_symbols) {
    // === PHASE 1b: Process training symbols for channel estimation ===
    // The LTS gives the frame's initial per-carrier channel estimate (on fading channels
    // different carriers experience different attenuation).
    //
    // estimateChannelFromLTS uses toBaseband() which advances the mixer,
    // so we don't need to advance it separately here.
    if (training_symbols > 0) {
        size_t training_samples_count = training_symbols * impl_->symbol_samples;

        // Bounds check: a too-short input would underflow `remaining` (size_t)
        // when we subtract training_samples_count below, leading to a billion-
        // sample vector::insert and a std::length_error crash. Seen on real
        // hardware with small SDL2 audio buffers when a partial chirp lock
        // produced LTS estimates with NaN/inf values and a 1509-sample input.
        if (training_samples_count > remaining) {
            LOG_DEMOD(WARN,
                "processPresynced: short input — got %zu samples but training "
                "alone needs %zu; aborting",
                remaining, training_samples_count);
            return false;
        }

        // Use training symbols for channel estimation (this advances the mixer)
        {
            timing::ScopedTimer _profile_(timing::globalDecoderProfile().lts_channel_estimate);
            impl_->estimateChannelFromLTS(ptr, training_symbols);
        }

        ptr += training_samples_count;
        remaining -= training_samples_count;
        impl_->synced_symbol_count = training_symbols;
    }
    return true;
}

void OFDMDemodulator::publishPresyncedPassContext(SampleSpan samples, int training_symbols,
                                                  size_t remaining) {
    // DIAGNOSTIC (genie / ULTRA_EQ_TRACE): publish the absolute sample identity of the
    // symbols this pass is about to equalize. abs_train was set by the waveform; the
    // stride and the training skip are only known here. Written only when a diagnostic
    // consumer is armed — inert in production.
    if (ultra::genie::passContextNeeded()) {
        auto& pc = ultra::genie::passContext();
        pc.symbol_samples = impl_->symbol_samples;
        pc.training_symbols = training_symbols;
        pc.presynced = true;
        auto& tr = ultra::genie::eqTrace();
        if (tr.enabled) {
            std::fprintf(stderr,
                         "[eqtrace] --- PASS %ld site=%-14s presynced in=%zu training=%d "
                         "data_syms=%zu sym_samples=%zu abs_train=%zu ldpc_block=%zu mod=%d\n",
                         ++tr.pass, tr.site, samples.size(), training_symbols,
                         remaining / impl_->symbol_samples, impl_->symbol_samples,
                         pc.abs_train, impl_->active_ldpc_block_size,
                         static_cast<int>(impl_->config.modulation));
        }
    }
}

// Every complete data symbol: pilot tracking, equalization, soft demapping into soft_bits. The
// incomplete tail stays in rx_buffer.
void OFDMDemodulator::demodulateDataSymbols(const float* ptr, size_t remaining) {
    // === PHASE 2: Process data symbols ===
    LOG_DEMOD(DEBUG, "DATA phase: first_sample=%.6f, remaining=%zu", *ptr, remaining);
    size_t data_offset = 0;
    size_t data_symbol_index = 0;
    const size_t complete_data_symbols = remaining / impl_->symbol_samples;
    const size_t bits_per_symbol =
        impl_->data_carrier_indices.size() *
        static_cast<size_t>(getBitsPerSymbol(impl_->config.modulation));
    impl_->constellation_air_bit_index_ = 0;
    impl_->constellation_capacity_air_bits_ = complete_data_symbols * bits_per_symbol;
    impl_->constellation_valid_air_bits_ =
        (bits_per_symbol > 0)
            ? (impl_->constellation_capacity_air_bits_ / impl_->active_ldpc_block_size) * impl_->active_ldpc_block_size
            : 0;

    impl_->prefillWienerPilots(ptr, complete_data_symbols);
    while (remaining - data_offset >= impl_->symbol_samples) {
        timing::ScopedTimer _profile_(timing::globalDecoderProfile().data_symbol_loop);

        impl_->current_data_symbol_index_ = data_symbol_index;
        impl_->activateCarrierPattern(data_symbol_index);

        SampleSpan sym_samples(ptr + data_offset, impl_->symbol_samples);
        const auto& bb = impl_->toBaseband(sym_samples);
        const auto& fd = impl_->extractSymbol(bb, 0);

        // Per-symbol pilot tracking: update the channel estimate (magnitude and phase)
        // from the pilot observations (OFDM is coherent-only).
        if (!impl_->pilot_carrier_indices.empty()) {
            impl_->updateChannelEstimate(fd);
        }
        const auto& eq = impl_->equalize(fd);
        impl_->demodulateSymbol(eq, impl_->config.modulation);

        data_offset += impl_->symbol_samples;
        ++data_symbol_index;
        ++impl_->synced_symbol_count;
    }

    if (data_offset < remaining) {
        impl_->rx_buffer.assign(ptr + data_offset, ptr + remaining);
    } else {
        impl_->rx_buffer.clear();
    }
}

// Debug: count positive vs negative soft bits to check for all-zero demod issue
void OFDMDemodulator::logFirstCodewordLlrStats() const {
    int pos_count = 0, neg_count = 0, zero_count = 0;
    float min_abs = 999, max_abs = 0;
    for (size_t i = 0; i < std::min(impl_->soft_bits.size(), size_t(648)); i++) {
        float v = impl_->soft_bits[i];
        if (v > 0.1f) pos_count++;
        else if (v < -0.1f) neg_count++;
        else zero_count++;
        float av = std::abs(v);
        if (av < min_abs) min_abs = av;
        if (av > max_abs) max_abs = av;
    }
    LOG_SYNC(INFO, "processPresynced: %d symbols, %zu soft bits. CW0 stats: pos=%d neg=%d zero=%d min_abs=%.2f max_abs=%.2f first8=[%.1f %.1f %.1f %.1f %.1f %.1f %.1f %.1f]",
             impl_->synced_symbol_count.load(), impl_->soft_bits.size(),
             pos_count, neg_count, zero_count, min_abs, max_abs,
             impl_->soft_bits.size() > 0 ? impl_->soft_bits[0] : 0,
             impl_->soft_bits.size() > 1 ? impl_->soft_bits[1] : 0,
             impl_->soft_bits.size() > 2 ? impl_->soft_bits[2] : 0,
             impl_->soft_bits.size() > 3 ? impl_->soft_bits[3] : 0,
             impl_->soft_bits.size() > 4 ? impl_->soft_bits[4] : 0,
             impl_->soft_bits.size() > 5 ? impl_->soft_bits[5] : 0,
             impl_->soft_bits.size() > 6 ? impl_->soft_bits[6] : 0,
             impl_->soft_bits.size() > 7 ? impl_->soft_bits[7] : 0);
}

void OFDMDemodulator::reset() {
    impl_->state.store(Impl::State::SEARCHING);
    impl_->synced_symbol_count.store(0);
    impl_->rx_buffer.clear();
    impl_->soft_bits.clear();
    std::fill(impl_->channel_estimate.begin(), impl_->channel_estimate.end(), Complex(1, 0));
    impl_->snr_symbol_count = 0;
    impl_->estimated_snr_linear = 1.0f;
    impl_->last_snr_db_estimate_valid = false;
    impl_->lts_frame_reading_valid = false;
    impl_->lts_span_power_valid = false;
    impl_->last_snr_db_estimate = 0.0f;
    impl_->beginEvmSnrFrame();  // fresh connection: drop any stale/partial EVM SNR
    impl_->noise_variance = 0.1f;
    impl_->resetPilotFadingStats();
    impl_->last_lts_signal_power = 1.0f;
    impl_->last_lts_channel_magnitude = 1.0f;
    impl_->last_lts_residual_cfo_hz = 0.0f;
    impl_->last_lts_pair_chi = 0.0f;
    impl_->last_lts_step_cfo_hz = std::numeric_limits<double>::quiet_NaN();

    impl_->freq_offset_hz = 0.0f;
    impl_->freq_correction_phase = 0.0f;
    impl_->chirp_cfo_estimated = false;
    impl_->prev_pilot_phases.clear();
    impl_->prev_pilot_logical_indices.clear();

    // Reset mixer phase - critical for OFDM_CHIRP which calls reset() between frames
    impl_->mixer.reset();
    impl_->carrier_erasure_flags_.clear();
    impl_->carrier_eq_mag_ema_.clear();
    impl_->resetMeasuredResidual();
    impl_->carrier_eq_mag_var_.clear();
    impl_->resetWienerPilotHistory();
    impl_->current_data_symbol_index_ = 0;
    impl_->carrier_phase_initialized = false;
    impl_->carrier_phase_correction = Complex(1, 0);
    impl_->constellation_air_bit_index_ = 0;
    impl_->constellation_valid_air_bits_ = static_cast<size_t>(-1);
    impl_->constellation_capacity_air_bits_ = 0;

}

} // namespace ultra
