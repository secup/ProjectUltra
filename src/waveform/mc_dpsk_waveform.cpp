// MCDPSKWaveform - Implementation

#include "mc_dpsk_waveform.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <cmath>

namespace ultra {

MCDPSKWaveform::MCDPSKWaveform() {
    // Default: 8 carriers for balanced performance
    config_.num_carriers = 8;
    initComponents();
}

MCDPSKWaveform::MCDPSKWaveform(int num_carriers) {
    config_.num_carriers = std::max(3, std::min(20, num_carriers));
    initComponents();
}

MCDPSKWaveform::MCDPSKWaveform(const MultiCarrierDPSKConfig& config)
    : config_(config)
{
    initComponents();
}

void MCDPSKWaveform::initComponents() {
    modulator_ = std::make_unique<MultiCarrierDPSKModulator>(config_);
    demodulator_ = std::make_unique<MultiCarrierDPSKDemodulator>(config_);
    chirp_sync_ = std::make_unique<sync::ChirpSync>(config_.getChirpConfig());

    // Keep constructor logging allocation-light for older Windows runtimes.
    // Avoid LOG_MODEM in this early constructor path on older Win10 runtimes.
    (void)config_.num_carriers;
    (void)config_.samples_per_symbol;
}

WaveformCapabilities MCDPSKWaveform::getCapabilities() const {
    WaveformCapabilities caps;
    caps.supports_cfo_correction = true;    // Via dual chirp detection
    caps.supports_doppler_correction = true; // Frequency diversity
    caps.requires_pilots = false;            // Differential modulation
    caps.supports_differential = true;
    caps.min_snr_db = -3.0f;                // Reliable threshold
    caps.max_snr_db = 15.0f;                // Above this, use OFDM
    caps.max_throughput_bps = getThroughput(CodeRate::R1_4);
    caps.preamble_duration_ms = config_.chirp_duration_ms * 2 + config_.getChirpConfig().gap_ms * 2;
    return caps;
}

void MCDPSKWaveform::configure(Modulation mod, CodeRate rate) {
    modulation_ = mod;
    code_rate_ = rate;

    // MC-DPSK always uses DQPSK internally
    // The modulation parameter affects how we interpret the throughput
    if (mod != Modulation::DQPSK && mod != Modulation::DBPSK && mod != Modulation::D8PSK &&
        !isMfskModulation(mod)) {
        LOG_MODEM(WARN, "MCDPSKWaveform: Unsupported modulation %d, using DQPSK",
                  static_cast<int>(mod));
        modulation_ = Modulation::DQPSK;
    }

    // Update demodulator if modulation changed. 16-FSK keeps the profile's geometry (sps, band)
    // and sends one of 16 tones per symbol time (MultiCarrierDPSKConfig::mfsk_tones).
    // MFSK16_FAST is the same PHY; only a compact DATA frame's length differs.
    config_.mfsk_tones = isMfskModulation(modulation_) ? 16 : 0;
    if (modulation_ == Modulation::DBPSK || isMfskModulation(modulation_)) {
        config_.bits_per_symbol = 1;
    } else if (modulation_ == Modulation::D8PSK) {
        config_.bits_per_symbol = 3;
    } else {
        config_.bits_per_symbol = 2;  // DQPSK default
    }

    // Reinitialize with new config. The decoder's noise reference for the frame in hand (the
    // burst's inter-chirp gap) survives: a receiver re-demodulating the same frame at another
    // constellation (StreamingDecoder MC-DPSK first-frame retry) must measure the same physical SNR.
    const float noise_ref_rms = demodulator_ ? demodulator_->noiseReferenceRMS() : 0.0f;
    initComponents();
    if (noise_ref_rms > 0.0f) {
        demodulator_->setNoiseReferenceRMS(noise_ref_rms);
    }
}

void MCDPSKWaveform::setFrequencyOffset(float cfo_hz) {
    cfo_hz_ = cfo_hz;
    if (demodulator_) {
        demodulator_->setCFO(cfo_hz);
    }
}

void MCDPSKWaveform::setTxFrequencyOffset(float cfo_hz) {
    // Set TX CFO in config and reinitialize
    config_.tx_cfo_hz = cfo_hz;
    initComponents();

    LOG_MODEM(INFO, "MCDPSKWaveform: TX CFO set to %.1f Hz", cfo_hz);
}

Samples MCDPSKWaveform::generatePreamble() {
    if (!modulator_) {
        return Samples();
    }
    return modulator_->generatePreamble();
}

Samples MCDPSKWaveform::modulate(const Bytes& encoded_data) {
    if (!modulator_) {
        return Samples();
    }
    return modulator_->modulate(encoded_data);
}

bool MCDPSKWaveform::detectSync(SampleSpan samples, SyncResult& result, float threshold) {
    if (!chirp_sync_) {
        return false;
    }

    // Use dual chirp detection for CFO-tolerant sync
    auto chirp_result = chirp_sync_->detectDualChirp(samples, threshold);

    result.detected = chirp_result.success;
    result.start_sample = chirp_result.up_chirp_start;
    result.preamble_start_sample = chirp_result.up_chirp_start;
    result.correlation = std::max(chirp_result.up_correlation, chirp_result.down_correlation);
    result.cfo_hz = chirp_result.cfo_hz;
    result.gap_error_samples = chirp_result.gap_error_samples;
    result.has_training = true;  // MC-DPSK has training sequence after chirp

    if (chirp_result.success) {
        synced_ = true;
        last_cfo_ = chirp_result.cfo_hz;

        // Calculate where TRAINING starts (process() needs training+ref+data)
        // Layout: [UP-CHIRP][GAP][DOWN-CHIRP][GAP][TRAINING][REF][DATA...]
        //                                         ^-- start_sample points here
        //
        // IMPORTANT: Use down_chirp position for training_start calculation!
        // With CFO, up_chirp and down_chirp positions shift in OPPOSITE directions:
        //   up_chirp: shifts by -CFO × cfo_to_samples
        //   down_chirp: shifts by +CFO × cfo_to_samples
        // Using up_chirp_start + fixed_offset gives growing error with CFO.
        // Using down_chirp_start gives more accurate training position.
        // (Same approach as OFDMChirpWaveform)
        size_t chirp_samples = chirp_sync_->getChirpSamples();
        size_t gap_samples = static_cast<size_t>(config_.sample_rate * config_.getChirpConfig().gap_ms / 1000.0f);

        if (config_.use_dual_chirp) {
            // Training starts after down chirp + gap
            result.start_sample = chirp_result.down_chirp_start +
                                  chirp_samples + gap_samples;
            // Silent inter-chirp gap [up_end, down_start): the frame's own
            // noise-only region, used as the burst-time noise reference for
            // the PING payload-absence gate.
            const int gap_start = chirp_result.up_chirp_start +
                                  static_cast<int>(chirp_samples);
            const int gap_len = chirp_result.down_chirp_start - gap_start;
            if (gap_len > 0) {
                result.interchirp_gap_start_sample = gap_start;
                result.interchirp_gap_len = gap_len;
            }
        } else {
            // Single chirp
            result.start_sample = chirp_result.up_chirp_start +
                                  chirp_samples + gap_samples;
        }
        // NOTE: Do NOT add training_samples + ref_samples - process() needs them

        LOG_MODEM(INFO, "MCDPSKWaveform: Chirp detected at up=%d, down=%d, CFO=%.1f Hz, training_start=%d",
                  chirp_result.up_chirp_start, chirp_result.down_chirp_start,
                  chirp_result.cfo_hz, result.start_sample);
    }

    return result.detected;
}

bool MCDPSKWaveform::process(SampleSpan samples) {
    if (!demodulator_) {
        return false;
    }

    // Debug: Check signal energy at different positions
    // Training should be at start (samples[0]), ref at training_end, data after
    size_t training_samples = config_.training_symbols * config_.samples_per_symbol;
    size_t ref_samples = config_.samples_per_symbol;

    auto calcRMS = [&](size_t start, size_t len) {
        float e = 0.0f;
        for (size_t i = start; i < start + len && i < samples.size(); i++) {
            e += samples[i] * samples[i];
        }
        return std::sqrt(e / std::min(len, samples.size() - start));
    };

    LOG_MODEM(DEBUG, "MCDPSKWaveform: process: samples=%zu, training=%zu, ref=%zu",
              samples.size(), training_samples, ref_samples);
    LOG_MODEM(DEBUG, "MCDPSKWaveform: RMS: training[0]=%f, ref[%zu]=%f, data[%zu]=%f",
              calcRMS(0, 512), training_samples, calcRMS(training_samples, 512),
              training_samples + ref_samples, calcRMS(training_samples + ref_samples, 512));

    // Tell demodulator that chirp was already detected externally via detectSync()
    // This puts it in GOT_CHIRP state so it processes data directly without
    // looking for chirp in the samples
    LOG_MODEM(DEBUG, "MCDPSKWaveform: process: setting CFO=%.1f Hz in demodulator", cfo_hz_);
    demodulator_->setChirpDetected(cfo_hz_);
    mfsk_fading_override_valid_ = false;
    // Kept for the M-FSK handshake attempt (mfskSoftBitsOfLastFrame) on EVERY frame: a responder
    // already in a session at the 16-FSK rung must still re-read a CONNECT retry as the handshake
    // frame. Skipping it under M-FSK left that attempt on a stale frame, so a duplicate CONNECT was
    // never recognized and the CONNECT_ACK never replayed (INV-HANDSHAKE-COMBINE-001).
    last_frame_samples_.assign(samples.begin(), samples.end());

    // Process samples through demodulator
    bool ready = demodulator_->process(samples);

    LOG_MODEM(DEBUG, "MCDPSKWaveform: process: input_samples=%zu, ready=%d, demod_cfo=%.1f",
              samples.size(), ready, demodulator_->getEstimatedCFO());

    if (ready) {
        // Get soft bits from demodulator's internal state (computed in processGotChirp)
        soft_bits_ = demodulator_->getSoftBits();
        last_snr_valid_ = demodulator_->hasEstimatedSNR();
        if (last_snr_valid_) {
            last_snr_ = demodulator_->getEstimatedSNR();
        }
        last_data_aided_snr_valid_ = demodulator_->hasDataAidedSNR();
        if (last_data_aided_snr_valid_) {
            last_data_aided_snr_ = demodulator_->getDataAidedSNRdB();
        }
        LOG_MODEM(DEBUG, "MCDPSKWaveform: got %zu soft bits", soft_bits_.size());
        synced_ = true;
    }

    return ready;
}

std::vector<float> MCDPSKWaveform::getSoftBits() {
    return std::move(soft_bits_);
}

std::vector<float> MCDPSKWaveform::takeUntrackedSoftBits() {
    return demodulator_ ? demodulator_->takeUntrackedSoftBits() : std::vector<float>{};
}

std::vector<float> MCDPSKWaveform::mfskSoftBitsOfLastFrame(int tones, size_t data_symbols) {
    pending_mfsk_snr_valid_ = false;
    last_mfsk_observation_ = {};
    if (last_frame_samples_.empty() || tones < 2) {
        return {};
    }
    MultiCarrierDPSKConfig cfg = config_;
    cfg.mfsk_tones = tones;
    MultiCarrierDPSKDemodulator demod(cfg);
    if (demodulator_ && demodulator_->noiseReferenceRMS() > 0.0f) {
        demod.setNoiseReferenceRMS(demodulator_->noiseReferenceRMS());
    }
    demod.setChirpDetected(cfo_hz_);
    // The frame's own span only: a connected decoder waits for a session frame (a 16-FSK R1/4
    // session frame is 3x the handshake's 162 symbols), and demodulating the noise after a
    // handshake frame dilutes its amplitude estimate and misaligns its observation with every
    // other copy's (training + reference precede the data: the external chirp put us at training).
    size_t n = last_frame_samples_.size();
    if (data_symbols > 0) {
        const size_t span = (static_cast<size_t>(std::max(0, config_.training_symbols)) + 1 +
                             data_symbols) *
                            static_cast<size_t>(std::max(1, config_.samples_per_symbol));
        n = std::min(n, span);
    }
    if (!demod.process(SampleSpan(last_frame_samples_.data(), n))) {
        return {};
    }
    last_mfsk_observation_ = demod.lastMfskObservation();
    if (demod.hasDataAidedSNR()) {
        pending_mfsk_snr_valid_ = true;
        pending_mfsk_snr_db_ = demod.getDataAidedSNRdB();
        pending_mfsk_fading_index_ = demod.getFadingIndex();
    }
    return demod.getSoftBits();
}

void MCDPSKWaveform::adoptPendingMfskReading(float reading_offset_db) {
    if (!pending_mfsk_snr_valid_) {
        return;
    }
    last_data_aided_snr_valid_ = true;
    last_data_aided_snr_ = pending_mfsk_snr_db_ - reading_offset_db;
    mfsk_fading_override_valid_ = true;
    mfsk_fading_override_ = pending_mfsk_fading_index_;
    pending_mfsk_snr_valid_ = false;
}

bool MCDPSKWaveform::processDataOnly(SampleSpan samples) {
    if (!demodulator_) {
        return false;
    }

    soft_bits_ = demodulator_->demodulateDataOnly(samples);
    if (demodulator_->hasEstimatedSNR()) {
        last_snr_valid_ = true;
        last_snr_ = demodulator_->getEstimatedSNR();
    }
    if (demodulator_->hasDataAidedSNR()) {
        last_data_aided_snr_valid_ = true;
        last_data_aided_snr_ = demodulator_->getDataAidedSNRdB();
    }
    synced_ = !soft_bits_.empty();
    LOG_MODEM(DEBUG, "MCDPSKWaveform: data-only process: samples=%zu, soft_bits=%zu",
              samples.size(), soft_bits_.size());
    return synced_;
}

void MCDPSKWaveform::reset() {
    if (demodulator_) {
        demodulator_->reset();
    }
    soft_bits_.clear();
    synced_ = false;
    last_snr_valid_ = false;
    last_snr_ = 0.0f;
    last_data_aided_snr_valid_ = false;
    last_data_aided_snr_ = 0.0f;
    // NOTE: CFO is intentionally preserved across reset() for continuous tracking
    // Use setFrequencyOffset(0) to explicitly clear if needed
}

bool MCDPSKWaveform::isSynced() const {
    return synced_ || (demodulator_ && demodulator_->isSynced());
}

bool MCDPSKWaveform::hasData() const {
    return !soft_bits_.empty() || (demodulator_ && demodulator_->hasPendingData());
}

float MCDPSKWaveform::estimatedSNR() const {
    return last_snr_;
}

float MCDPSKWaveform::estimatedCFO() const {
    if (demodulator_) {
        return demodulator_->getEstimatedCFO();
    }
    return last_cfo_;
}

std::vector<std::complex<float>> MCDPSKWaveform::getConstellationSymbols() const {
    // MC-DPSK demodulator doesn't track constellation symbols
    // For now, return empty vector
    // TODO: Add constellation tracking to MultiCarrierDPSKDemodulator if needed for GUI
    return {};
}

std::string MCDPSKWaveform::getStatusString() const {
    std::ostringstream oss;
    oss << "MC-DPSK " << config_.num_carriers << " carriers @ "
        << static_cast<int>(getThroughput(code_rate_)) << " bps";
    if (std::abs(cfo_hz_) > 0.5f) {
        oss << " (CFO=" << static_cast<int>(cfo_hz_) << " Hz)";
    }
    return oss.str();
}

float MCDPSKWaveform::getThroughput(CodeRate rate) const {
    // Raw bit rate = symbol_rate * carriers * bits_per_symbol
    float raw_bps = config_.getRawBitRate();

    return raw_bps * getCodeRateValue(rate);
}

int MCDPSKWaveform::getPreambleSamples() const {
    if (chirp_sync_) {
        return static_cast<int>(chirp_sync_->getTotalSamples());
    }
    // Fallback calculation
    size_t chirp_samples = static_cast<size_t>(config_.sample_rate * config_.chirp_duration_ms / 1000.0f);
    size_t gap_samples = static_cast<size_t>(config_.sample_rate * 100.0f / 1000.0f);  // 100ms gap
    return static_cast<int>(config_.use_dual_chirp ? 2 * chirp_samples + 2 * gap_samples
                                                   : chirp_samples + gap_samples);
}

void MCDPSKWaveform::setCarrierCount(int carriers) {
    config_.num_carriers = std::max(3, std::min(20, carriers));
    initComponents();
}

int MCDPSKWaveform::getMinSamplesForFrame() const {
    // The handshake / control peek: one codeword at DBPSK (one bit per carrier) whatever is
    // configured - a DQPSK data frame has at least two codewords, the same span, so it waits no
    // longer; a CONNECT's failed first codeword extends the wait to the whole fixed frame
    // (StreamingDecoder), which also covers the M-FSK handshake frame (the same span). A session's
    // burst peek covers every rung the peer may send at (getCompactFrameSamplesAt).
    const int training_samples = config_.training_symbols * config_.samples_per_symbol;
    const int ref_samples = config_.samples_per_symbol;
    if (config_.bits_per_symbol > 1 && !config_.isMfsk()) {
        constexpr int LDPC_BLOCK_SIZE = 648;
        const int carriers = std::max(1, config_.num_carriers);
        const int data_symbols = (LDPC_BLOCK_SIZE + carriers - 1) / carriers;
        return training_samples + ref_samples + data_symbols * config_.samples_per_symbol;
    }
    return training_samples + ref_samples + getDataOnlySamplesForCWCount(1);
}

int MCDPSKWaveform::getCompactDataSamplesAt(Modulation mod, int num_cw) const {
    const int air_bits = protocol::mcdpsk_frame::airBitsFor(std::max(1, num_cw), mod);
    int bps = 0;
    if (isMfskModulation(mod)) {
        bps = 4;  // log2(16): one tone per symbol time
    } else {
        const int per_carrier = mod == Modulation::DBPSK ? 1 : mod == Modulation::D8PSK ? 3 : 2;
        bps = std::max(1, config_.num_carriers) * per_carrier;
    }
    return (air_bits + bps - 1) / bps * config_.samples_per_symbol;
}

int MCDPSKWaveform::getCompactFrameSamplesAt(Modulation mod, int num_cw) const {
    return config_.training_symbols * config_.samples_per_symbol + config_.samples_per_symbol +
           getCompactDataSamplesAt(mod, num_cw);
}

int MCDPSKWaveform::getMinSamplesForCWCount(int num_cw) const {
    // Training + reference + exactly the packed data symbols for num_cw LDPC CWs.
    // The modulator packs the whole frame bitstream before rounding to a symbol
    // boundary; rounding each CW independently drifts the cursor in continuous
    // MC-DPSK bursts.
    int training_samples = config_.training_symbols * config_.samples_per_symbol;
    int ref_samples = config_.samples_per_symbol;
    return training_samples + ref_samples + getDataOnlySamplesForCWCount(num_cw);
}

int MCDPSKWaveform::getDataOnlySamplesForCWCount(int num_cw) const {
    num_cw = std::max(1, num_cw);
    constexpr int LDPC_BLOCK_SIZE = 648;
    int bits_per_symbol = config_.bitsPerSymbolTime();
    int data_bits = num_cw * LDPC_BLOCK_SIZE;
    int data_symbols = (data_bits + bits_per_symbol - 1) / bits_per_symbol;
    return data_symbols * config_.samples_per_symbol;
}

float MCDPSKWaveform::getFadingIndex() const {
    // A frame that decoded as the M-FSK handshake frame reports the M-FSK demodulation's index: the
    // DPSK pass read the hopping tones as eight carriers fading in and out (1.3 on AWGN).
    if (mfsk_fading_override_valid_) {
        return mfsk_fading_override_;
    }
    if (demodulator_) {
        return demodulator_->getFadingIndex();
    }
    return 0.0f;
}

bool MCDPSKWaveform::isFading() const {
    if (demodulator_) {
        return demodulator_->isFading();
    }
    return false;
}

} // namespace ultra
