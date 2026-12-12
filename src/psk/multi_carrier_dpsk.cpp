#include <random>
#include <memory>
#include <mutex>
#include <map>
#include <cstdio>
// multi_carrier_dpsk.cpp - MC-DPSK modulator and demodulator member functions (see the headers).

#include "psk/multi_carrier_dpsk.hpp"
#include "phy/core/snr_scale.hpp"
#include "sync/digital_silence.hpp"
#include "ultra/in_band.hpp"
#include <limits>

namespace ultra {

namespace {

// INV-RX-SILENCE-001: the symbol times of `data` (n samples each) the receiver heard as digital
// silence - every sample's power summed below n x kDigitalSilenceRms^2, the one absolute receive
// level (a keyed receiver is fed exact zeros, INV-RX-KEYED-001). Empty when none is.
std::vector<uint8_t> digitalSilenceSymbols(SampleSpan data, size_t n, size_t nsym) {
    std::vector<uint8_t> silent;
    if (n == 0) return silent;
    const double floor = static_cast<double>(n) * static_cast<double>(sync::signal_policy::kDigitalSilenceRms) *
                         static_cast<double>(sync::signal_policy::kDigitalSilenceRms);
    for (size_t s = 0; s < nsym; ++s) {
        double e = 0.0;
        const float* x = data.data() + s * n;
        for (size_t i = 0; i < n; ++i) e += static_cast<double>(x[i]) * x[i];
        if (e < floor) {
            if (silent.empty()) silent.assign(nsym, 0);
            silent[s] = 1;
        }
    }
    return silent;
}

// The symbols before the trailing run of silent ones.
size_t heardPrefixSymbols(const std::vector<uint8_t>& silent, size_t nsym) {
    size_t live = nsym;
    while (live > 0 && live - 1 < silent.size() && silent[live - 1]) --live;
    return live;
}

}  // namespace


Samples MultiCarrierDPSKModulator::generatePreamble() {
    Samples chirp = chirp_sync_.generate();
    Samples training = generateTrainingSequence();
    Samples ref = generateReferenceSymbol();

    Samples preamble;
    preamble.reserve(chirp.size() + training.size() + ref.size());
    preamble.insert(preamble.end(), chirp.begin(), chirp.end());
    preamble.insert(preamble.end(), training.begin(), training.end());
    preamble.insert(preamble.end(), ref.begin(), ref.end());
    return preamble;
}

Samples MultiCarrierDPSKModulator::generateTrainingSequence() {
    Samples output(config_.samples_per_symbol * config_.training_symbols, 0.0f);

    // Training pattern: alternating +1, +j, -1, -j for each carrier
    // This creates orthogonal training across carriers
    for (int sym = 0; sym < config_.training_symbols; sym++) {
        for (int c = 0; c < config_.num_carriers; c++) {
            // Phase rotation for training: carrier index * symbol index * 90deg
            float phase_offset = (c * sym) * M_PI / 2.0f;
            Complex training_sym = std::polar(1.0f, phase_offset);

            // Generate this symbol for this carrier
            float freq = carrier_freqs_[c];
            float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

            for (int i = 0; i < config_.samples_per_symbol; i++) {
                int idx = sym * config_.samples_per_symbol + i;
                float t = i * phase_inc;  // Start at 0 each symbol
                Complex carrier = std::polar(1.0f, t);
                Complex modulated = training_sym * carrier;
                output[idx] += preambleSymbolScale() * modulated.real() / config_.num_carriers;
            }
        }
    }

    // Update reference symbols for differential encoding
    for (int c = 0; c < config_.num_carriers; c++) {
        float phase_offset = (c * (config_.training_symbols - 1)) * M_PI / 2.0f;
        prev_symbols_[c] = std::polar(1.0f, phase_offset);
    }

    return output;
}

Samples MultiCarrierDPSKModulator::generateReferenceSymbol() {
    Samples output(config_.samples_per_symbol, 0.0f);

    for (int c = 0; c < config_.num_carriers; c++) {
        float freq = carrier_freqs_[c];
        float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

        // Reference symbol is +1 (0 deg phase) for all carriers
        Complex ref_sym(1.0f, 0.0f);
        prev_symbols_[c] = ref_sym;

        for (int i = 0; i < config_.samples_per_symbol; i++) {
            float t = i * phase_inc;  // Start at 0
            Complex carrier = std::polar(1.0f, t);
            Complex modulated = ref_sym * carrier;
            output[i] += preambleSymbolScale() * modulated.real() / config_.num_carriers;
        }
    }

    return output;
}

Samples MultiCarrierDPSKModulator::modulateMfsk(const std::vector<int>& bits_in) {
    const int bps = config_.bitsPerSymbolTime();
    std::vector<int> bits = bits_in;
    const size_t num_symbols = (bits.size() + static_cast<size_t>(bps) - 1) / static_cast<size_t>(bps);
    bits.resize(num_symbols * static_cast<size_t>(bps), 0);
    const auto tones = config_.getMfskToneFreqs();
    const double amp = config_.getChirpConfig().amplitude;
    const double fs = config_.sample_rate;
    Samples output(num_symbols * static_cast<size_t>(config_.samples_per_symbol), 0.0f);
    size_t bit_idx = 0;
    for (size_t sym = 0; sym < num_symbols; ++sym) {
        int t = 0;
        for (int b = 0; b < bps; ++b) t = (t << 1) | bits[bit_idx++];
        t = std::min(t, config_.mfsk_tones - 1);
        const double w = 2.0 * M_PI * static_cast<double>(tones[static_cast<size_t>(t)]) / fs;
        for (int i = 0; i < config_.samples_per_symbol; ++i) {
            output[sym * static_cast<size_t>(config_.samples_per_symbol) + static_cast<size_t>(i)] =
                static_cast<float>(amp * std::cos(mfsk_phase_));
            mfsk_phase_ += w;
        }
        mfsk_phase_ = std::fmod(mfsk_phase_, 2.0 * M_PI);
    }
    return output;
}

Samples MultiCarrierDPSKModulator::modulate(const Bytes& data) {
    // Convert bytes to bits
    std::vector<int> bits;
    for (uint8_t byte : data) {
        for (int b = 7; b >= 0; b--) {
            bits.push_back((byte >> b) & 1);
        }
    }
    if (config_.isMfsk()) {
        return modulateMfsk(bits);
    }

    // Calculate symbols needed
    int bits_per_ofdm_symbol = config_.bitsPerSymbolTime();
    int num_symbols = (bits.size() + bits_per_ofdm_symbol - 1) / bits_per_ofdm_symbol;

    // Pad bits if needed
    bits.resize(num_symbols * bits_per_ofdm_symbol, 0);

    Samples output(num_symbols * config_.samples_per_symbol, 0.0f);

    int bit_idx = 0;
    for (int sym = 0; sym < num_symbols; sym++) {
        for (int c = 0; c < config_.num_carriers; c++) {
            // Get bits for this carrier
            int symbol_bits = 0;
            for (int b = 0; b < config_.bits_per_symbol; b++) {
                symbol_bits = (symbol_bits << 1) | bits[bit_idx++];
            }

            // DQPSK: map bits to phase change
            float phase_change = 0.0f;
            if (config_.bits_per_symbol == 2) {
                // DQPSK: 00=+45deg, 01=+135deg, 11=-135deg, 10=-45deg
                static const float dqpsk_phases[] = {
                    M_PI/4, 3*M_PI/4, -3*M_PI/4, -M_PI/4
                };
                phase_change = dqpsk_phases[symbol_bits];
            } else {
                // DBPSK: 0=0deg, 1=180deg
                phase_change = symbol_bits ? M_PI : 0.0f;
            }

            // Differential encoding
            Complex diff = std::polar(1.0f, phase_change);
            Complex current = prev_symbols_[c] * diff;
            current /= std::abs(current);  // Normalize
            prev_symbols_[c] = current;

            // Generate carrier with this symbol
            float freq = carrier_freqs_[c];
            float phase_inc = 2.0f * M_PI * freq / config_.sample_rate;

            for (int i = 0; i < config_.samples_per_symbol; i++) {
                int idx = sym * config_.samples_per_symbol + i;
                float t = i * phase_inc;  // Start at 0 each symbol
                Complex carrier = std::polar(1.0f, t);
                Complex modulated = current * carrier;
                output[idx] += modulated.real() / config_.num_carriers;
            }
        }
    }

    return output;
}

bool MultiCarrierDPSKDemodulator::process(SampleSpan samples) {
    // Every frame starts at a chirp found by the caller (setChirpDetected): an unprimed
    // demodulator has nothing to demodulate.
    if (state_ == State::IDLE) return false;
    sample_buffer_.insert(sample_buffer_.end(), samples.begin(), samples.end());

    switch (state_) {
        case State::IDLE:
            return false;

        case State::GOT_CHIRP:
            return processGotChirp();

        case State::FRAME_READY:
            // Already have a frame ready, don't process more until getSoftBits() called
            return true;
    }
    return false;
}

float MultiCarrierDPSKDemodulator::getFrequencyFadingIndex() const {
    if (carrier_magnitudes_.empty()) return 0.0f;

    // Calculate mean
    float sum = 0.0f;
    for (float m : carrier_magnitudes_) sum += m;
    float mean = sum / carrier_magnitudes_.size();

    if (mean < 0.001f) return 0.0f;  // No signal

    // Calculate standard deviation
    float var_sum = 0.0f;
    for (float m : carrier_magnitudes_) {
        float diff = m - mean;
        var_sum += diff * diff;
    }
    float std_dev = std::sqrt(var_sum / carrier_magnitudes_.size());

    // Coefficient of variation (normalized std dev)
    return std_dev / mean;
}

void MultiCarrierDPSKDemodulator::reset() {
    state_ = State::IDLE;
    sample_buffer_.clear();
    soft_bits_.clear();
    prev_symbols_.assign(config_.num_carriers, Complex(1.0f, 0.0f));
    cfo_hz_ = 0.0f;
    physical_training_ = {};
    physical_payload_ = {};
    noise_ref_rms_ = 0.0f;
    corr_cfo_hz_ = 0.0f;
    corr_origin_ = nullptr;
    corr_origin_phase_ = 0.0;
    corr_next_phase_ = 0.0;
    reference_silent_ = false;
    carrier_magnitudes_.clear();
    temporal_fading_index_ = 0.0f;
    temporal_fading_z_ = std::numeric_limits<float>::quiet_NaN();
    temporal_fading_z_design_ = temporal_fading_z_design_sd_ = temporal_fading_z_design_skew_ = std::numeric_limits<float>::quiet_NaN();
    last_snr_valid_ = false;
    last_snr_db_ = 0.0f;
    last_data_aided_snr_valid_ = false;
    last_data_aided_snr_db_ = 0.0f;
}

void MultiCarrierDPSKDemodulator::processTraining(SampleSpan training) {
    if (training.size() < training_samples_) return;

    // Estimate RESIDUAL CFO from training sequence phase progression
    // This measures what's LEFT after any pre-set CFO (from dual chirp) is applied
    // Note: demodulateOneSymbol uses current cfo_hz_, so if dual chirp pre-set it,
    // this will estimate the residual (should be near zero if dual chirp is accurate)
    std::vector<Complex> sym0(config_.num_carriers);
    std::vector<Complex> sym1(config_.num_carriers);

    for (int c = 0; c < config_.num_carriers; c++) {
        sym0[c] = demodulateOneSymbol(training.data(), c);
        sym1[c] = demodulateOneSymbol(training.data() + config_.samples_per_symbol, c);
    }

    float phase_diff_sum = 0.0f;
    for (int c = 0; c < config_.num_carriers; c++) {
        float expected_phase = (c * 1 - c * 0) * M_PI / 2.0f;
        Complex expected_diff = std::polar(1.0f, expected_phase);
        Complex actual_diff = sym1[c] * std::conj(sym0[c]);
        Complex error = actual_diff * std::conj(expected_diff);
        phase_diff_sum += std::arg(error);
    }

    float avg_phase_error = phase_diff_sum / config_.num_carriers;
    float symbol_duration = config_.samples_per_symbol / config_.sample_rate;
    float residual_cfo = avg_phase_error / (2.0f * M_PI * symbol_duration);

    // ADD residual to existing CFO (don't replace)
    // This allows dual chirp to pre-set rough CFO, training refines it
    cfo_hz_ += residual_cfo;
    cfo_hz_ = std::clamp(cfo_hz_, -sync::kCfoAcquisitionRangeHz, sync::kCfoAcquisitionRangeHz);
}

void MultiCarrierDPSKDemodulator::setReference(SampleSpan ref_symbol) {
    if (ref_symbol.size() < (size_t)config_.samples_per_symbol) return;
    // A reference heard as digital silence is no reference (INV-RX-SILENCE-001): the first symbol
    // differenced against it is an erasure.
    reference_silent_ = !digitalSilenceSymbols(
        ref_symbol, static_cast<size_t>(config_.samples_per_symbol), 1).empty();

    for (int c = 0; c < config_.num_carriers; c++) {
        prev_symbols_[c] = demodulateOneSymbol(ref_symbol.data(), c);
        if (std::abs(prev_symbols_[c]) > 0.001f) {
            prev_symbols_[c] /= std::abs(prev_symbols_[c]);
        } else {
            prev_symbols_[c] = Complex(1.0f, 0.0f);
        }
    }
}

std::vector<float> MultiCarrierDPSKDemodulator::jointMfskSoftBits(
    const std::vector<const MfskObservation*>& copies, int bits_per_symbol,
    const std::vector<const std::vector<uint8_t>*>* tone_masks) {
    std::vector<float> soft_bits;
    if (copies.empty() || copies[0] == nullptr) return soft_bits;
    const size_t m_sz = static_cast<size_t>(copies[0]->tones);
    const size_t nsym = copies[0]->symbols;
    if (m_sz < 2 || nsym == 0) return soft_bits;
    for (const auto* c : copies) {
        if (!c || static_cast<size_t>(c->tones) != m_sz || c->symbols != nsym ||
            c->E.size() != nsym * m_sz || !(c->s2 > 0.0)) {
            return soft_bits;
        }
    }
    if (tone_masks && tone_masks->size() != copies.size()) return soft_bits;
    auto maskOf = [&](size_t k, size_t s) -> size_t {
        if (!tone_masks) return 0;
        const std::vector<uint8_t>* mk = (*tone_masks)[k];
        return (mk && s < mk->size()) ? static_cast<size_t>((*mk)[s]) % m_sz : 0;
    };
    const size_t K = copies.size();
    const long M = static_cast<long>(m_sz);
    constexpr long kWin = 12;
    constexpr int kEmIterations = 2;
    std::vector<std::vector<double>> amp(K);
    std::vector<MfskToneWeights> wt(K);
    for (size_t k = 0; k < K; ++k) {
        const MfskObservation& o = *copies[k];
        wt[k] = mfskToneWeights(o.tone_g, o.tone_a2, o.s2, o.a2, m_sz);
        amp[k].assign(nsym * m_sz, 0.0);
        for (size_t s = 0; s < nsym; ++s) {
            for (size_t m = 0; m < m_sz; ++m) amp[k][s * m_sz + m] = std::sqrt(o.toneA2(m));
        }
    }
    std::vector<double> lam(m_sz), post(nsym * m_sz);
    auto metrics = [&](size_t s) {
        double mx = -1e300;
        for (size_t m = 0; m < m_sz; ++m) {
            double v = 0.0;
            for (size_t k = 0; k < K; ++k) {
                if (copies[k]->silentAt(s)) continue;  // heard as digital silence: no evidence
                const size_t pm = m ^ maskOf(k, s);  // copy k's physical tone
                const size_t i = s * m_sz + pm;
                const double a = amp[k][i];
                const double s2 = copies[k]->noiseAt(s, pm);
                v += logBesselI0(2.0 * a * copies[k]->mag[i] / s2) - a * a / s2;
            }
            lam[m] = v;
            mx = std::max(mx, v);
        }
        return mx;
    };
    for (int it = 0; it < kEmIterations; ++it) {
        for (size_t s = 0; s < nsym; ++s) {
            const double mx = metrics(s);
            double z = 0.0;
            for (size_t m = 0; m < m_sz; ++m) z += std::exp(lam[m] - mx);
            for (size_t m = 0; m < m_sz; ++m) post[s * m_sz + m] = std::exp(lam[m] - mx) / z;
        }
        for (size_t k = 0; k < K; ++k) {
            const auto& E = copies[k]->E;
            const auto& obs = *copies[k];
            const MfskToneWeights& w = wt[k];
            for (size_t s = 0; s < nsym; ++s) {
                for (size_t m = 0; m < m_sz; ++m) {
                    double num = w.prior, den = w.prior;
                    for (long ds = -kWin; ds <= kWin; ++ds) {
                        const long ss = static_cast<long>(s) + ds;
                        if (ss < 0 || ss >= static_cast<long>(nsym)) continue;
                        if (obs.silentAt(static_cast<size_t>(ss))) continue;
                        for (long dm = -1; dm <= 1; ++dm) {
                            const long mm = static_cast<long>(m) + dm;
                            if (mm < 0 || mm >= M) continue;
                            // Physical tone mm of copy k; its posterior is that of the first
                            // copy's tone label mm XOR mask.
                            const size_t i = static_cast<size_t>(ss) * m_sz + static_cast<size_t>(mm);
                            const size_t pi = static_cast<size_t>(ss) * m_sz +
                                              (static_cast<size_t>(mm) ^ maskOf(k, static_cast<size_t>(ss)));
                            const size_t um = static_cast<size_t>(mm);
                            num += post[pi] * w.c[um] * (E[i] - obs.noiseAt(static_cast<size_t>(ss), um));
                            den += post[pi] * w.c[um] * obs.toneA2(um);
                        }
                    }
                    const double rho = den > 0.0 ? num / den : 1.0;
                    amp[k][s * m_sz + m] = std::sqrt(obs.toneA2(m) * std::max(rho, 0.01));
                }
            }
        }
    }
    const int bps = bits_per_symbol;
    soft_bits.reserve(nsym * static_cast<size_t>(bps));
    for (size_t s = 0; s < nsym; ++s) {
        metrics(s);
        for (int b = 0; b < bps; ++b) {
            double l0 = -1e300, l1 = -1e300;
            for (long m = 0; m < M; ++m) {
                double& acc = ((m >> (bps - 1 - b)) & 1) ? l1 : l0;
                const double v = lam[static_cast<size_t>(m)];
                acc = (acc < v) ? v + std::log1p(std::exp(acc - v))
                                : acc + std::log1p(std::exp(v - acc));
            }
            soft_bits.push_back(static_cast<float>(std::clamp(l0 - l1, -20.0, 20.0)));
        }
    }
    return soft_bits;
}

// One M-FSK frame as demodulateMfskSoft's steps hand it on: every tone's correlator output per
// symbol time, the frame's noise and signal levels, and the EM's tone amplitudes and posteriors.
struct MultiCarrierDPSKDemodulator::MfskFrame {
    int M = 0;        // tones
    int N = 0;        // samples per symbol time
    size_t nsym = 0;  // symbol times in the frame
    size_t m_sz = 0;  // M, as an index
    std::vector<double> mag, E;  // each tone's correlator magnitude and energy [symbol * m_sz + tone]
    // The tones' correlator cross-talk: leak[d * m_sz + m] is the energy a steady tone d puts in
    // tone m's correlator, relative to its own (1 on the diagonal). The tones sit 2000/15 Hz apart,
    // not on the 1/T grid, so a sent tone leaks -25..-48 dB into every other (BUG-MFSK-READING-CEILING).
    std::vector<double> leak;
    std::vector<double> En;      // E with the strongest tone's cross-talk taken out of the others
    double s2 = 0.0;             // the frame's noise per tone
    NoiseLevelProfile noise_prof;
    std::vector<double> s2_sym;  // each symbol's noise per tone (empty: s2 throughout)
    double a2 = 0.0;             // frame-wide signal energy (the EM's prior)
    std::vector<double> amp;     // EM: each tone's amplitude per symbol [symbol * m_sz + tone]
    std::vector<double> lam;     // the tone metrics of the symbol metrics() scored last
    std::vector<double> post;    // EM: each tone's posterior per symbol [symbol * m_sz + tone]
    std::vector<double> tone_g;  // each tone's noise gain (INV-MFSK-TONE-LLR-001; empty: 1)
    std::vector<double> tone_a2; // each tone's signal energy (empty: a2)

    double noise_at(size_t sym) const { return s2_sym.empty() ? s2 : s2_sym[sym]; }
    double noise_at(size_t sym, size_t m) const {
        return noise_at(sym) * (tone_g.empty() ? 1.0 : tone_g[m]);
    }
    double toneA2(size_t m) const { return tone_a2.empty() ? a2 : tone_a2[m]; }
    // Symbol s's noncoherent tone metrics into lam; returns their maximum.
    double metrics(size_t s) {
        double mx = -1e300;
        for (size_t m = 0; m < m_sz; ++m) {
            const size_t i = s * m_sz + m;
            const double s2s = noise_at(s, m);
            lam[m] = logBesselI0(2.0 * amp[i] * mag[i] / s2s) - amp[i] * amp[i] / s2s;
            mx = std::max(mx, lam[m]);
        }
        return mx;
    }
};

std::vector<float> MultiCarrierDPSKDemodulator::demodulateMfskSoft(SampleSpan data) {
    const size_t n = static_cast<size_t>(std::max(config_.samples_per_symbol, 0));
    const size_t nsym = n > 0 ? data.size() / n : 0;
    const std::vector<uint8_t> silent = digitalSilenceSymbols(data, n, nsym);
    if (silent.empty()) return demodulateMfskSpan(data);
    // A trailing silent run is cut before the demodulation (no statistic reads it) and comes back
    // as erasures; an interior silent symbol is an erasure (the statistics around it read its zeros:
    // a station keys over a frame's middle only in a collision).
    const size_t heard = heardPrefixSymbols(silent, nsym);
    const size_t bps = static_cast<size_t>(config_.bitsPerSymbolTime());
    std::vector<float> bits;
    if (heard > 0) {
        bits = demodulateMfskSpan(data.first(heard * n));
    } else {
        // Nothing heard: no observation and no SNR reading of this frame (none of the last one's).
        last_mfsk_observation_ = {};
        last_mfsk_observation_.tones = config_.mfsk_tones;
        last_data_aided_snr_valid_ = false;
    }
    if (bits.size() > heard * bps) bits.resize(heard * bps);
    for (size_t s = 0; s < heard; ++s) {
        if (!silent[s]) continue;
        for (size_t b = 0; b < bps && s * bps + b < bits.size(); ++b) bits[s * bps + b] = 0.0f;
    }
    bits.resize(nsym * bps, 0.0f);
    // The observation spans the whole frame (copies of one frame combine symbol by symbol), its
    // silent symbols marked with no energy.
    MfskObservation& o = last_mfsk_observation_;
    const size_t m_sz = static_cast<size_t>(std::max(o.tones, 0));
    o.symbols = nsym;
    o.E.resize(nsym * m_sz, 0.0);
    o.mag.resize(nsym * m_sz, 0.0);
    o.silent = silent;
    for (size_t s = 0; s < heard; ++s) {
        if (!silent[s]) continue;
        for (size_t m = 0; m < m_sz; ++m) o.E[s * m_sz + m] = o.mag[s * m_sz + m] = 0.0;
    }
    return bits;
}

std::vector<float> MultiCarrierDPSKDemodulator::demodulateMfskSpan(SampleSpan data) {
    const int M = config_.mfsk_tones;
    const int bps = config_.bitsPerSymbolTime();
    const int N = config_.samples_per_symbol;
    const int num_symbols = static_cast<int>(data.size()) / N;
    std::vector<float> soft_bits;
    if (num_symbols <= 0 || M < 2) return soft_bits;
    MfskFrame frame;
    frame.M = M;
    frame.N = N;
    frame.nsym = static_cast<size_t>(num_symbols);
    frame.m_sz = static_cast<size_t>(M);

    correlateMfskTones(data, frame);
    estimateMfskNoiseAndSignal(frame);
    estimateMfskToneLevels(frame);
    publishMfskObservation(frame);
    estimateMfskToneAmplitudes(frame);
    soft_bits = computeMfskSoftBits(frame, bps);
    updateMfskFadingIndices(frame);
    updateMfskDataAidedSNR(frame);
    return soft_bits;
}

// Every tone's correlator energy and magnitude per symbol time, at tone + CFO (the CFO term
// continuous from the frame origin, as in demodulateOneSymbol).
void MultiCarrierDPSKDemodulator::correlateMfskTones(SampleSpan data, MfskFrame& f) const {
    const int N = f.N;
    const size_t nsym = f.nsym;
    const size_t m_sz = f.m_sz;
    const auto tones = config_.getMfskToneFreqs();
    const double fs = static_cast<double>(config_.sample_rate);
    f.mag.assign(nsym * m_sz, 0.0);
    f.E.assign(nsym * m_sz, 0.0);
    std::vector<double>& mag = f.mag;
    std::vector<double>& E = f.E;
    // |sum_n e^{j theta n}|^2 / N^2, theta = 2 pi (f_d - f_m) / fs: the rectangular correlator's
    // response to a steady tone off its frequency (the CFO shifts every tone alike; the image term
    // at f_d + f_m is ~2 % of this and is left out).
    f.leak.assign(m_sz * m_sz, 0.0);
    for (size_t d = 0; d < m_sz; ++d) {
        for (size_t m = 0; m < m_sz; ++m) {
            if (m == d) {
                f.leak[d * m_sz + m] = 1.0;
                continue;
            }
            const double x = M_PI * (static_cast<double>(tones[d]) - static_cast<double>(tones[m])) / fs;
            const double den = static_cast<double>(N) * std::sin(x);
            const double g = std::abs(den) > 1e-12 ? std::sin(static_cast<double>(N) * x) / den : 1.0;
            f.leak[d * m_sz + m] = g * g;
        }
    }
    for (size_t s = 0; s < nsym; ++s) {
        const float* sym = data.data() + s * static_cast<size_t>(N);
        double cfo_phase0 = 0.0;
        if (corr_cfo_hz_ != 0.0f && corr_origin_ != nullptr) {
            cfo_phase0 = corr_origin_phase_ + 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                                                  static_cast<double>(sym - corr_origin_) / fs;
        }
        for (size_t m = 0; m < m_sz; ++m) {
            const double w = 2.0 * M_PI * (static_cast<double>(tones[m]) +
                                           static_cast<double>(corr_cfo_hz_)) / fs;
            double re = 0.0, im = 0.0;
            double ph = std::fmod(cfo_phase0, 2.0 * M_PI);
            for (int i = 0; i < N; ++i) {
                re += static_cast<double>(sym[i]) * std::cos(ph);
                im -= static_cast<double>(sym[i]) * std::sin(ph);
                ph += w;
            }
            E[s * m_sz + m] = re * re + im * im;
            mag[s * m_sz + m] = std::sqrt(E[s * m_sz + m]);
        }
    }
}

// The frame's noise per tone (the median of the non-maximal tone energies, or the per-symbol
// profile's mean when it measures one) and its frame-wide signal energy a2.
void MultiCarrierDPSKDemodulator::estimateMfskNoiseAndSignal(MfskFrame& f) {
    const int M = f.M;
    const size_t nsym = f.nsym;
    const size_t m_sz = f.m_sz;
    const std::vector<double>& E = f.E;
    double& s2 = f.s2;
    NoiseLevelProfile& noise_prof = f.noise_prof;
    std::vector<double>& s2_sym = f.s2_sym;
    std::vector<double> rest;
    rest.reserve(nsym * (m_sz - 1));
    // The noise is read from the energies with the strongest tone's cross-talk taken out of the
    // others (MfskFrame::leak): left in, it floored the noise at ~-33 dB of the tone and capped
    // the data-aided SNR (in-band 22 dB at a 35 dB channel, -1.2 dB at 9 dB). Its own energy
    // carries noise, so the subtraction takes |g|^2 of that noise too: <= 0.003 dB.
    const bool have_leak = f.leak.size() == m_sz * m_sz;
    std::vector<double>& En = f.En;
    En = E;
    double sum_all = 0.0, leak_sum = 0.0;
    for (size_t s = 0; s < nsym; ++s) {
        const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
        const size_t mx = static_cast<size_t>(std::max_element(b, b + M) - b);
        for (size_t m = 0; m < static_cast<size_t>(M); ++m) {
            sum_all += E[s * m_sz + m];
            if (m == mx) continue;
            if (have_leak) {
                const double k = f.leak[mx * m_sz + m];
                leak_sum += k;
                En[s * m_sz + m] = std::max(E[s * m_sz + m] - E[s * m_sz + mx] * k, 0.0);
            }
            rest.push_back(En[s * m_sz + m]);
        }
    }
    const auto mid = rest.begin() + static_cast<std::ptrdiff_t>(rest.size() / 2);
    std::nth_element(rest.begin(), mid, rest.end());
    s2 = std::max(*mid / std::log(2.0), 1e-30);
    // Each symbol's own noise (INV-MCDPSK-NOISE-BINS-001): the tones other than the strongest
    // carry only noise. The frame-wide median above is the noise BETWEEN atmospheric crashes.
    noise_prof = mfskNoiseProfile(En, nsym, m_sz);
    if (noise_prof.valid) {
        s2 = std::max(noise_prof.mean, 1e-30);
        s2_sym = noise_prof.shrunk;
        for (auto& v : s2_sym) v = std::max(v, 1e-3 * s2);
    }
    // The tone's energy over all the correlators is its own times (1 + its cross-talk).
    const double spread = 1.0 + (nsym > 0 ? leak_sum / static_cast<double>(nsym) : 0.0);
    f.a2 = std::max((sum_all / static_cast<double>(nsym) - static_cast<double>(M) * s2) / spread,
                    1e-3 * s2);
}

// Each tone's own noise and signal levels (INV-MFSK-TONE-LLR-001). The frame's levels hold every
// tone alike; a receive filter narrower than the tone band (300-1800 Hz removes 6 of the 16 tones,
// signal and noise), a notch, or a transmitter's cut (signal only) does not. With one noise and one
// signal level a removed tone - near-silent - scored a log-likelihood of about -a2/s2 whenever it
// was sent, so the decoder excluded the tone that was sent: through 300-1800 Hz the 16-FSK CONNECT
// decoded 0-2 times in 30 at 20 dB (BUG-HANDSHAKE-CARRIERS-OUTSIDE-FILTER).
//   Noise: a tone's cells that are not their symbol's strongest hold noise only, E / n_s there is
//     exponential with mean g_m (n_s the symbol's noise): g_m = median / ln 2, relative estimation
//     variance 1 / (n ln^2 2). Relative to n_s, so the order statistic's bias under a shaped band
//     (n_s counts the removed tones' near-zero cells) cancels in n_s g_m.
//   Signal: the tones are not orthogonal (133 Hz apart over a 21.3 ms symbol, 2.84 bins: the nearest
//     leaks -25.6 dB into a tone's correlator), so a tone's cells hold its own signal when it was
//     sent and its neighbours' leakage when it was not - above a removed tone's filtered noise, a
//     leak read as the tone's own signal made it win whenever its passband neighbour was sent.
//     Scrambled data sends each tone 1/M of the time: M (mean over the frame - mean over the cells
//     the tone did not win) = A_m^2 minus the mean leak; a tone that never wins - removed - has
//     none. Estimation variance M^2 Var / nsym (the count's spread included). Used as a SHAPE on
//     the frame's a2 (unbiased at any SNR; this difference loses the cells a low SNR's noise
//     peak won).
// Both are shrunk toward their means, each tone by its OWN estimation variance (empirical Bayes,
// heteroscedastic: beta_m = tau^2 / (tau^2 + V_m), tau^2 the spread beyond the mean V). One shared
// variance pulled a removed tone's precise near-zero signal up to ~16 % of the mean, over its own
// noise ~10 dB under the passband's (the window's sidelobes): it claimed the passband's SNR and
// excluded itself whenever it was sent. Tones alike (tau^2 = 0) keep the frame's signal level and
// about its noise.
namespace {
// Heteroscedastic empirical Bayes (INV-MFSK-TONE-LLR-001): raw[m] with estimation variance V[m],
// shrunk toward their mean by beta_m = tau^2 / (tau^2 + V[m]), tau^2 = max(0, spread - mean V).
// Empty when there is nothing to shrink toward (fewer than 8 values, a non-positive mean).
std::vector<double> shrinkEachByOwnVariance(const std::vector<double>& raw, const std::vector<double>& V) {
    const size_t n = raw.size();
    if (n < 8 || V.size() != n) return {};
    double mu = 0.0, vbar = 0.0;
    for (size_t m = 0; m < n; ++m) {
        mu += raw[m];
        vbar += V[m];
    }
    mu /= static_cast<double>(n);
    vbar /= static_cast<double>(n);
    if (!(mu > 0.0)) return {};
    double spread = 0.0;
    for (double x : raw) spread += (x - mu) * (x - mu);
    spread /= static_cast<double>(n);
    const double tau2 = std::max(0.0, spread - vbar);
    std::vector<double> out(n, mu);
    if (tau2 > 0.0) {
        for (size_t m = 0; m < n; ++m) out[m] = mu + tau2 / (tau2 + V[m]) * (raw[m] - mu);
    }
    return out;
}
}  // namespace

void MultiCarrierDPSKDemodulator::estimateMfskToneLevels(MfskFrame& f) {
    f.tone_g.clear();
    f.tone_a2.clear();
    const size_t nsym = f.nsym;
    const size_t m_sz = f.m_sz;
    if (m_sz < 8 || nsym < 16) return;
    // The tones' noise gains and lost energies come from the cross-talk-free energies, the domain
    // the frame's noise was read in (estimateMfskNoiseAndSignal); the strongest tone's own energy
    // is the same in both.
    const std::vector<double>& E = f.En.size() == f.E.size() ? f.En : f.E;
    const double ln2 = std::log(2.0);
    std::vector<std::vector<double>> cells(m_sz);
    for (auto& c : cells) c.reserve(nsym);
    for (size_t s = 0; s < nsym; ++s) {
        const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
        const size_t mx =
            static_cast<size_t>(std::max_element(b, b + static_cast<std::ptrdiff_t>(m_sz)) - b);
        const double ns = f.noise_at(s);
        for (size_t m = 0; m < m_sz; ++m) {
            if (m != mx) cells[m].push_back(E[s * m_sz + m] / ns);
        }
    }
    std::vector<double> g(m_sz), vg(m_sz);
    for (size_t m = 0; m < m_sz; ++m) {
        auto& c = cells[m];
        if (c.size() < 8) return;
        const auto mid = c.begin() + static_cast<std::ptrdiff_t>(c.size() / 2);
        std::nth_element(c.begin(), mid, c.end());
        g[m] = *mid / ln2;
        vg[m] = g[m] * g[m] / (ln2 * ln2 * static_cast<double>(c.size()));
    }
    const std::vector<double> gs = shrinkEachByOwnVariance(g, vg);
    if (gs.empty()) return;
    double g_mean = 0.0;
    for (double x : gs) g_mean += x / static_cast<double>(m_sz);
    f.tone_g.resize(m_sz);
    for (size_t m = 0; m < m_sz; ++m) f.tone_g[m] = std::max(gs[m], 1e-6 * g_mean);

    const double M = static_cast<double>(m_sz);
    const double K = static_cast<double>(nsym);
    std::vector<double> lost_sum(m_sz, 0.0);
    std::vector<int> lost_n(m_sz, 0);
    for (size_t s = 0; s < nsym; ++s) {
        const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
        const size_t mx =
            static_cast<size_t>(std::max_element(b, b + static_cast<std::ptrdiff_t>(m_sz)) - b);
        for (size_t m = 0; m < m_sz; ++m) {
            if (m == mx) continue;
            lost_sum[m] += E[s * m_sz + m];
            ++lost_n[m];
        }
    }
    std::vector<double> a(m_sz), va(m_sz);
    for (size_t m = 0; m < m_sz; ++m) {
        if (lost_n[m] < 8) return;
        const double lost = lost_sum[m] / lost_n[m];
        double sum = 0.0, sum2 = 0.0;
        for (size_t s = 0; s < nsym; ++s) {
            const double x = E[s * m_sz + m] - lost;
            sum += x;
            sum2 += x * x;
        }
        const double mean = sum / K;
        a[m] = M * mean;
        va[m] = M * M * std::max(0.0, sum2 / K - mean * mean) / K;
    }
    const std::vector<double> as = shrinkEachByOwnVariance(a, va);
    if (as.empty()) return;  // no signal over the estimation noise: the frame's a2
    double a_mean = 0.0;
    for (double x : as) a_mean += x / static_cast<double>(m_sz);
    if (!(a_mean > 0.0)) return;
    f.tone_a2.resize(m_sz);
    for (size_t m = 0; m < m_sz; ++m) f.tone_a2[m] = f.a2 * std::max(as[m] / a_mean, 1e-4);
}

// The amplitude EM's weights (INV-MFSK-TONE-LLR-001). A cell's amplitude is its tone's level times a
// fade factor rho (time and neighbouring tones, as before): rho's weighted least squares over the
// window weighs a cell of tone m by c_m = A_m^2 / Var(E), Var(E) ~ n_m (2 A_m^2 + n_m), n_m = s2 g_m.
// A tone the transmitter cut (A ~ 0) then adds nothing; a tone the receive filter scaled (A and n
// alike) counts as a passband one. The prior is one typical cell at rho = 1. Tones alike: c is one
// value and the update is the former (sum post (E - n) + a2) / (sum post + 1).
MultiCarrierDPSKDemodulator::MfskToneWeights MultiCarrierDPSKDemodulator::mfskToneWeights(
    const std::vector<double>& tone_g, const std::vector<double>& tone_a2, double s2, double a2,
    size_t m_sz) {
    MfskToneWeights w;
    w.c.resize(m_sz);
    double sum = 0.0;
    for (size_t m = 0; m < m_sz; ++m) {
        const double a = m < tone_a2.size() ? tone_a2[m] : a2;
        const double n = s2 * (m < tone_g.size() ? tone_g[m] : 1.0);
        w.c[m] = (a > 0.0 && n > 0.0) ? a / (n * (2.0 * a + n)) : 0.0;
        sum += w.c[m] * a;
    }
    w.prior = m_sz > 0 ? sum / static_cast<double>(m_sz) : 0.0;
    return w;
}

// The frame's tone observations for joint combining (lastMfskObservation) and its noise level.
void MultiCarrierDPSKDemodulator::publishMfskObservation(const MfskFrame& f) {
    const int M = f.M;
    const int N = f.N;
    const size_t nsym = f.nsym;
    const std::vector<double>& E = f.E;
    const std::vector<double>& mag = f.mag;
    const double s2 = f.s2;
    const std::vector<double>& s2_sym = f.s2_sym;
    const NoiseLevelProfile& noise_prof = f.noise_prof;
    const double a2 = f.a2;
    last_mfsk_observation_.tones = M;
    last_mfsk_observation_.symbols = nsym;
    last_mfsk_observation_.E = E;
    last_mfsk_observation_.mag = mag;
    last_mfsk_observation_.s2 = s2;
    last_mfsk_observation_.s2_sym = s2_sym;
    last_mfsk_observation_.a2 = a2;
    last_mfsk_observation_.tone_g = f.tone_g;
    last_mfsk_observation_.tone_a2 = f.tone_a2;
    last_mfsk_observation_.silent.clear();
    noise_bin_level_cv_ = static_cast<float>(noise_prof.levelCv());
    if (noise_prof.valid) {
        // The tone correlator (an unnormalized sum over n samples) of white noise of variance v per
        // sample has energy n v.
        last_noise_var_per_sample_ = s2 / static_cast<double>(N);
        last_noise_levels_.resize(s2_sym.size());
        for (size_t k = 0; k < s2_sym.size(); ++k) last_noise_levels_[k] = s2_sym[k] / s2;
    }
}

// EM over the frame: the sent tone's posterior under the current amplitudes, then each tone's
// amplitude from its posterior-weighted excess energy over +-kWin symbols and the neighbouring tones.
void MultiCarrierDPSKDemodulator::estimateMfskToneAmplitudes(MfskFrame& f) {
    const int M = f.M;
    const size_t nsym = f.nsym;
    const size_t m_sz = f.m_sz;
    const std::vector<double>& E = f.E;
    constexpr long kWin = 12;
    constexpr int kEmIterations = 2;
    const MfskToneWeights wt = mfskToneWeights(f.tone_g, f.tone_a2, f.s2, f.a2, m_sz);
    f.amp.assign(nsym * m_sz, 0.0);
    for (size_t s = 0; s < nsym; ++s) {
        for (size_t m = 0; m < m_sz; ++m) f.amp[s * m_sz + m] = std::sqrt(f.toneA2(m));
    }
    f.lam.assign(m_sz, 0.0);
    f.post.assign(nsym * m_sz, 0.0);
    std::vector<double>& amp = f.amp;
    const std::vector<double>& lam = f.lam;
    std::vector<double>& post = f.post;
    for (int it = 0; it < kEmIterations; ++it) {
        for (size_t s = 0; s < nsym; ++s) {
            const double mx = f.metrics(s);
            double z = 0.0;
            for (size_t m = 0; m < m_sz; ++m) z += std::exp(lam[m] - mx);
            for (size_t m = 0; m < m_sz; ++m) post[s * m_sz + m] = std::exp(lam[m] - mx) / z;
        }
        for (size_t s = 0; s < nsym; ++s) {
            for (size_t m = 0; m < m_sz; ++m) {
                double num = wt.prior, den = wt.prior;
                for (long ds = -kWin; ds <= kWin; ++ds) {
                    const long ss = static_cast<long>(s) + ds;
                    if (ss < 0 || ss >= static_cast<long>(nsym)) continue;
                    for (long dm = -1; dm <= 1; ++dm) {
                        const long mm = static_cast<long>(m) + dm;
                        if (mm < 0 || mm >= M) continue;
                        const size_t um = static_cast<size_t>(mm);
                        const size_t i = static_cast<size_t>(ss) * m_sz + um;
                        num += post[i] * wt.c[um] * (E[i] - f.noise_at(static_cast<size_t>(ss), um));
                        den += post[i] * wt.c[um] * f.toneA2(um);
                    }
                }
                const double rho = den > 0.0 ? num / den : 1.0;
                amp[s * m_sz + m] = std::sqrt(f.toneA2(m) * std::max(rho, 0.01));
            }
        }
    }
}

// The bit LLRs: log-sum-exp of the tone metrics over the tones carrying each bit value.
std::vector<float> MultiCarrierDPSKDemodulator::computeMfskSoftBits(MfskFrame& f, int bps) {
    const int M = f.M;
    const size_t nsym = f.nsym;
    const std::vector<double>& lam = f.lam;
    std::vector<float> soft_bits;
    soft_bits.reserve(nsym * static_cast<size_t>(bps));
    for (size_t s = 0; s < nsym; ++s) {
        f.metrics(s);
        for (int b = 0; b < bps; ++b) {
            double l0 = -1e300, l1 = -1e300;
            for (int m = 0; m < M; ++m) {
                double& acc = ((m >> (bps - 1 - b)) & 1) ? l1 : l0;
                const double v = lam[static_cast<size_t>(m)];
                acc = (acc < v) ? v + std::log1p(std::exp(acc - v))
                                : acc + std::log1p(std::exp(v - acc));
            }
            soft_bits.push_back(static_cast<float>(std::clamp(l0 - l1, -20.0, 20.0)));
        }
    }
    return soft_bits;
}

// Fading index, noise-corrected. At the decided tone E = |a + n|^2 with n ~ CN(0, s2): without
// fading E has mean a^2 + s2 and variance 2 a^2 s2 + s2^2. Only the variance beyond that is the
// channel's. Temporal (INV-MFSK-TONE-TEMPORAL-001, 2026-12-11): the excess variance of E about EACH
// TONE'S OWN MEAN, pooled over the tones (confident symbols only, so a wrong tone decision is not
// read as a fade), as an amplitude CV ~ power CV / 2. One tone per symbol: about the frame mean, a
// receiver's IF filter (a fixed gain per tone) read as time variation - 0.003 -> 0.07 behind 2.8 kHz,
// 0.11 behind 300-2400 at 30 dB AWGN (BUG-FADING-INDEX-IF-FILTER). The tone means are estimated from
// the same cells: tone m's n_m cells give SS_m = sum (E - mean_m)^2 with E[SS_m] = (n_m - 1) Var_m
// exactly (independent cells), so the pooled numerator sum_m [SS_m - (n_m - 1) v_m] has mean ZERO on a
// non-fading channel for any n_m - 16-FSK and 16-FSK-F frames alike - where v_m, the noise's share
// of tone m's cell variance, is linear in the tone's signal estimate (so unbiased with it). Tones
// seen once carry no within-tone degree of freedom and drop out. Frequency:
// the per-tone mean powers' spread beyond their estimation variance. At low SNR the raw
// amplitude spread is all noise: uncorrected, AWGN reads 0.55-0.8 (a fading class) at -4..-10 dB,
// which moves the connect pick to its fading threshold.
void MultiCarrierDPSKDemodulator::updateMfskFadingIndices(const MfskFrame& f) {
    const size_t nsym = f.nsym;
    const size_t m_sz = f.m_sz;
    const std::vector<double>& E = f.E;
    const double s2 = f.s2;
    const NoiseLevelProfile& noise_prof = f.noise_prof;
    const std::vector<double>& post = f.post;
    std::vector<double> tone_sum(m_sz, 0.0), tone_sq(m_sz, 0.0);
    std::vector<int> tone_n(m_sz, 0);
    std::vector<ZGroup> z_groups(m_sz);  // each tone's decided cells (INV-MCDPSK-TEMPORAL-Z-001)
    double e_sum = 0.0;
    int n_conf = 0;
    for (size_t s = 0; s < nsym; ++s) {
        size_t best = 0;
        for (size_t m = 1; m < m_sz; ++m) {
            if (post[s * m_sz + m] > post[s * m_sz + best]) best = m;
        }
        if (post[s * m_sz + best] < 0.9) continue;
        const double e = E[s * m_sz + best];
        e_sum += e;
        ++n_conf;
        tone_sum[best] += e;
        tone_sq[best] += e * e;
        ++tone_n[best];
        z_groups[best].cells.push_back({s, e, f.noise_at(s, best)});
    }
    temporal_fading_index_ = 0.0f;
    temporal_fading_z_ = std::numeric_limits<float>::quiet_NaN();
    temporal_fading_z_design_ = temporal_fading_z_design_sd_ = temporal_fading_z_design_skew_ = std::numeric_limits<float>::quiet_NaN();
    carrier_magnitudes_.assign(m_sz, 0.0f);
    if (n_conf >= 8) {
        const double mean_e = e_sum / n_conf;
        const double a2_hat = std::max(mean_e - s2, 1e-3 * s2);
        // The part of the decided tone's power variance the noise explains - its swing
        // included (a crash is not a fade).
        const double noise_var = noise_prof.valid ? noise_prof.noiseVarianceOfPower(1.0, a2_hat)
                                                  : 2.0 * a2_hat * s2 + s2 * s2;
        double excess_ss = 0.0;
        int dof = 0;
        for (size_t m = 0; m < m_sz; ++m) {
            if (tone_n[m] < 2) continue;
            const double mean_m = tone_sum[m] / tone_n[m];
            const double g_m = f.tone_g.empty() ? 1.0 : f.tone_g[m];
            const double a2_m = std::max(mean_m - s2 * g_m, 1e-3 * s2);
            const double v_m = noise_prof.valid ? noise_prof.noiseVarianceOfPower(g_m, a2_m)
                                                : 2.0 * a2_m * s2 * g_m + s2 * s2 * g_m * g_m;
            const double ss_m = std::max(0.0, tone_sq[m] - tone_n[m] * mean_m * mean_m);
            excess_ss += ss_m - (tone_n[m] - 1) * v_m;
            dof += tone_n[m] - 1;
        }
        const double fade_var = dof > 0 ? std::max(0.0, excess_ss / dof) : 0.0;
        temporal_fading_index_ = static_cast<float>(0.5 * std::sqrt(fade_var) / a2_hat);
        const std::vector<float> tone_f = config_.getMfskToneFreqs();
        for (size_t m = 0; m < m_sz; ++m) z_groups[m].freq_hz = m < tone_f.size() ? tone_f[m] : 0.0;
        double edge = std::numeric_limits<double>::infinity();
        for (const ZGroup& grp : z_groups)
            for (const ZCell& x : grp.cells)
                if (x.noise > 0.0) edge = std::min(edge, (x.p - x.noise) / x.noise);
        setTemporalZ(z_groups, nsym, std::isfinite(edge) ? edge : std::numeric_limits<double>::quiet_NaN());
        // Per-tone mean power minus the noise, shrunk toward the frame mean by its estimation
        // variance (tones seen few times carry little evidence).
        double tone_var_sum = 0.0, est_var_sum = 0.0;
        int tones_used = 0;
        for (size_t m = 0; m < m_sz; ++m) {
            if (tone_n[m] < 2) continue;
            const double p_m = tone_sum[m] / tone_n[m] - s2;
            tone_var_sum += (p_m - a2_hat) * (p_m - a2_hat);
            est_var_sum += noise_var / tone_n[m];
            ++tones_used;
        }
        const double freq_cv =
            tones_used >= 3
                ? std::sqrt(std::max(0.0, (tone_var_sum - est_var_sum) / tones_used)) / a2_hat
                : 0.0;
        // carrier_magnitudes_ feeds getFrequencyFadingIndex() (CV of its entries): encode the
        // corrected power CV as amplitudes 1 +- cv/2 alternating, which have exactly that CV.
        for (size_t m = 0; m < m_sz; ++m) {
            carrier_magnitudes_[m] =
                static_cast<float>(1.0 + ((m % 2) ? 0.5 : -0.5) * freq_cv);
        }
    }
}

// Data-aided in-band SNR: Es/N0 = a^2 / s2 per symbol, over the in-band noise bandwidth
// (in_band::noiseBandwidthHz, the reference FIR's) - then reported DBPSK-EQUIVALENT
// (snr_scale::kMfskOverDbpskReadingDb): every MC-DPSK threshold (the connect pick, the follow's
// crossings) is calibrated on the DPSK frames' readings, and a 16-FSK frame carries more average power at
// the same peak.
// The RATIO OF THE MEANS (mean signal over the frame's mean noise, crashes at their power). The
// reading decides OFDM entry and the up-crossing, and OFDM's decoder knows no per-symbol noise:
// under crashes its effective SNR is the mean, not the capacity-equivalent one these metrics
// extract (NoiseLevelProfile::effectiveSnr credits a 40m power-line bed's quiet into a
// premature crossing: 0 dB, 304 s against 177 s staying on MC-DPSK).
void MultiCarrierDPSKDemodulator::updateMfskDataAidedSNR(const MfskFrame& f) {
    const double s2 = f.s2;
    const double a2 = f.a2;
    // The tones' power as the reference filter passes it (in_band::powerResponse; tones used alike).
    const double snr_inband = (a2 / s2) * static_cast<double>(config_.getSymbolRate()) *
                              in_band::meanPowerResponse(config_.getMfskToneFreqs(), config_.sample_rate) /
                              in_band::noiseBandwidthHz(config_.sample_rate);
    last_data_aided_snr_valid_ = false;
    if (snr_inband > 0.0 && std::isfinite(snr_inband)) {
        last_data_aided_snr_db_ = std::clamp(
            static_cast<float>(10.0 * std::log10(snr_inband)) - snr_scale::kMfskOverDbpskReadingDb,
            -20.0f, 60.0f);
        last_data_aided_snr_valid_ = true;
    }
}

// One DPSK frame as demodulateSoft's steps hand it on: pass 1's per-symbol observations, the
// residual rotation fitted to them and the phase-noise accumulators the LLR scale comes from.
struct MultiCarrierDPSKDemodulator::DpskFrame {
    int num_symbols = 0;
    // Track per-carrier magnitudes for fading detection
    std::vector<float> carrier_mag_sum;
    // Per-symbol total magnitude for silence detection
    std::vector<float> sym_total_mag;
    // Cache differential phases for two-pass demodulation
    std::vector<float> cached_phases;
    // Complex symbols per carrier, for the noise-corrected temporal fading index.
    std::vector<Complex> cached_syms;
    // Phase noise estimation accumulators
    float noise_sum = 0.0f;
    int noise_count = 0;
    // The noise the decoder sees, per symbol: the bins between the carriers
    // (INV-MCDPSK-NOISE-BINS-001, noiseBinPowers).
    size_t n_bins = 0;
    std::vector<double> noise_bins;
    // The residual rotation removed from the cached phases: per carrier the fitted dial + clock
    // term (fitClockOffsetRotation), per symbol the tracked common-phase jitter
    // (trackCommonPhaseJitter). Zero where there is nothing to correct.
    std::vector<float> theta_c;
    std::vector<float> psi_per_sym;
};

std::vector<float> MultiCarrierDPSKDemodulator::demodulateSoft(SampleSpan data) {
    last_noise_levels_.clear();
    last_carrier_factors_.clear();
    last_noise_var_per_sample_ = 0.0;
    if (config_.isMfsk()) {
        return demodulateMfskSoft(data);
    }
    const size_t n = static_cast<size_t>(std::max(config_.samples_per_symbol, 0));
    const size_t nsym = n > 0 ? data.size() / n : 0;
    const std::vector<uint8_t> silent = digitalSilenceSymbols(data, n, nsym);
    const bool reference_silent = reference_silent_;
    if (silent.empty() && !reference_silent) return demodulateDpskSpan(data);
    // A trailing silent run is cut before the demodulation (no statistic reads it); silent symbols
    // and every symbol whose differential reference was silent come out as erasures.
    const size_t heard = heardPrefixSymbols(silent, nsym);
    const size_t bps = static_cast<size_t>(config_.bitsPerSymbolTime());
    std::vector<float> bits;
    if (heard > 0) {
        bits = demodulateDpskSpan(data.first(heard * n));
    } else {
        last_data_aided_snr_valid_ = false;  // nothing heard: no SNR reading of this frame
    }
    if (bits.size() > heard * bps) bits.resize(heard * bps);
    auto erase = [&](size_t s) {
        for (size_t b = 0; b < bps && s * bps + b < bits.size(); ++b) bits[s * bps + b] = 0.0f;
    };
    if (reference_silent && heard > 0) erase(0);
    for (size_t s = 0; s < heard; ++s) {
        if (s < silent.size() && silent[s]) {
            erase(s);
            if (s + 1 < heard) erase(s + 1);
        }
    }
    bits.resize(nsym * bps, 0.0f);
    // The next block's first symbol is differenced against this span's last: a silent end (or a
    // wholly silent span after a silent reference) leaves it no reference.
    reference_silent_ = heard < nsym || (heard == 0 && reference_silent);
    return bits;
}

std::vector<float> MultiCarrierDPSKDemodulator::demodulateDpskSpan(SampleSpan data) {
    reference_silent_ = false;
    DpskFrame frame;
    frame.num_symbols = data.size() / config_.samples_per_symbol;

    // Pass 1: Demodulate all symbols, cache phases, estimate phase noise
    demodulateDifferentialPhases(data, frame);

    // The residual rotation the upstream CFO correction leaves: a per-carrier dial + clock
    // term, then a per-symbol common-phase jitter.
    const bool clock_corr_active = fitClockOffsetRotation(frame);
    const bool jitter_corr_active = trackCommonPhaseJitter(frame);

    // Pass-1 (uncorrected) noise statistics, kept for the UNTRACKED soft bits below.
    const float untracked_noise_sum = frame.noise_sum;
    const int untracked_noise_count = frame.noise_count;

    // When residual correction is active, recompute the phase-noise variance from the
    // CORRECTED residuals so the LLR scale stays calibrated (lower residual noise ->
    // higher confidence). When inactive this is skipped and pass-1's value is used.
    if (clock_corr_active || jitter_corr_active) {
        remeasureCorrectedPhaseNoise(frame);
    }

    std::vector<float> soft_bits = computeSoftBits(frame, clock_corr_active || jitter_corr_active,
                                                   untracked_noise_sum, untracked_noise_count);

    const int valid_symbols = excludeTrailingSilence(frame);

    updateFadingIndices(frame, valid_symbols);

    updateDataAidedSNREstimate(frame.cached_phases, frame.theta_c, frame.psi_per_sym, valid_symbols);

    return soft_bits;
}

// Pass 1: every symbol's carrier correlations and noise-bin powers; each carrier's differential
// phase against the previous symbol (advancing prev_symbols_) and its distance to the nearest
// constellation point, accumulated as the frame's phase noise.
void MultiCarrierDPSKDemodulator::demodulateDifferentialPhases(SampleSpan data, DpskFrame& f) {
    const int num_symbols = f.num_symbols;
    f.carrier_mag_sum.assign(config_.num_carriers, 0.0f);
    f.sym_total_mag.assign(num_symbols, 0.0f);
    f.cached_phases.assign(num_symbols * config_.num_carriers, 0.0f);
    f.cached_syms.assign(static_cast<size_t>(num_symbols) * config_.num_carriers, Complex(0.0f, 0.0f));
    f.noise_sum = 0.0f;
    f.noise_count = 0;
    std::vector<float>& carrier_mag_sum = f.carrier_mag_sum;
    std::vector<float>& sym_total_mag = f.sym_total_mag;
    std::vector<float>& cached_phases = f.cached_phases;
    std::vector<Complex>& cached_syms = f.cached_syms;
    float& noise_sum = f.noise_sum;
    int& noise_count = f.noise_count;

    const NoiseBinPlan& noise_plan = noiseBinPlan();
    f.n_bins = noise_plan.valid ? noise_plan.freqs_hz.size() : 0;
    const size_t n_bins = f.n_bins;
    f.noise_bins.assign(static_cast<size_t>(num_symbols) * n_bins, 0.0);
    std::vector<double>& noise_bins = f.noise_bins;

    for (int sym = 0; sym < num_symbols; sym++) {
        const float* sym_data = data.data() + sym * config_.samples_per_symbol;
        if (n_bins > 0) {
            noiseBinPowers(sym_data, noise_plan,
                           noise_bins.data() + static_cast<size_t>(sym) * n_bins);
        }

        for (int c = 0; c < config_.num_carriers; c++) {
            Complex current = demodulateOneSymbol(sym_data, c);
            float mag = std::abs(current);
            cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c] = current;

            sym_total_mag[sym] += mag;

            // Accumulate magnitude for fading detection
            carrier_mag_sum[c] += mag;

            Complex normalized = (mag > 0.0001f) ? current / mag : Complex(1.0f, 0.0f);
            Complex diff = normalized * std::conj(prev_symbols_[c]);
            prev_symbols_[c] = normalized;

            float phase = std::arg(diff);
            cached_phases[sym * config_.num_carriers + c] = phase;

            // Estimate phase noise: find nearest ideal constellation point
            if (config_.bits_per_symbol == 2) {
                // DQPSK ideal phases: ±π/4, ±3π/4
                // Quantize to nearest multiple of π/2, offset by π/4
                float shifted = phase - (float)M_PI / 4.0f;
                float nearest_idx = std::round(shifted / ((float)M_PI / 2.0f));
                float ideal_phase = nearest_idx * (float)M_PI / 2.0f + (float)M_PI / 4.0f;
                float phase_error = phase - ideal_phase;
                // Wrap to [-π, π]
                while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
                while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
                noise_sum += phase_error * phase_error;
                noise_count++;
            } else {
                // DBPSK ideal phases: 0, π
                float nearest_idx = std::round(phase / (float)M_PI);
                float ideal_phase = nearest_idx * (float)M_PI;
                float phase_error = phase - ideal_phase;
                while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
                while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
                noise_sum += phase_error * phase_error;
                noise_count++;
            }
        }
    }
}

// --- Sample-clock-offset + residual-CFO tracking (multi-carrier-native) ---
// A transmit/receive sample-CLOCK mismatch (ppm) is physically distinct from a
// dial/carrier-frequency offset. A clock offset eps rotates each carrier's
// per-symbol differential phase by 2*pi*f_c*eps*T_sym -- PROPORTIONAL to the
// carrier frequency f_c -- whereas a dial CFO rotates every carrier by the SAME
// constant. The upstream single-band CFO correction removes only the constant
// part, leaving a frequency-proportional residual that this fixed integer symbol
// grid cannot otherwise track, so the tail of a multi-second frame decodes to
// garbage on a real soundcard pair (the asymmetric handshake failure that never
// appears in the shared-clock simulator, where both stations share one clock).
//
// Recover it with NO per-modulation magic constant: decision-direct each carrier's
// mean residual differential phase (circular mean, wrap-robust), then do a
// magnitude-weighted least-squares fit  residual(f) = a + b*f  across carriers.
// Intercept a = residual dial-CFO term; slope b = clock offset. Subtract the FITTED
// per-carrier rotation theta_c = a + b*f_c from every symbol -- removing both terms
// by construction for DBPSK and DQPSK alike (the MC-DPSK phase constellations). Deadband-gated: when the fit is ~0
// (the simulator, or a well-clocked pair) theta_c == 0 and this is a strict no-op,
// so existing behavior and tests are unchanged.
// Sets f.theta_c; true when the correction is applied.
bool MultiCarrierDPSKDemodulator::fitClockOffsetRotation(DpskFrame& f) const {
    const int num_symbols = f.num_symbols;
    const std::vector<float>& cached_phases = f.cached_phases;
    const std::vector<float>& carrier_mag_sum = f.carrier_mag_sum;
    f.theta_c.assign(config_.num_carriers, 0.0f);
    std::vector<float>& theta_c = f.theta_c;
    bool clock_corr_active = false;
    if (config_.track_clock_offset && num_symbols >= 8 && config_.num_carriers >= 3) {
        const float two_pi = 2.0f * (float)M_PI;
        const float quad = (float)M_PI / 2.0f;
        std::vector<float> resid(config_.num_carriers, 0.0f);
        std::vector<float> wgt(config_.num_carriers, 0.0f);
        for (int c = 0; c < config_.num_carriers; c++) {
            Complex acc(0.0f, 0.0f);
            for (int sym = 0; sym < num_symbols; sym++) {
                float phase = cached_phases[sym * config_.num_carriers + c];
                float r;
                if (config_.bits_per_symbol == 2) {
                    float shifted = phase - (float)M_PI / 4.0f;
                    float k = std::round(shifted / quad);
                    r = phase - (k * quad + (float)M_PI / 4.0f);
                } else {
                    float k = std::round(phase / (float)M_PI);
                    r = phase - k * (float)M_PI;
                }
                while (r > (float)M_PI) r -= two_pi;
                while (r < -(float)M_PI) r += two_pi;
                acc += std::polar(1.0f, r);
            }
            resid[c] = std::arg(acc);
            // Weight by signal strength AND estimate concentration (|R|/N in [0,1]):
            // faded or noisy carriers (low concentration) contribute little to the fit.
            float conc = std::abs(acc) / (float)num_symbols;
            float mag = carrier_mag_sum[c] / (float)num_symbols;
            wgt[c] = mag * conc;
        }
        double Sw = 0, Sx = 0, Sy = 0, Sxx = 0, Sxy = 0;
        int used = 0;
        for (int c = 0; c < config_.num_carriers; c++) {
            if (wgt[c] <= 1e-6f) continue;
            double w = wgt[c], x = carrier_freqs_[c], y = resid[c];
            Sw += w; Sx += w * x; Sy += w * y; Sxx += w * x * x; Sxy += w * x * y;
            used++;
        }
        if (used >= 3 && Sw > 0.0) {
            double denom = Sw * Sxx - Sx * Sx;
            if (std::abs(denom) > 1e-9) {
                double b = (Sw * Sxy - Sx * Sy) / denom;  // rad / Hz / symbol (clock)
                double a = (Sy - b * Sx) / Sw;            // rad / symbol      (dial CFO)
                float max_theta = 0.0f;
                for (int c = 0; c < config_.num_carriers; c++) {
                    theta_c[c] = (float)(a + b * carrier_freqs_[c]);
                    max_theta = std::max(max_theta, std::abs(theta_c[c]));
                }
                // Deadband ~2 deg/symbol (~0.26 Hz CFO, ~100 ppm at the band edge):
                // below this the fixed grid already tolerates the offset, so do nothing.
                constexpr float kClockDeadbandRad = 0.035f;
                if (max_theta >= kClockDeadbandRad) {
                    clock_corr_active = true;
                    float t_sym = (float)config_.samples_per_symbol / config_.sample_rate;
                    LOG_DEMOD(DEBUG,
                              "MC-DPSK clock-track ACTIVE: dial=%.2f Hz, edge rotation=%.1f deg/sym",
                              (double)((float)a / (two_pi * t_sym)),
                              (double)(max_theta * 180.0f / (float)M_PI));
                } else {
                    std::fill(theta_c.begin(), theta_c.end(), 0.0f);
                }
            }
        }
    }
    return clock_corr_active;
}

// --- Per-symbol common-phase tracking (slow carrier jitter) ---
// A cheap transmitter's oscillator/clock jitter wanders the carrier phase across
// the frame (measured ~+-7 Hz on a real USB dongle). It is COMMON to all carriers
// and time-varying, so the per-frame theta_c above cannot remove it; left in place
// it pushes the DQPSK differential past its +-45 deg decision boundary on the slow
// swings and corrupts the payload while the short chirp survives. Track the common
// differential phase per symbol with a decision-free M-th-power estimate smoothed by a
// centred moving average (no decisions => no cycle slips; see below). Three independent, physically
// grounded gates decide whether to APPLY the result -- so it can help but never hurt
// a frame the untracked demod would have decoded:
//   * coherence  (mean |sum|/sum_w across carriers): a true common jitter is coherent
//     across carriers (~1); per-carrier FADING is incoherent (~0) -> require high
//     coherence, so this tracks jitter without chasing a fading channel.
//   * activity   (RMS of the tracked phase): real jitter swings; a clean channel's
//     few-degree decision-noise wobble does not -> deadband => strict no-op on clean.
//   * lock       (RMS of the per-symbol prediction residual): a slow jitter tracks
//     (small residual); jitter near/above the symbol rate cannot be followed (large
//     residual) -> discard, so near-aliasing fast jitter falls back to untracked.
// Sets f.psi_per_sym; true when the correction is applied.
bool MultiCarrierDPSKDemodulator::trackCommonPhaseJitter(DpskFrame& f) const {
    const int num_symbols = f.num_symbols;
    const std::vector<float>& cached_phases = f.cached_phases;
    const std::vector<float>& carrier_mag_sum = f.carrier_mag_sum;
    const std::vector<float>& theta_c = f.theta_c;
    f.psi_per_sym.assign(num_symbols, 0.0f);
    std::vector<float>& psi_per_sym = f.psi_per_sym;
    bool jitter_corr_active = false;
    if (config_.track_clock_offset && num_symbols >= 8 && config_.num_carriers >= 3) {
        const float two_pi = 2.0f * (float)M_PI;
        // Decision-FREE M-th-power common-phase estimate: raising the differential to
        // the M-th power (M=4 for DQPSK, 2 for DBPSK) annihilates the data modulation,
        // leaving M*(common phase) + a known data constant -- no decisions, so no
        // decision-directed cycle slips. Then LOW-PASS the M-th-power phasor across
        // symbols (centered moving average) BEFORE unwrapping: a narrow window cuts the
        // M-th-power noise (~sqrt(W), so the slow swing unwraps cleanly without
        // noise-induced slips) AND attenuates jitter near/above the symbol rate so it
        // cannot be mis-tracked -- it simply falls below the activity deadband and
        // becomes a no-op. Unwrap toward the previous estimate (slow jitter moves < the
        // M-th-power ambiguity per symbol, so the unwrap is unambiguous).
        const int Mpow = (config_.bits_per_symbol == 2) ? 4 : 2;
        const float Mf = (float)Mpow;
        const float data_const = (config_.bits_per_symbol == 2) ? (float)M_PI : 0.0f;
        const float ambig = two_pi / Mf;        // unwrap ambiguity: pi/2 (DQPSK), pi (DBPSK)
        float wsum = 0.0f;
        for (int c = 0; c < config_.num_carriers; c++) wsum += carrier_mag_sum[c];
        std::vector<Complex> Z(num_symbols, Complex(0.0f, 0.0f));
        for (int sym = 0; sym < num_symbols; sym++) {
            Complex z(0.0f, 0.0f);
            for (int c = 0; c < config_.num_carriers; c++) {
                float ang = Mf * (cached_phases[sym * config_.num_carriers + c] - theta_c[c]);
                z += carrier_mag_sum[c] * std::polar(1.0f, ang);
            }
            Z[sym] = z;
        }
        constexpr int kSmoothHalf = 3;          // +-3 => 7-tap MA, first null ~ baud/7
        float psi = 0.0f;
        double conc_sum = 0.0, dpsi_sq = 0.0, psi_sq = 0.0;
        for (int sym = 0; sym < num_symbols; sym++) {
            Complex zs(0.0f, 0.0f);
            int cnt = 0;
            for (int j = -kSmoothHalf; j <= kSmoothHalf; j++) {
                int s = sym + j;
                if (s >= 0 && s < num_symbols) { zs += Z[s]; ++cnt; }
            }
            float conc = (wsum > 1e-9f) ? std::abs(zs) / ((float)cnt * wsum) : 0.0f;
            float raw = (std::abs(zs) > 1e-12f) ? (std::arg(zs) - data_const) / Mf : psi;
            float cand = raw, d = cand - psi;
            while (d > ambig * 0.5f) { cand -= ambig; d -= ambig; }
            while (d < -ambig * 0.5f) { cand += ambig; d += ambig; }
            float dpsi = cand - psi;
            psi = cand;
            psi_per_sym[sym] = psi;
            conc_sum += conc;
            dpsi_sq += (double)dpsi * dpsi;
            psi_sq += (double)psi * psi;
        }
        const float inv_n = 1.0f / (float)num_symbols;
        float mean_conc = (float)(conc_sum * inv_n);
        float rms_dpsi = (float)std::sqrt(dpsi_sq * inv_n);
        float rms_psi = (float)std::sqrt(psi_sq * inv_n);
        // Apply the correction only when the smoothed M-th-power estimate is trustworthy:
        //   * coherence (mean |sum|/sum_w): high for a true common jitter the loop is
        //     following; LOW for jitter the smoother attenuates / cannot resolve and for
        //     per-carrier fading -> discard => those fall back to untracked (no harm).
        //   * activity (RMS of psi): real swing present, else clean-channel no-op.
        //   * sanity (RMS of psi bounded): a true +-7 Hz jitter is <=~38 deg RMS; a much
        //     larger value means the unwrap slipped/diverged -> discard.
        //   * lock (RMS unwrap step small): per-symbol estimate is smooth.
        // Net: helps slow carrier jitter, provably never corrupts a frame the untracked
        // demod would have decoded.
        constexpr float kCoherenceMin    = 0.40f;  // trackable common jitter vs fading/aliased
        constexpr float kActivityRad     = 0.12f;  // ~7 deg RMS: a real swing is present
        constexpr float kMaxSanePsiRad   = 1.05f;  // ~60 deg RMS ceiling (>physical => diverged)
        constexpr float kLockResidualRad = 0.70f;  // small unwrap step => trackable/slow
        if (mean_conc >= kCoherenceMin && rms_psi >= kActivityRad &&
            rms_psi <= kMaxSanePsiRad && rms_dpsi <= kLockResidualRad) {
            jitter_corr_active = true;
            LOG_DEMOD(DEBUG,
                      "MC-DPSK jitter-track ACTIVE: phaseRMS=%.1f deg coh=%.2f lockResid=%.1f deg",
                      (double)(rms_psi * 180.0f / (float)M_PI), (double)mean_conc,
                      (double)(rms_dpsi * 180.0f / (float)M_PI));
        } else {
            std::fill(psi_per_sym.begin(), psi_per_sym.end(), 0.0f);
        }
    }
    return jitter_corr_active;
}

// The phase-noise accumulators again, over the residuals with theta_c and psi_per_sym removed.
void MultiCarrierDPSKDemodulator::remeasureCorrectedPhaseNoise(DpskFrame& f) const {
    const int num_symbols = f.num_symbols;
    const std::vector<float>& cached_phases = f.cached_phases;
    const std::vector<float>& theta_c = f.theta_c;
    const std::vector<float>& psi_per_sym = f.psi_per_sym;
    float corr_noise_sum = 0.0f;
    int corr_noise_count = 0;
    for (int sym = 0; sym < num_symbols; sym++) {
        for (int c = 0; c < config_.num_carriers; c++) {
            float phase = cached_phases[sym * config_.num_carriers + c]
                          - theta_c[c] - psi_per_sym[sym];
            while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
            while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;
            float phase_error;
            if (config_.bits_per_symbol == 2) {
                float shifted = phase - (float)M_PI / 4.0f;
                float nearest_idx = std::round(shifted / ((float)M_PI / 2.0f));
                float ideal = nearest_idx * (float)M_PI / 2.0f + (float)M_PI / 4.0f;
                phase_error = phase - ideal;
            } else {
                float nearest_idx = std::round(phase / (float)M_PI);
                phase_error = phase - nearest_idx * (float)M_PI;
            }
            while (phase_error > (float)M_PI) phase_error -= 2.0f * (float)M_PI;
            while (phase_error < -(float)M_PI) phase_error += 2.0f * (float)M_PI;
            corr_noise_sum += phase_error * phase_error;
            corr_noise_count++;
        }
    }
    f.noise_sum = corr_noise_sum;
    f.noise_count = corr_noise_count;
}

// The frame's LLRs from its phase-noise variance: when a correction is active the UNTRACKED soft
// bits go to untracked_soft_bits_ (from the pass-1 noise statistics), and the tracked ones are
// returned.
std::vector<float> MultiCarrierDPSKDemodulator::computeSoftBits(const DpskFrame& f, bool corrected,
                                                                float untracked_noise_sum,
                                                                int untracked_noise_count) {
    const int num_symbols = f.num_symbols;
    const std::vector<float>& cached_phases = f.cached_phases;
    const std::vector<float>& theta_c = f.theta_c;
    const std::vector<float>& psi_per_sym = f.psi_per_sym;
    const std::vector<double>& noise_bins = f.noise_bins;
    const size_t n_bins = f.n_bins;
    const float noise_sum = f.noise_sum;
    const int noise_count = f.noise_count;
    std::vector<float> soft_bits;
    soft_bits.reserve(num_symbols * config_.num_carriers * config_.bits_per_symbol);

    // Compute SNR-proportional scale from phase noise variance
    float phase_noise_var = (noise_count > 0) ? noise_sum / noise_count : 0.5f;
    phase_noise_var = std::max(0.01f, phase_noise_var);   // Floor: prevents inf at high SNR
    float scale = 2.0f * std::sqrt(1.0f / phase_noise_var);
    scale = std::min(scale, 20.0f);                        // Cap: prevents overconfident LLRs


    // NO-HARM GUARANTEE. The gates above are heuristics: a tracker that
    // cycle-slips (per-symbol common-phase change beyond the M-th-power unwrap's +-pi/M
    // range, e.g. 5 Hz-peak jitter at 3 Hz) rotates every later symbol by 2 pi/M, which no
    // decision-directed metric can see — the slipped frame looks clean. Only the LDPC can
    // arbitrate, so when a correction is applied the UNTRACKED soft bits are kept too and
    // StreamingDecoder::decodeFrame decodes them if the tracked frame fails.
    // Each symbol's LLRs carry its own noise (INV-MCDPSK-NOISE-BINS-001): w_k is the inverse of
    // the differential observation's noise relative to the frame's mean (noiseLevelWeights).
    // The phase-noise variance is then measured PER UNIT NOISE LEVEL (errors weighted by w_k)
    // and symbol k's scale follows the frame scale's own law, scale ~ var^-1/2 with
    // var_k = var_unit / w_k. Steady noise gives w_k = 1: the former LLRs.
    const std::vector<double> noise_w = noiseLevelWeights(noise_bins, n_bins, num_symbols);
    auto weighted_scale = [&](bool tracked, float unweighted) {
        if (noise_w.empty()) return unweighted;
        double wsum = 0.0;
        long wcount = 0;
        for (int sym = 0; sym < num_symbols; sym++) {
            for (int c = 0; c < config_.num_carriers; c++) {
                float phase = cached_phases[sym * config_.num_carriers + c];
                if (tracked) phase -= theta_c[c] + psi_per_sym[sym];
                const float e = dpskPhaseError(phase);
                wsum += static_cast<double>(e) * e * noise_w[static_cast<size_t>(sym)];
                ++wcount;
            }
        }
        const float var_unit = std::max(0.01f, static_cast<float>(wsum / std::max(wcount, 1L)));
        return 2.0f * std::sqrt(1.0f / var_unit);
    };
    auto symbol_scale = [&](float frame_scale, int sym) {
        const float w = noise_w.empty() ? 1.0f : static_cast<float>(noise_w[static_cast<size_t>(sym)]);
        return frame_scale * std::sqrt(w);
    };
    // Each carrier's LLRs carry its own phase noise too (INV-MCDPSK-CARRIER-LLR-001): a carrier a
    // receive filter removed, a fade's notch, a filter edge's group delay or a steady QRM carrier
    // reads a phase no better than its neighbours' leakage, and one scale per frame gave it the
    // clean carriers' confidence (through a 300-1800 Hz filter 3 of the 8 carriers decided at random
    // with full weight; CHEAP_CARD_ROBUSTNESS_PLAN.md lever 2). var_c, carrier c's phase-error
    // variance per unit noise level (the errors weighted by w_k, as the frame's), is shrunk toward
    // the frame mean by the share of the carriers' spread its estimation does not explain
    // (noiseLevelProfile, empirical Bayes; r = each carrier's own relative estimation variance,
    // (m4 / m2^2 - 1) / K over its K symbols). The frame scale's law then gives carrier c
    // scale x sqrt(mean / var_c). Carriers alike (any flat channel) give beta = 0: a factor of
    // exactly 1, the former LLRs. Fewer than 8 carriers (the 500 Hz profile) keep one scale.
    auto carrier_factors = [&](bool tracked) {
        const int nc = config_.num_carriers;
        std::vector<float> fac(static_cast<size_t>(std::max(nc, 0)), 1.0f);
        if (num_symbols < 8 || nc < 8) return fac;
        std::vector<double> m2(static_cast<size_t>(nc), 0.0), m4(static_cast<size_t>(nc), 0.0);
        for (int sym = 0; sym < num_symbols; sym++) {
            const double w = noise_w.empty() ? 1.0 : noise_w[static_cast<size_t>(sym)];
            for (int c = 0; c < nc; c++) {
                float phase = cached_phases[sym * nc + c];
                if (tracked) phase -= theta_c[c] + psi_per_sym[sym];
                const double e = dpskPhaseError(phase);
                const double x = e * e * w;
                m2[static_cast<size_t>(c)] += x;
                m4[static_cast<size_t>(c)] += x * x;
            }
        }
        const double K = static_cast<double>(num_symbols);
        double r = 0.0;
        for (size_t c = 0; c < m2.size(); c++) {
            m2[c] /= K;
            m4[c] /= K;
            if (m2[c] > 0.0) r += (m4[c] / (m2[c] * m2[c]) - 1.0) / K;
        }
        r /= static_cast<double>(nc);
        const NoiseLevelProfile p = noiseLevelProfile(m2, static_cast<size_t>(nc), r);
        if (!p.valid) return fac;
        const double mean = std::max(p.mean, 0.01);  // the frame law's phase-noise floor
        for (size_t c = 0; c < fac.size(); c++) {
            fac[c] = static_cast<float>(std::sqrt(mean / std::max(p.shrunk[c], 0.01)));
        }
        return fac;
    };

    untracked_soft_bits_.clear();
    if (corrected) {
        float var_u = (untracked_noise_count > 0)
                          ? untracked_noise_sum / untracked_noise_count : 0.5f;
        var_u = std::max(0.01f, var_u);
        const float frame_scale_u =
            weighted_scale(false, std::min(2.0f * std::sqrt(1.0f / var_u), 20.0f));
        untracked_soft_bits_.reserve(static_cast<size_t>(num_symbols) * config_.num_carriers *
                                     config_.bits_per_symbol);
        const std::vector<float> fac_u = carrier_factors(false);
        for (int sym = 0; sym < num_symbols; sym++) {
            const float sym_scale_u = symbol_scale(frame_scale_u, sym);
            for (int c = 0; c < config_.num_carriers; c++) {
                const float scale_u = std::min(sym_scale_u * fac_u[static_cast<size_t>(c)], 20.0f);
                float phase = cached_phases[sym * config_.num_carriers + c];
                while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
                while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;
                if (config_.bits_per_symbol == 2) {
                    untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::sin(phase))));
                    untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::sin(2.0f * phase))));
                } else {
                    untracked_soft_bits_.push_back(std::max(-20.0f, std::min(20.0f, scale_u * std::cos(phase))));
                }
            }
        }
    }

    // Pass 2: Compute soft bits using calibrated scale. theta_c removes the fitted
    // dial+clock per-carrier rotation; psi_per_sym removes the tracked common-phase
    // jitter. Both are zero when their deadband says there is nothing to correct.
    const float frame_scale = weighted_scale(true, scale);
    last_carrier_factors_ = carrier_factors(true);
    for (int sym = 0; sym < num_symbols; sym++) {
        const float sym_scale = symbol_scale(frame_scale, sym);
        for (int c = 0; c < config_.num_carriers; c++) {
            scale = std::min(sym_scale * last_carrier_factors_[static_cast<size_t>(c)], 20.0f);
            float phase = cached_phases[sym * config_.num_carriers + c]
                          - theta_c[c] - psi_per_sym[sym];
            while (phase > (float)M_PI) phase -= 2.0f * (float)M_PI;
            while (phase < -(float)M_PI) phase += 2.0f * (float)M_PI;

            if (config_.bits_per_symbol == 2) {
                float sb0 = scale * std::sin(phase);
                float sb1 = scale * std::sin(2.0f * phase);
                soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb0)));
                soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb1)));
            } else {
                float sb = scale * std::cos(phase);
                soft_bits.push_back(std::max(-20.0f, std::min(20.0f, sb)));
            }
        }
    }
    return soft_bits;
}

// Detect and exclude trailing silence symbols from fading measurement
// Use first few symbols as reference energy, exclude symbols below 20% of reference
// Returns the symbols before the silence; carrier_mag_sum then covers only those.
int MultiCarrierDPSKDemodulator::excludeTrailingSilence(DpskFrame& f) {
    const int num_symbols = f.num_symbols;
    const std::vector<float>& sym_total_mag = f.sym_total_mag;
    std::vector<float>& carrier_mag_sum = f.carrier_mag_sum;
    int valid_symbols = num_symbols;
    if (num_symbols >= 4) {
        // Reference: average magnitude of first 4 symbols
        float ref_mag = 0.0f;
        for (int s = 0; s < 4; s++) ref_mag += sym_total_mag[s];
        ref_mag /= 4.0f;

        if (ref_mag > 0.001f) {
            float threshold = ref_mag * 0.2f;
            // Scan from end to find last valid symbol
            while (valid_symbols > 4 && sym_total_mag[valid_symbols - 1] < threshold) {
                valid_symbols--;
            }
            if (valid_symbols < num_symbols) {
                // Recompute carrier_mag_sum without the silence symbols, from pass 1's
                // correlations (the same values: nothing moves the mixer's CFO in between)
                std::fill(carrier_mag_sum.begin(), carrier_mag_sum.end(), 0.0f);
                for (int sym = 0; sym < valid_symbols; sym++) {
                    for (int c = 0; c < config_.num_carriers; c++) {
                        float mag = std::abs(
                            f.cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c]);
                        carrier_mag_sum[c] += mag;
                    }
                }
            }
        }
    }
    return valid_symbols;
}

// The frame's fading measurements over its valid symbols: the per-carrier magnitudes (the
// frequency fading index) and the temporal fading index - from the noise bins when they measure
// (which also set the noise-bin SNR), else from the decided differential steps.
void MultiCarrierDPSKDemodulator::updateFadingIndices(const DpskFrame& f, int valid_symbols) {
    const std::vector<float>& carrier_mag_sum = f.carrier_mag_sum;
    const std::vector<Complex>& cached_syms = f.cached_syms;
    const std::vector<double>& noise_bins = f.noise_bins;
    const size_t n_bins = f.n_bins;

    // Store average per-carrier magnitudes for fading detection (using valid symbols only)
    carrier_magnitudes_.resize(config_.num_carriers);
    for (int c = 0; c < config_.num_carriers; c++) {
        carrier_magnitudes_[c] = (valid_symbols > 0) ? carrier_mag_sum[c] / valid_symbols : 0.0f;
    }

    // Compute temporal fading index from symbol-to-symbol magnitude variance
    // Uses E[x^2] - E[x]^2 formula per carrier, then averages CV across carriers
    // Noise-corrected. Per carrier the symbol power P = |a + n|^2, n ~ CN(0, s2): without
    // fading P has mean a^2 + s2 and variance 2 a^2 s2 + s2^2; only the variance beyond that is the
    // channel's, read as an amplitude CV (power CV / 2) as for 16-FSK. s2 from adjacent symbols:
    // x_k - x_{k-1} e^{j dphi_k} (the decided differential step) is n_k - n_{k-1} e^{j dphi_k} plus
    // the fade between two symbols (negligible at HF Doppler), |.|^2 exponential with mean 2 s2;
    // its median / (2 ln 2) ignores the odd wrong decision. The raw amplitude CV reads AWGN as
    // fading: 0.33 at 0 dB, 0.23 at 4, 0.17 at 8 (tools/lowsnr_floor --connect), over the 0.15
    // AWGN bound below ~10 dB, so a clean link would take the fading class's OFDM entry floor.
    last_noise_bin_snr_valid_ = false;
    bool noise_bins_used = false;
    if (valid_symbols >= 8 && n_bins > 0) {
        noise_bins_used = noiseBinFadingAndSnr(cached_syms, noise_bins, n_bins, valid_symbols,
                                               carrier_mag_sum);
    }
    if (noise_bins_used) {
        // temporal_fading_index_ and the noise-bin SNR are set
    } else if (valid_symbols >= 8) {
        const int bps = config_.bits_per_symbol;
        const double step = 2.0 * M_PI / static_cast<double>(1 << bps);
        const double offset = (bps == 2) ? M_PI / 4.0 : 0.0;
        double temporal_cv_sum = 0.0;
        int valid_carriers = 0, unmeasured_carriers = 0;
        std::vector<double> d2;
        std::vector<ZGroup> z_groups;  // INV-MCDPSK-TEMPORAL-Z-001: each live carrier's cells (steady noise s2)
        const std::vector<float> carrier_f = config_.getCarrierFreqs();
        d2.reserve(static_cast<size_t>(valid_symbols));
        for (int c = 0; c < config_.num_carriers; c++) {
            if (carrier_mag_sum[c] / valid_symbols < 0.001f) continue;  // dead carrier
            d2.clear();
            double p_sum = 0.0, p_sq = 0.0;
            for (int sym = 0; sym < valid_symbols; sym++) {
                const std::complex<double> x(cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c]);
                const double p = std::norm(x);
                p_sum += p;
                p_sq += p * p;
                if (sym == 0) continue;
                const std::complex<double> xp(
                    cached_syms[static_cast<size_t>(sym - 1) * config_.num_carriers + c]);
                const double dphi = std::arg(x * std::conj(xp));
                const double dhat = std::round((dphi - offset) / step) * step + offset;
                d2.push_back(std::norm(x - xp * std::polar(1.0, dhat)));
            }
            const auto mid = d2.begin() + static_cast<std::ptrdiff_t>(d2.size() / 2);
            std::nth_element(d2.begin(), mid, d2.end());
            const double s2 = std::max(*mid / (2.0 * std::log(2.0)), 1e-30);
            const double mean_p = p_sum / valid_symbols;
            // INV-MCDPSK-TEMPORAL-Z-001: lag-1 products of each cell's deviation (steady noise s2).
            {
                ZGroup grp;
                grp.freq_hz = static_cast<size_t>(c) < carrier_f.size() ? carrier_f[static_cast<size_t>(c)] : 0.0;
                for (int sym = 0; sym < valid_symbols; sym++)
                    grp.cells.push_back({static_cast<size_t>(sym),
                                         std::norm(std::complex<double>(
                                             cached_syms[static_cast<size_t>(sym) * config_.num_carriers + c])),
                                         s2});
                z_groups.push_back(std::move(grp));
            }
            // INV-MCDPSK-TEMPORAL-MEASURED-001, as on the noise-bin path (noise variance s2^2 at a2 = 0).
            if (!signalMeasured(mean_p - s2, s2 * s2, static_cast<size_t>(valid_symbols))) {
                ++unmeasured_carriers;
                continue;
            }
            const double a2 = mean_p - s2;
            const double var_p = std::max(0.0, p_sq / valid_symbols - mean_p * mean_p);
            const double fade_var = std::max(0.0, var_p - (2.0 * a2 * s2 + s2 * s2));
            temporal_cv_sum += 0.5 * std::sqrt(fade_var) / a2;
            valid_carriers++;
        }
        temporal_fading_index_ =
            (valid_carriers > 0)       ? static_cast<float>(temporal_cv_sum / valid_carriers)
            : (unmeasured_carriers > 0) ? std::numeric_limits<float>::quiet_NaN()
                                        : 0.0f;
        setTemporalZ(z_groups, static_cast<size_t>(valid_symbols));
    } else {
        temporal_fading_index_ = 0.0f;
        temporal_fading_z_ = std::numeric_limits<float>::quiet_NaN();
        temporal_fading_z_design_ = temporal_fading_z_design_sd_ = temporal_fading_z_design_skew_ = std::numeric_limits<float>::quiet_NaN();
    }
}

std::vector<float> MultiCarrierDPSKDemodulator::demodulateDataOnly(SampleSpan data) {
    // A data-only burst continuation is contiguous with what was consumed before it: the
    // same dial offset, the phase continuing where the previous block ended.
    corr_origin_ = data.data();
    corr_origin_phase_ = corr_next_phase_;
    auto bits = demodulateSoft(data);
    corr_next_phase_ += 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                        static_cast<double>(data.size()) /
                        static_cast<double>(config_.sample_rate);
    corr_origin_ = nullptr;
    physical_training_ = {};  // a continuation has no training span
    updateDataSpanPhysicalSNR(data);
    return bits;
}

void MultiCarrierDPSKDemodulator::updateDataSpanPhysicalSNR(SampleSpan data) {
    physical_payload_ = {};
    if (noise_ref_rms_ <= 0.0f || data.size() <= 2 * in_band::kTaps) {
        return;
    }
    const in_band::Power rx = in_band::spanPower(data, in_band::kTaps, config_.sample_rate);
    const double rx_power = rx.mean;
    const double p_n =
        static_cast<double>(noise_ref_rms_) * static_cast<double>(noise_ref_rms_);
    // Measured at any excess over the reference; the signal-presence test is 3 dB over it (on raw
    // power). A decoded frame's CRC answers presence on its own (populateDecodeMetrics).
    if (p_n > 0.0 && rx_power > p_n) {
        // A 16-FSK payload (constant envelope at the peak) carries snr_scale::kMfskOverDbpskReadingDb more
        // average power than the DPSK span every consumer of the physical SNR was calibrated on
        // (the fading selection's physical cap, the follow's OFDM judgment): it is published on
        // the DPSK scale, as its reading is (BUG-MFSK-PHYSICAL-SNR-SCALE: published raw, a
        // 16-FSK-F burst at a fade crest caps the selection ~6 dB high and commands OFDM at
        // ITU Good -2..-5 dB).
        const float scale_db = config_.isMfsk() ? snr_scale::kMfskOverDbpskReadingDb : 0.0f;
        physical_payload_.span_db = static_cast<float>(10.0 * std::log10((rx_power - p_n) / p_n));
        const double rx_sd = in_band::meanPowerRelativeSd(rx.samples, config_.sample_rate);
        physical_payload_.span_sd_db = in_band::powerRatioSdDb(
            physical_payload_.span_db, std::sqrt(rx_sd * rx_sd + noise_ref_rel_sd_ * noise_ref_rel_sd_));
        physical_payload_.db = physical_payload_.span_db - scale_db;
        physical_payload_.measured = true;
        physical_payload_.present = rx_power > 2.0 * p_n;
    }
}

bool MultiCarrierDPSKDemodulator::processGotChirp() {
    // The buffer holds training + reference + data: the caller found the chirp
    // (setChirpDetected) and passes what follows it.
    const size_t full_preamble = training_samples_ + ref_samples_;

    // Calculate how many samples we need: demodulate all remaining samples after the
    // preamble (the header decoder determines how many codewords are present).
    size_t data_samples = 0;
    if (sample_buffer_.size() > full_preamble) {
        data_samples = sample_buffer_.size() - full_preamble;
    } else {
        // Need at least 1 LDPC codeword (648 bits) minimum
        int bits_per_symbol = config_.bitsPerSymbolTime();
        int num_symbols = (648 + bits_per_symbol - 1) / bits_per_symbol;
        data_samples = num_symbols * config_.samples_per_symbol;
    }

    size_t total_needed = full_preamble + data_samples;

    if (sample_buffer_.size() < total_needed) {
        return false;  // Wait for more samples
    }

    // CFO is removed INSIDE the per-carrier correlator (demodulateOneSymbol), exactly, with a
    // phase continuous from this frame origin through every burst continuation, so data-only
    // burst continuations keep the CFO correction. (A pre-shift filter instead costs its
    // group delay on every symbol window and an image on the low carriers.)
    corr_cfo_hz_ = cfo_hz_;
    corr_origin_ = sample_buffer_.data();
    corr_origin_phase_ = 0.0;
    LOG_DEMOD(DEBUG, "MC-DPSK: CFO %.2f Hz removed in the correlator (%zu samples)",
              cfo_hz_, sample_buffer_.size());

    LOG_DEMOD(DEBUG, "MC-DPSK: processGotChirp: cfo_before=%.1f", cfo_hz_);

    // Process the training sequence (SNR estimate, timing/phase alignment). Its CFO estimate is
    // logged and discarded: the chirp CFO is the more robust measurement, even at ~0 Hz (the
    // training's scatters by several Hz at low SNR).
    {
        SampleSpan train_span(sample_buffer_.data(), training_samples_);
        updateTrainingSNREstimate(train_span);

        float saved_cfo = cfo_hz_;
        processTraining(train_span);
        LOG_DEMOD(DEBUG, "MC-DPSK: after processTraining: cfo=%.1f (was %.1f)", cfo_hz_, saved_cfo);
        cfo_hz_ = saved_cfo;
        LOG_DEMOD(DEBUG, "MC-DPSK: restored chirp CFO=%.1f", cfo_hz_);
    }

    // Process reference symbol
    size_t ref_start = training_samples_;
    SampleSpan ref_span(sample_buffer_.data() + ref_start, ref_samples_);
    setReference(ref_span);

    // Demodulate data
    size_t data_start = full_preamble;
    SampleSpan data_span(sample_buffer_.data() + data_start, data_samples);
    soft_bits_ = demodulateSoft(data_span);
    // Both spans are measured; the decoder picks the one that speaks for the frame. The training is
    // a fixed 8-carrier DPSK pattern: its carriers' cross terms send it 2.0 dB under a DQPSK data
    // span (measured on the TX audio), and further under a 16-FSK payload (constant envelope at the
    // full peak), so the payload-referenced physical SNR (handoff §2 option (a)) is the data span's.
    // On the training a 16-FSK frame read ~6 dB low and failed the 3 dB presence gate at a 7 dB
    // channel (DualListenEngine).
    updateDataSpanPhysicalSNR(data_span);

    // Consume processed samples. The CFO phase continues at the next sample (a data-only
    // burst continuation starts exactly there).
    corr_next_phase_ = corr_origin_phase_ + 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) *
                                                static_cast<double>(total_needed) /
                                                static_cast<double>(config_.sample_rate);
    corr_origin_ = nullptr;  // the buffer is about to move
    sample_buffer_.erase(sample_buffer_.begin(),
                        sample_buffer_.begin() + total_needed);

    state_ = State::FRAME_READY;
    return true;
}

void MultiCarrierDPSKDemodulator::updateTrainingSNREstimate(SampleSpan training) {
    last_snr_valid_ = false;
    last_snr_db_ = 0.0f;
    // Per-frame semantics: the
    // physical latch is valid ONLY for the frame that measured it — an
    // abstaining later frame (signal-presence gate refused) must not
    // republish the previous frame's value into the distribution ring
    // and the SNR-SANITY comparison.
    physical_training_ = {};
    physical_payload_ = {};  // a new frame: its data span is measured after demodulation
    if (training.size() < training_samples_ ||
        config_.training_symbols <= 0 ||
        config_.num_carriers <= 0) {
        return;
    }

    std::vector<Complex> channel(static_cast<size_t>(config_.num_carriers),
                                 Complex(0.0f, 0.0f));
    for (int c = 0; c < config_.num_carriers; ++c) {
        Complex sum(0.0f, 0.0f);
        for (int sym = 0; sym < config_.training_symbols; ++sym) {
            const float phase = static_cast<float>(c * sym) *
                                static_cast<float>(M_PI) / 2.0f;
            const Complex expected = std::polar(1.0f, phase);
            const Complex observed = demodulateOneSymbol(
                training.data() + sym * config_.samples_per_symbol, c);
            sum += observed * std::conj(expected);
        }
        channel[static_cast<size_t>(c)] =
            sum / static_cast<float>(config_.training_symbols);
    }

    double signal_power = 0.0;
    double residual_power = 0.0;
    double rx_power = 0.0;  // raw received in-band power (physical SNR)
    size_t sample_count = 0;
    size_t fit_count = 0;
    // The fit is a rectangular-symbol model; the transmitted training is band-limited, so each
    // symbol's carrier-phase restart splatters around its boundary and the model misses it there:
    // the residual read -11 dB of the signal in a boundary's first and last 64 samples, -30 inside
    // (BUG-MCDPSK-TRAINING-SNR-CEILING: it capped the training SNR at ~16 dB). Signal and residual
    // are compared on the symbol interiors: an output counts when its input window lies at least G
    // from a boundary, G = the sender's TX band filter's and this in-band filter's half-lengths
    // (both 101 taps by default) plus 1/32 symbol of frame-timing error. The received power (the
    // physical SNR) is a power, not a fit: it keeps the whole span.
    const int kDelay = static_cast<int>(in_band::kTaps - 1) / 2;
    const int kGuard = std::min(static_cast<int>(in_band::kTaps - 1) + config_.samples_per_symbol / 32,
                                config_.samples_per_symbol / 4);
    FIRFilter signal_filter = in_band::filter(config_.sample_rate);
    FIRFilter residual_filter = in_band::filter(config_.sample_rate);
    FIRFilter rx_filter = in_band::filter(config_.sample_rate);
    // The channel estimates come from demodulateOneSymbol, which removes the dial offset with a
    // phase continuous from the frame origin; the samples still carry it. The model must put
    // it back, or a 7 Hz offset (1 rad per 1024-sample symbol) leaves the fit with the right
    // power and almost none of the right phase: the residual is then ~2x the signal, a -2.4 dB
    // ceiling at any SNR (BUG-MCDPSK-TRAINING-SNR-CFO).
    const bool remove_cfo = corr_cfo_hz_ != 0.0f && corr_origin_ != nullptr;
    const double cfo_step = 2.0 * M_PI * static_cast<double>(corr_cfo_hz_) /
                            static_cast<double>(config_.sample_rate);
    for (int sym = 0; sym < config_.training_symbols; ++sym) {
        for (int i = 0; i < config_.samples_per_symbol; ++i) {
            Complex fitted_complex(0.0f, 0.0f);
            for (int c = 0; c < config_.num_carriers; ++c) {
                const float train_phase = static_cast<float>(c * sym) *
                                          static_cast<float>(M_PI) / 2.0f;
                const Complex training_symbol = std::polar(1.0f, train_phase);
                const float carrier_phase =
                    2.0f * static_cast<float>(M_PI) * carrier_freqs_[static_cast<size_t>(c)] *
                    static_cast<float>(i) / config_.sample_rate;
                const Complex carrier = std::polar(1.0f, carrier_phase);
                fitted_complex += channel[static_cast<size_t>(c)] *
                                  training_symbol * carrier;
            }
            if (remove_cfo) {
                const float* at =
                    training.data() + static_cast<size_t>(sym * config_.samples_per_symbol + i);
                const double cfo_phase =
                    corr_origin_phase_ +
                    cfo_step * static_cast<double>(at - corr_origin_);
                fitted_complex *= std::polar(1.0f, static_cast<float>(
                                                       std::fmod(cfo_phase, 2.0 * M_PI)));
            }

            const float fitted = 2.0f * fitted_complex.real();
            const float sample =
                training[static_cast<size_t>(sym * config_.samples_per_symbol + i)];
            const float residual = sample - fitted;
            const float signal_in_band = signal_filter.process(fitted);
            const float residual_in_band = residual_filter.process(residual);
            const float rx_in_band = rx_filter.process(sample);
            rx_power += static_cast<double>(rx_in_band) * rx_in_band;
            ++sample_count;
            const int at = sym * config_.samples_per_symbol + i - kDelay;  // the output's input centre
            const int pos = at % config_.samples_per_symbol;
            if (at >= 0 && pos >= kGuard && pos < config_.samples_per_symbol - kGuard) {
                signal_power += static_cast<double>(signal_in_band) * signal_in_band;
                residual_power += static_cast<double>(residual_in_band) * residual_in_band;
                ++fit_count;
            }
        }
    }

    if (sample_count == 0 || fit_count == 0) {
        return;
    }
    signal_power /= static_cast<double>(fit_count);
    residual_power /= static_cast<double>(fit_count);
    rx_power /= static_cast<double>(sample_count);

    // PHYSICAL channel SNR (handoff §2): (P_rx − N)/N over the exact
    // training span, N = the burst-time noise reference the decoder set
    // from THIS frame's inter-chirp gap. Signal-presence gate ≥3 dB above
    // the reference: a noise-only PING "training" span must never latch
    // (a latched noise span poisons the readout for the whole session).
    // Definition: PAYLOAD-REFERENCED channel SNR (handoff §2 option (a)):
    // the training/data-section signal power over in-band noise — the SNR
    // the payload actually experiences. At sim awgn@10 it reads
    // 9.2-9.6 (−0.4..−0.8 vs dial; the residual is the noise-ref's known
    // −0.66 dB). NOTE: a +1.72 dB dial-equivalent constant
    // OVERSHOOTS on the live CONNECT profile (measured
    // +1.0..+1.3 at truth) — it belongs to a different geometry. A
    // dial-equivalent display needs the per-profile derivation test
    // (generate PING + training at equal drive, measure both in-band
    // powers) before any constant is added here. Never tune it by eye.
    if (noise_ref_rms_ > 0.0f) {
        const double p_n = static_cast<double>(noise_ref_rms_) *
                           static_cast<double>(noise_ref_rms_);
        if (p_n > 0.0 && rx_power > p_n) {
            physical_training_.db = static_cast<float>(
                10.0 * std::log10((rx_power - p_n) / p_n));
            physical_training_.span_db = physical_training_.db;
            const double rx_sd = in_band::meanPowerRelativeSd(sample_count, config_.sample_rate);
            physical_training_.span_sd_db = in_band::powerRatioSdDb(
                physical_training_.span_db,
                std::sqrt(rx_sd * rx_sd + noise_ref_rel_sd_ * noise_ref_rel_sd_));
            physical_training_.measured = true;
            physical_training_.present = rx_power > 2.0 * p_n;  // the presence test
        }
    }
    if (signal_power <= 0.0 || residual_power <= std::numeric_limits<double>::min()) {
        return;
    }

    const float snr_db = static_cast<float>(
        10.0 * std::log10(signal_power / residual_power));
    if (!std::isfinite(snr_db)) {
        return;
    }
    last_snr_db_ = std::clamp(snr_db, -20.0f, 60.0f);
    last_snr_valid_ = true;
}

void
MultiCarrierDPSKDemodulator::updateDataAidedSNREstimate(const std::vector<float>& cached_phases,
                                                        const std::vector<float>& theta_c,
                                                        const std::vector<float>& psi_per_sym,
                                                        int valid_symbols) {
    last_data_aided_snr_valid_ = false;
    last_data_aided_snr_db_ = 0.0f;

    const int nc = config_.num_carriers;
    // Need >2 carriers and enough symbols for a meaningful average
    // (mirrors the fading-index gate).
    if (valid_symbols < 4 || nc < 3) {
        return;
    }

    // Deterministic ICI floor of this carrier/symbol geometry (see header
    // comment): sum over carrier pairs of the correlator leakage power,
    // per symbol (relative to the unit-normalized per-carrier signal).
    const double nsps = static_cast<double>(config_.samples_per_symbol);
    const double fs = static_cast<double>(config_.sample_rate);
    double ici_sum = 0.0;
    for (int c = 0; c < nc; ++c) {
        for (int o = 0; o < nc; ++o) {
            if (o == c) continue;
            const double df = static_cast<double>(carrier_freqs_[static_cast<size_t>(o)]) -
                              static_cast<double>(carrier_freqs_[static_cast<size_t>(c)]);
            const double den = nsps * std::sin(M_PI * df / fs);
            if (std::abs(den) < 1e-12) continue;
            const double g = std::sin(M_PI * df * nsps / fs) / den;
            ici_sum += g * g;
        }
    }

    // Block length: ~0.2 s of symbols (min 8) — small vs every supported
    // channel's coherence time, large enough for stable statistics.
    const float symbol_rate = config_.getSymbolRate();
    const int block_syms = std::max(
        8, static_cast<int>(std::lround(0.2f * symbol_rate)));

    const float two_pi = 2.0f * static_cast<float>(M_PI);
    const float quad = static_cast<float>(M_PI) / 2.0f;
    double snr_sum = 0.0;
    int block_count = 0;
    int sym = 0;
    while (sym < valid_symbols) {
        // Fold a short trailing remainder into the final block.
        int len = std::min(block_syms, valid_symbols - sym);
        if (valid_symbols - (sym + len) < block_syms / 2) {
            len = valid_symbols - sym;
        }
        double err_power = 0.0;
        for (int s = sym; s < sym + len; ++s) {
            for (int c = 0; c < nc; ++c) {
                float phase = cached_phases[static_cast<size_t>(s) * nc + c]
                              - theta_c[static_cast<size_t>(c)]
                              - psi_per_sym[static_cast<size_t>(s)];
                while (phase > static_cast<float>(M_PI)) phase -= two_pi;
                while (phase < -static_cast<float>(M_PI)) phase += two_pi;
                float phase_error;
                if (config_.bits_per_symbol == 2) {
                    // DQPSK differential constellation: +-pi/4, +-3pi/4
                    const float shifted = phase - static_cast<float>(M_PI) / 4.0f;
                    const float k = std::round(shifted / quad);
                    phase_error = phase - (k * quad + static_cast<float>(M_PI) / 4.0f);
                } else {
                    // DBPSK differential constellation: 0, pi
                    const float k = std::round(phase / static_cast<float>(M_PI));
                    phase_error = phase - k * static_cast<float>(M_PI);
                }
                while (phase_error > static_cast<float>(M_PI)) phase_error -= two_pi;
                while (phase_error < -static_cast<float>(M_PI)) phase_error += two_pi;
                const float half_sin = std::sin(0.5f * phase_error);
                err_power += 4.0 * static_cast<double>(half_sin) * half_sin;
            }
        }
        // Subtract the deterministic ICI floor. Keep >= 20% of the raw
        // measurement so a lucky block cannot go negative/explode: this
        // bounds the correction at +7 dB, i.e. the estimator saturates
        // ~7 dB above the raw ICI ceiling instead of recovering unbounded
        // SNR from an ICI-dominated residual (honest saturation).
        const double err_noise =
            std::max(err_power - ici_sum * len, 0.2 * err_power);
        // Signal power per (symbol, carrier) is 1 by construction (unit
        // phasor). Inverse-chi-square correction (k-2)/k, k = block dof
        // (1 phase dof per carrier per symbol).
        const double dof = static_cast<double>(len) * nc;
        const double signal_power = static_cast<double>(len) * nc;
        snr_sum += (signal_power / std::max(err_noise, signal_power * 1e-6)) *
                   ((dof - 2.0) / dof);
        ++block_count;
        sym += len;
    }
    if (block_count == 0) {
        return;
    }

    const double mean_rho = snr_sum / block_count;
    // Over the reference FIR's noise bandwidth (in_band::noiseBandwidthHz, 2606 Hz), the passband
    // the training estimator and the AWGN truth ratio over.
    // The carriers' power as the reference filter passes it (in_band::powerResponse).
    const double snr_inband =
        mean_rho * static_cast<double>(nc) * static_cast<double>(symbol_rate) *
        in_band::meanPowerResponse(carrier_freqs_, config_.sample_rate) /
        in_band::noiseBandwidthHz(config_.sample_rate);
    if (snr_inband <= 0.0) {
        return;
    }
    const float snr_db = static_cast<float>(10.0 * std::log10(snr_inband));
    if (!std::isfinite(snr_db)) {
        return;
    }
    last_data_aided_snr_db_ = std::clamp(snr_db, -20.0f, 60.0f);
    last_data_aided_snr_valid_ = true;
}

const MultiCarrierDPSKDemodulator::NoiseBinPlan& MultiCarrierDPSKDemodulator::noiseBinPlan() {
    if (noise_plan_built_) return noise_plan_;
    noise_plan_built_ = true;
    noise_plan_ = NoiseBinPlan{};
    const int nc = config_.num_carriers;
    const int n = config_.samples_per_symbol;
    if (config_.isMfsk() || nc < 2 || n < 16 || carrier_freqs_.size() < 2) return noise_plan_;
    const double bin_hz = static_cast<double>(config_.sample_rate) / n;
    const double spacing_bins =
        (static_cast<double>(carrier_freqs_[1]) - static_cast<double>(carrier_freqs_[0])) / bin_hz;
    const double m = std::floor(spacing_bins / 2.0);
    if (m < kNoiseBinMinOffsetBins || spacing_bins - m < kNoiseBinMinOffsetBins) {
        return noise_plan_;
    }
    if (static_cast<double>(carrier_freqs_[0]) - m * bin_hz <= bin_hz) return noise_plan_;
    noise_plan_.freqs_hz.push_back(static_cast<double>(carrier_freqs_[0]) - m * bin_hz);
    for (int c = 0; c < nc; ++c) {
        noise_plan_.freqs_hz.push_back(static_cast<double>(carrier_freqs_[c]) + m * bin_hz);
    }
    noise_plan_.window.resize(static_cast<size_t>(n));
    double sw = 0.0, sw2 = 0.0;
    for (int i = 0; i < n; ++i) {
        const double w = 0.5 - 0.5 * std::cos(2.0 * M_PI * i / n);  // periodic Hann
        noise_plan_.window[static_cast<size_t>(i)] = w;
        sw += w;
        sw2 += w * w;
    }
    noise_plan_.window_sum = sw;
    // White noise of variance v per sample: the rectangular carrier correlator (sum / n) has
    // power v / n, the Hann one (sum w x / sum w) v sum w^2 / (sum w)^2.
    noise_plan_.rect_equiv = (sw * sw) / (static_cast<double>(n) * sw2);
    noise_plan_.valid = true;
    return noise_plan_;
}

// INV-MCDPSK-TEMPORAL-Z-001 (declaration comments in multi_carrier_dpsk_demodulator.hpp).
float MultiCarrierDPSKDemodulator::lagZ(const std::vector<ZGroup>& groups, size_t nsym) {
    std::vector<double> pair(nsym, 0.0);  // keyed by the earlier cell's symbol
    double centering = 0.0;
    std::vector<double> d;
    for (const ZGroup& grp : groups) {
        const size_t n = grp.cells.size();
        if (n < 2) continue;
        double mp = 0.0, mn = 0.0;
        for (const ZCell& x : grp.cells) {
            mp += x.p;
            mn += x.noise;
        }
        mp /= static_cast<double>(n);
        mn /= static_cast<double>(n);
        d.resize(n);
        double ss = 0.0;
        for (size_t i = 0; i < n; ++i) {
            d[i] = grp.cells[i].p - mp - (grp.cells[i].noise - mn);
            ss += d[i] * d[i];
        }
        size_t pairs = 0, j = 0;
        for (size_t i = 0; i < n; ++i) {
            if (j <= i) j = i + 1;
            while (j < n && grp.cells[j].sym < grp.cells[i].sym + kZLag) ++j;
            if (j >= n) break;
            const size_t key = grp.cells[i].sym;
            if (key < nsym) pair[key] += d[i] * d[j];
            ++pairs;
        }
        // Deviations from the group's own mean correlate -sigma^2 / n per pair: SS / (n (n - 1)) each.
        centering += ss / (static_cast<double>(n) * static_cast<double>(n - 1)) * static_cast<double>(pairs);
    }
    double num = centering, den = 0.0;
    for (double q : pair) {
        num += q;
        den += q * q;
    }
    return den > 0.0 ? static_cast<float>(num / std::sqrt(den)) : std::numeric_limits<float>::quiet_NaN();
}

namespace {
// ITU-R F.1487 Good, as the simulator's Watterson runs it: two equal independent Rayleigh paths
// 0.5 ms apart, Gaussian Doppler with 2 sigma = 0.1 Hz. Each draw: both paths' complex gains at the
// frame's symbol times, a sum of 32 sinusoids of N(0, sigma^2) frequencies (power 1/2 per path).
struct DesignDraws {
    size_t nsym = 0;
    std::vector<std::complex<double>> u, v;  // [draw * nsym + k]
};
constexpr int kDesignDraws = 200;
constexpr double kDesignDelayS = 0.5e-3;
constexpr double kDesignDopplerSigmaHz = 0.05;

std::shared_ptr<const DesignDraws> designDraws(size_t nsym, double ts) {
    static std::mutex mu;
    static std::map<std::pair<size_t, long long>, std::shared_ptr<const DesignDraws>> cache;
    const auto key = std::make_pair(nsym, static_cast<long long>(std::llround(ts * 1e7)));
    std::lock_guard<std::mutex> lock(mu);
    auto it = cache.find(key);
    if (it != cache.end()) return it->second;
    auto dd = std::make_shared<DesignDraws>();
    dd->nsym = nsym;
    dd->u.resize(static_cast<size_t>(kDesignDraws) * nsym);
    dd->v.resize(static_cast<size_t>(kDesignDraws) * nsym);
    std::mt19937_64 rng(0x6f6f64ull);  // fixed: every frame of a geometry reads the same draws
    std::normal_distribution<double> doppler(0.0, kDesignDopplerSigmaHz);
    std::uniform_real_distribution<double> phase(0.0, 2.0 * M_PI);
    constexpr int kSines = 32;
    const double amp = std::sqrt(0.5 / kSines);
    for (int dr = 0; dr < kDesignDraws; ++dr) {
        for (auto* path : {&dd->u, &dd->v}) {
            double fm[kSines], ph[kSines];
            for (int m = 0; m < kSines; ++m) {
                fm[m] = doppler(rng);
                ph[m] = phase(rng);
            }
            for (size_t k = 0; k < nsym; ++k) {
                std::complex<double> h(0.0, 0.0);
                const double t = static_cast<double>(k) * ts;
                for (int m = 0; m < kSines; ++m) h += std::polar(amp, 2.0 * M_PI * fm[m] * t + ph[m]);
                (*path)[static_cast<size_t>(dr) * nsym + k] = h;
            }
        }
    }
    cache.emplace(key, dd);
    return dd;
}
}  // namespace

void MultiCarrierDPSKDemodulator::setTemporalZ(const std::vector<ZGroup>& groups, size_t nsym, double select_edge) {
    temporal_fading_z_ = lagZ(groups, nsym);
    temporal_fading_z_design_ = std::numeric_limits<float>::quiet_NaN();
    temporal_fading_z_design_sd_ = std::numeric_limits<float>::quiet_NaN();
    temporal_fading_z_design_skew_ = std::numeric_limits<float>::quiet_NaN();
    if (!std::isfinite(temporal_fading_z_) || nsym < 2) return;
    // This frame through the design channel: each cell's signal part (P - noise) times the draw's
    // power gain there, normalised to the draw's mean over the frame's cells (the frame keeps its own
    // power), plus the noise; the same statistic on each draw.
    const auto dd = designDraws(nsym, 1.0 / static_cast<double>(config_.getSymbolRate()));
    std::vector<ZGroup> faded = groups, kept;
    std::vector<double> zd;
    zd.reserve(kDesignDraws);
    for (int dr = 0; dr < kDesignDraws; ++dr) {
        const size_t base = static_cast<size_t>(dr) * nsym;
        double gsum = 0.0;
        size_t gn = 0;
        for (size_t gi = 0; gi < groups.size(); ++gi) {
            const std::complex<double> rot = std::polar(1.0, -2.0 * M_PI * groups[gi].freq_hz * kDesignDelayS);
            for (size_t ci = 0; ci < groups[gi].cells.size(); ++ci) {
                const size_t k = std::min(groups[gi].cells[ci].sym, nsym - 1);
                const double gpow = std::norm(dd->u[base + k] + dd->v[base + k] * rot);
                faded[gi].cells[ci].p = gpow;  // the gain, for now
                gsum += gpow;
                ++gn;
            }
        }
        const double gmean = gn > 0 ? gsum / static_cast<double>(gn) : 1.0;
        if (!(gmean > 0.0)) continue;
        for (size_t gi = 0; gi < groups.size(); ++gi) {
            for (size_t ci = 0; ci < groups[gi].cells.size(); ++ci) {
                const ZCell& x = groups[gi].cells[ci];
                faded[gi].cells[ci].p = (x.p - x.noise) * faded[gi].cells[ci].p / gmean + x.noise;
            }
        }
        if (std::isfinite(select_edge)) {
            kept = faded;
            for (ZGroup& grp : kept) {
                grp.cells.erase(std::remove_if(grp.cells.begin(), grp.cells.end(),
                                               [&](const ZCell& x) {
                                                   return !(x.noise > 0.0) || (x.p - x.noise) / x.noise < select_edge;
                                               }),
                                grp.cells.end());
            }
        }
        const float z = lagZ(std::isfinite(select_edge) ? kept : faded, nsym);
        if (std::isfinite(z)) zd.push_back(z);
    }
    if (zd.size() >= 3) {
        const double nz = static_cast<double>(zd.size());
        double mz = 0.0;
        for (double z : zd) mz += z;
        mz /= nz;
        double m2 = 0.0, m3 = 0.0;
        for (double z : zd) {
            m2 += (z - mz) * (z - mz);
            m3 += (z - mz) * (z - mz) * (z - mz);
        }
        const double sd = std::sqrt(m2 / (nz - 1.0));
        temporal_fading_z_design_ = static_cast<float>(mz);
        temporal_fading_z_design_sd_ = static_cast<float>(sd);
        if (sd > 0.0) temporal_fading_z_design_skew_ = static_cast<float>((m3 / nz) / std::pow(m2 / nz, 1.5));
    }
}

MultiCarrierDPSKDemodulator::NoiseLevelProfile
MultiCarrierDPSKDemodulator::noiseLevelProfile(const std::vector<double>& n, size_t count, double r) {
    NoiseLevelProfile p;
    if (count < 8 || n.size() < count || !(r >= 0.0)) return p;
    double sum = 0.0, sq = 0.0;
    for (size_t k = 0; k < count; ++k) {
        sum += n[k];
        sq += n[k] * n[k];
    }
    p.mean = sum / static_cast<double>(count);
    if (!(p.mean > 0.0)) return p;
    const double sq_hat = sq / static_cast<double>(count);
    const double var_hat = std::max(0.0, sq_hat - p.mean * p.mean);
    p.true_sq = sq_hat / (1.0 + r);
    const double est_var = r * p.true_sq;
    p.true_var = std::max(0.0, var_hat - est_var);
    const double beta = p.true_var / (p.true_var + est_var);
    p.shrunk.resize(n.size());
    for (size_t k = 0; k < n.size(); ++k) p.shrunk[k] = p.mean + beta * (n[k] - p.mean);
    p.valid = true;
    return p;
}

MultiCarrierDPSKDemodulator::NoiseLevelProfile
MultiCarrierDPSKDemodulator::mfskNoiseProfile(const std::vector<double>& E, size_t nsym, size_t m_sz) {
    if (m_sz < 3 || nsym < 8 || E.size() < nsym * m_sz) return NoiseLevelProfile{};
    const size_t n = m_sz - 1;
    const size_t r = (n + 1) / 2;
    double c = 0.0, v = 0.0;
    for (size_t i = 0; i < r; ++i) {
        const double t = 1.0 / static_cast<double>(n - i);
        c += t;
        v += t * t;
    }
    std::vector<double> est(nsym), rest(n);
    for (size_t s = 0; s < nsym; ++s) {
        const auto b = E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
        const size_t mx = static_cast<size_t>(std::max_element(b, b + static_cast<std::ptrdiff_t>(m_sz)) - b);
        size_t j = 0;
        for (size_t m = 0; m < m_sz; ++m) if (m != mx) rest[j++] = E[s * m_sz + m];
        std::nth_element(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(r - 1), rest.end());
        est[s] = rest[r - 1] / c;
    }
    return noiseLevelProfile(est, nsym, v / (c * c));
}

MultiCarrierDPSKDemodulator::NoiseLevelProfile
MultiCarrierDPSKDemodulator::dpskNoiseProfile(const std::vector<double>& bins, size_t n_bins, int num_symbols,
                                              int count, std::vector<double>* bin_mean_out) const {
    NoiseLevelProfile none;
    if (n_bins == 0 || num_symbols < 8 || count < 8) return none;
    const size_t K = static_cast<size_t>(num_symbols);
    std::vector<double> n(K, 0.0), bin_mean(n_bins, 0.0);
    for (size_t k = 0; k < K; ++k) {
        for (size_t j = 0; j < n_bins; ++j) {
            n[k] += bins[k * n_bins + j];
            if (k < static_cast<size_t>(count)) bin_mean[j] += bins[k * n_bins + j];
        }
        n[k] /= static_cast<double>(n_bins);
    }
    double bt = 0.0, bq = 0.0;
    for (auto& b : bin_mean) {
        b /= static_cast<double>(count);
        bt += b;
        bq += b * b;
    }
    if (!(bt > 0.0)) return none;
    if (bin_mean_out) *bin_mean_out = bin_mean;
    return noiseLevelProfile(n, static_cast<size_t>(count), bq / (bt * bt));
}

std::vector<double>
MultiCarrierDPSKDemodulator::noiseLevelWeights(const std::vector<double>& bins, size_t n_bins,
                                               int num_symbols) const {
    std::vector<double> w;
    const NoiseLevelProfile p = dpskNoiseProfile(bins, n_bins, num_symbols, num_symbols, nullptr);
    if (!p.valid) return w;
    w.resize(p.shrunk.size());
    for (size_t k = 0; k < w.size(); ++k) {
        const double lk = p.shrunk[k];
        const double lp = k > 0 ? p.shrunk[k - 1] : lk;
        w[k] = 2.0 * p.mean / std::max(lk + lp, 1e-3 * p.mean);
    }
    return w;
}

bool MultiCarrierDPSKDemodulator::noiseBinFadingAndSnr(const std::vector<Complex>& cached_syms,
                                                       const std::vector<double>& bins, size_t n_bins, int valid_symbols,
                                                       const std::vector<float>& carrier_mag_sum) {
    const int nc = config_.num_carriers;
    if (static_cast<int>(n_bins) != nc + 1 || valid_symbols < 8) return false;
    const size_t K = static_cast<size_t>(valid_symbols);
    std::vector<double> bin_mean;
    const NoiseLevelProfile prof =
        dpskNoiseProfile(bins, n_bins, valid_symbols, valid_symbols, &bin_mean);
    if (!prof.valid) return false;
    double temporal_cv_sum = 0.0, signal_sum = 0.0, noise_sum = 0.0;
    // INV-MCDPSK-TEMPORAL-Z-001: per symbol pair (k, k+1), the sum over carriers of the lag-1 products.
    std::vector<ZGroup> z_groups;  // INV-MCDPSK-TEMPORAL-Z-001: each live carrier's cells
    const std::vector<float> carrier_f = config_.getCarrierFreqs();
    int valid_carriers = 0, measured_carriers = 0;
    for (int c = 0; c < nc; ++c) {
        if (carrier_mag_sum[c] / valid_symbols < 0.001f) continue;  // dead carrier
        const double g = 0.5 * (bin_mean[static_cast<size_t>(c)] + bin_mean[static_cast<size_t>(c) + 1]) /
                         prof.mean;
        double p_sum = 0.0, p_sq = 0.0;
        for (size_t k = 0; k < K; ++k) {
            const double p = std::norm(std::complex<double>(cached_syms[k * nc + c]));
            p_sum += p;
            p_sq += p * p;
        }
        const double mean_p = p_sum / static_cast<double>(K);
        const double var_p = std::max(0.0, p_sq / static_cast<double>(K) - mean_p * mean_p);
        const double s_mean = g * prof.mean;
        signal_sum += std::max(mean_p - s_mean, 0.0);
        noise_sum += s_mean;
        ++valid_carriers;
        {
            ZGroup grp;  // each cell's noise: its symbol's level on this carrier's gain
            grp.freq_hz = static_cast<size_t>(c) < carrier_f.size() ? carrier_f[static_cast<size_t>(c)] : 0.0;
            for (size_t k = 0; k < K; ++k)
                grp.cells.push_back({k, std::norm(std::complex<double>(cached_syms[k * nc + c])),
                                     g * (k < prof.shrunk.size() ? prof.shrunk[k] : prof.mean)});
            z_groups.push_back(std::move(grp));
        }
        // INV-MCDPSK-TEMPORAL-MEASURED-001: a carrier whose signal the frame cannot tell from zero
        // carries no CV (its 1/a2 is a pole: 11-37 on ITU Good behind a filter at -2..3 dB).
        if (!signalMeasured(mean_p - s_mean, prof.noiseVarianceOfPower(g, 0.0), K)) continue;
        const double a2 = mean_p - s_mean;
        const double fade_var = std::max(0.0, var_p - prof.noiseVarianceOfPower(g, a2));
        temporal_cv_sum += 0.5 * std::sqrt(fade_var) / a2;
        ++measured_carriers;
    }
    if (valid_carriers == 0 || !(noise_sum > 0.0)) return false;
    temporal_fading_index_ = measured_carriers > 0
                                 ? static_cast<float>(temporal_cv_sum / measured_carriers)
                                 : std::numeric_limits<float>::quiet_NaN();
    setTemporalZ(z_groups, K);
    // The carrier correlator (sum / n) of white noise of variance v per sample has power v / n.
    last_noise_var_per_sample_ =
        (noise_sum / valid_carriers) * static_cast<double>(config_.samples_per_symbol);
    last_noise_levels_.resize(prof.shrunk.size());
    for (size_t k = 0; k < prof.shrunk.size(); ++k) last_noise_levels_[k] = prof.shrunk[k] / prof.mean;
    noise_bin_level_cv_ = static_cast<float>(prof.levelCv());
    // In-band SNR: nc cells of the symbol rate against the band's noise density, over the
    // reference FIR's noise bandwidth (in_band::noiseBandwidthHz); each cell at the noise-effective
    // SNR of its mean one (NoiseLevelProfile::effectiveSnr; = the ratio of the means on steady
    // noise). The profile's levels span every symbol of the frame; the mean over the valid ones.
    NoiseLevelProfile frame_prof = prof;
    frame_prof.shrunk.resize(K);
    const double gamma_mean = signal_sum / noise_sum;
    const double gamma_eff = frame_prof.effectiveSnr(gamma_mean);
    const double snr_inband = static_cast<double>(valid_carriers) * gamma_eff *
                              static_cast<double>(config_.getSymbolRate()) /
                              in_band::noiseBandwidthHz(config_.sample_rate);
    noise_bin_mean_snr_db_ = static_cast<float>(
        10.0 * std::log10(std::max(1e-12, static_cast<double>(valid_carriers) * gamma_mean *
                                              static_cast<double>(config_.getSymbolRate()) /
                                              in_band::noiseBandwidthHz(config_.sample_rate))));
    if (snr_inband > 0.0 && std::isfinite(snr_inband)) {
        last_noise_bin_snr_db_ = static_cast<float>(10.0 * std::log10(snr_inband));
        last_noise_bin_snr_valid_ = true;
    }
    LOG_DEMOD(DEBUG, "MC-DPSK noise bins: SNR %.1f dB in-band (noise-effective; ratio of means %.1f), "
              "noise level CV %.2f (%zu symbols), temporal fading %.3f",
              last_noise_bin_snr_valid_ ? last_noise_bin_snr_db_ : -99.0f, noise_bin_mean_snr_db_,
              noise_bin_level_cv_, K, temporal_fading_index_);
    return true;
}

} // namespace ultra
