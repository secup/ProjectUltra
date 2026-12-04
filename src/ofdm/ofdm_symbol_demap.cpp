// OFDM symbol demapping
// Part of OFDMDemodulator::Impl

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "ultra/ofdm.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "demodulator_impl.hpp"
#include "demodulator_constants.hpp"
#include "soft_demap.hpp"

namespace ultra {

using namespace demod_constants;

namespace {

// Relative magnitude spread of a constellation with equiprobable points: Var(|s|) / E[|s|]^2,
// scale-free. PSK has one radius (0); a square/rectangular QAM grid of odd levels +-1, +-3, ...
// has several. Derived from the grid geometry, so it holds for every QAM order.
float constellationRelativeRingVariance(Modulation mod) {
    int i_levels = 0, q_levels = 0;
    switch (mod) {
        case Modulation::QAM16: i_levels = 4; q_levels = 4; break;
        case Modulation::QAM32: i_levels = 4; q_levels = 8; break;
        case Modulation::QAM64: i_levels = 8; q_levels = 8; break;
        default: return 0.0f;  // BPSK, QPSK, 8PSK: one ring
    }
    double sum_mag = 0.0, sum_pow = 0.0;
    for (int a = 0; a < i_levels; ++a) {
        for (int b = 0; b < q_levels; ++b) {
            const double i = 2.0 * a - (i_levels - 1);
            const double q = 2.0 * b - (q_levels - 1);
            sum_mag += std::sqrt(i * i + q * q);
            sum_pow += i * i + q * q;
        }
    }
    const double n = static_cast<double>(i_levels * q_levels);
    const double mean_mag = sum_mag / n;
    return static_cast<float>((sum_pow / n) / (mean_mag * mean_mag) - 1.0);
}

size_t bitsPerCarrier(Modulation mod) {
    switch (mod) {
        case Modulation::DBPSK:
        case Modulation::BPSK:
            return 1;
        case Modulation::DQPSK:
        case Modulation::QPSK:
            return 2;
        case Modulation::D8PSK:
        case Modulation::QAM8:
            return 3;
        case Modulation::QAM16:
            return 4;
        case Modulation::QAM32:
            return 5;
        case Modulation::QAM64:
            return 6;
        case Modulation::QAM256:
            return 8;
        default:
            return 2;
    }
}

void appendErasureLLRs(std::vector<float>& soft_bits, Modulation mod) {
    soft_bits.insert(soft_bits.end(), bitsPerCarrier(mod), 0.0f);
}

} // namespace
// =============================================================================
// SYMBOL DEMODULATION
// =============================================================================

void OFDMDemodulator::Impl::appendConstellationSymbols(
        const std::vector<Complex>& update, Modulation mod) {
    if (update.empty()) return;
    std::lock_guard<std::mutex> lock(constellation_mutex);
    // Reset the display buffer when the modulation changes so the GUI never
    // overlays different constellations (e.g. 16QAM data + QPSK ACKs) into one
    // smeared cloud. Each batch is homogeneous in modulation.
    if (mod != constellation_mod_) {
        constellation_symbols.clear();
        constellation_mod_ = mod;
    }
    constellation_symbols.insert(constellation_symbols.end(),
                                 update.begin(), update.end());
    if (constellation_symbols.size() > MAX_CONSTELLATION_SYMBOLS) {
        constellation_symbols.erase(
            constellation_symbols.begin(),
            constellation_symbols.begin() +
                (constellation_symbols.size() - MAX_CONSTELLATION_SYMBOLS));
    }
}

void OFDMDemodulator::Impl::demodulateSymbol(const std::vector<Complex>& equalized, Modulation mod) {
    // Constellation symbols collected during demodulation (raw equalized; coherent-only)
    auto& constellation_update = constellation_update_scratch;
    constellation_update.clear();

    // Phase inversion detection (disabled - raw data can have extreme bias)
    if (soft_bits.empty() && !equalized.empty()) {
        int pos_count = 0, neg_count = 0;
        for (const auto& s : equalized) {
            if (s.real() > 0) pos_count++;
            else neg_count++;
        }
        LOG_DEMOD(DEBUG, "First symbol stats: %zu carriers, %d positive, %d negative, first 3: (%.2f,%.2f) (%.2f,%.2f) (%.2f,%.2f)",
                equalized.size(), pos_count, neg_count,
                equalized[0].real(), equalized[0].imag(),
                equalized.size() > 1 ? equalized[1].real() : 0.0f,
                equalized.size() > 1 ? equalized[1].imag() : 0.0f,
                equalized.size() > 2 ? equalized[2].real() : 0.0f,
                equalized.size() > 2 ? equalized[2].imag() : 0.0f);

        llr_sign_flip = false;
        float neg_ratio = float(neg_count) / equalized.size();
        LOG_DEMOD(DEBUG, "Symbol polarity: %.0f%% negative, %.0f%% positive (no flip)",
                  neg_ratio * 100, (1.0f - neg_ratio) * 100);
    }

    // Get channel estimation error margin
    float ce_error_margin = soft_demap::getCEErrorMargin(mod);
    const float ring_rel_var = constellationRelativeRingVariance(mod);

    // PER-CARRIER ADAPTIVE LLR SCALING (replaces old global fading_scale):
    // Track |equalized| EMA per carrier across symbols within a frame.
    // Carriers with high magnitude variance are fading mid-frame → inflate their noise.
    // Stable carriers keep full LLR confidence. On AWGN, all carriers stable → no scaling.
    constexpr float MAG_EMA_ALPHA = 0.3f;
    if (carrier_eq_mag_ema_.size() != equalized.size()) {
        // First symbol in frame: initialize EMA to current magnitudes, zero variance
        carrier_eq_mag_ema_.resize(equalized.size());
        carrier_eq_mag_var_.resize(equalized.size(), 0.0f);
        for (size_t i = 0; i < equalized.size(); ++i)
            carrier_eq_mag_ema_[i] = std::abs(equalized[i]);
    } else {
        for (size_t i = 0; i < equalized.size(); ++i) {
            float mag = std::abs(equalized[i]);
            float delta = mag - carrier_eq_mag_ema_[i];
            carrier_eq_mag_ema_[i] += MAG_EMA_ALPHA * delta;
            carrier_eq_mag_var_[i] += MAG_EMA_ALPHA * (delta * delta - carrier_eq_mag_var_[i]);
        }
    }

    float llr_sign = llr_sign_flip ? -1.0f : 1.0f;

    // Coherent-only OFDM: no differential reference state — OFDM never carries a
    // differential modulation (differential lives in MC-DPSK).

    const size_t carrier_bits = bitsPerCarrier(mod);
    for (size_t i = 0; i < equalized.size(); ++i) {
        const size_t air_bit_index = constellation_air_bit_index_;
        constellation_air_bit_index_ += carrier_bits;
        const bool display_payload_carrier =
            air_bit_index < constellation_valid_air_bits_;
        const auto& sym = equalized[i];
        float base_nv = (i < carrier_noise_var.size()) ? carrier_noise_var[i] : noise_variance;
        float nv = base_nv * ce_error_margin;
        const bool carrier_erased =
            i < carrier_erasure_flags_.size() && carrier_erasure_flags_[i] != 0;
        const bool erase_llrs = carrier_erased;

        // Per-carrier adaptive: inflate noise for a carrier whose |eq| moves within the frame
        // more than noise and the constellation explain - the channel changing under the
        // estimate. The tracked variance of |eq| - ema holds three things: the radial thermal
        // noise (nv/2, already in nv), the constellation's own ring spread (QAM), and the
        // channel's movement. Until 2026-12-04 all three inflated: at low SNR the noise alone
        // multiplied nv by ~5 (QPSK R1/2 AWGN 1 dB 96.5 % FER; 59.0 % with only the excess), and
        // every QAM carrier was inflated by its rings on a still channel. Only the excess counts
        // now (measure_ack_fer burst groups, 5 seeds x 48: equal or better on all 13 points -
        // QPSK R2/3 AWGN 4 dB 5.1 -> 2.1 %, 8PSK Good 16 14.9 -> 12.6, 16QAM Good 20 14.1 -> 12.4).
        if (carrier_eq_mag_var_.size() == equalized.size()) {
            const float mean_sq = carrier_eq_mag_ema_[i] * carrier_eq_mag_ema_[i] + 1e-6f;
            // The EMA tracks x - ema_prev, whose variance is 2/(2-alpha) of x's own.
            const float expected = (2.0f / (2.0f - MAG_EMA_ALPHA)) *
                                   (ring_rel_var * mean_sq + 0.5f * base_nv);
            const float excess = std::max(0.0f, carrier_eq_mag_var_[i] - expected);
            nv *= (1.0f + CARRIER_ADAPTIVE_K * excess / mean_sq);
        }

        if (erase_llrs) {
            appendErasureLLRs(soft_bits, mod);
            continue;
        }

        switch (mod) {
            case Modulation::BPSK:
                soft_bits.push_back(soft_demap::demapBPSK(sym, nv) * llr_sign);
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            case Modulation::QPSK: {
                auto llrs = soft_demap::demapQPSK(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            }
            case Modulation::QAM8: {
                auto llrs = soft_demap::demap8PSK(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    // Coherent 8PSK plots the equalized point like QPSK/QAM. Projecting it onto the
                    // unit circle (kept from the differential D8PSK display) gave faded carriers'
                    // noise the same weight as clean ones: on ITU Good the plot was a solid ring.
                    constellation_update.push_back(sym);
                }
                break;
            }
            case Modulation::QAM16: {
                auto llrs = soft_demap::demapQAM16(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            }
            case Modulation::QAM32: {
                auto llrs = soft_demap::demapQAM32(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            }
            case Modulation::QAM64: {
                auto llrs = soft_demap::demapQAM64(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            }
            case Modulation::QAM256: {
                auto llrs = soft_demap::demapQAM256(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
                if (display_payload_carrier) {
                    constellation_update.push_back(sym);
                }
                break;
            }
            default: {
                auto llrs = soft_demap::demapQPSK(sym, nv);
                for (auto& llr : llrs) llr *= llr_sign;
                soft_bits.insert(soft_bits.end(), llrs.begin(), llrs.end());
            }
        }
    }


    // Store constellation symbols (raw equalized; coherent-only OFDM)
    appendConstellationSymbols(constellation_update, mod);
}

} // namespace ultra
