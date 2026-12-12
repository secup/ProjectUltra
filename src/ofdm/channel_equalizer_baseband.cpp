// OFDM baseband conversion (CFO-corrected mix-down) and the symbol FFT
// Part of OFDMDemodulator::Impl

#define _USE_MATH_DEFINES
#include <cmath>
#include "demodulator_impl.hpp"
#include "demodulator_constants.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <atomic>
#include <complex>
#include <limits>

namespace ultra {

using namespace demod_constants;

// =============================================================================
// BASEBAND CONVERSION
// =============================================================================

const std::vector<Complex>& OFDMDemodulator::Impl::toBaseband(SampleSpan samples) {
    auto& baseband = baseband_scratch;
    baseband.resize(samples.size());

    // Phase increment per sample for frequency correction
    float phase_increment = -2.0f * M_PI * freq_offset_hz / config.sample_rate;

    // Log CFO correction
    static std::atomic<int> tb_call_count{0};
    if (std::abs(freq_offset_hz) > 0.01f && tb_call_count < 5) {
        LOG_DEMOD(DEBUG, "toBaseband #%d: CFO=%.2f Hz, phase_inc=%.6f, start_phase=%.2f rad (%.1f deg), samples=%zu",
                  tb_call_count.load(), freq_offset_hz, phase_increment, freq_correction_phase,
                  freq_correction_phase * 180.0f / M_PI, samples.size());
        tb_call_count++;
    }

    // The mix-down's total frequency (mixer + correction), for the mirror-image cancellation of the
    // symbol FFT (extractSymbol): the image sits 2 x this below the band.
    const bool corrected = std::abs(freq_offset_hz) > 0.01f;
    baseband_mix_hz_ = static_cast<double>(config.center_freq) + (corrected ? freq_offset_hz : 0.0);
    baseband_phasor_.resize(samples.size());

    for (size_t i = 0; i < samples.size(); ++i) {
        Complex osc = mixer.next();
        Complex mixed = samples[i] * std::conj(osc);
        baseband_phasor_[i] = std::conj(osc);

        // Apply frequency offset correction
        if (corrected) {
            Complex correction(std::cos(freq_correction_phase),
                               std::sin(freq_correction_phase));
            mixed *= correction;
            baseband_phasor_[i] *= correction;
            freq_correction_phase += phase_increment;

            // Wrap phase
            if (freq_correction_phase > M_PI) {
                freq_correction_phase -= 2.0f * M_PI;
            } else if (freq_correction_phase < -M_PI) {
                freq_correction_phase += 2.0f * M_PI;
            }
        }

        baseband[i] = mixed;
    }

    return baseband;
}

const std::vector<Complex>& OFDMDemodulator::Impl::extractSymbol(const std::vector<Complex>& baseband, size_t offset) {
    size_t start = offset + config.getCyclicPrefix();

    auto& symbol = symbol_scratch;
    symbol.resize(config.fft_size);
    std::fill(symbol.begin(), symbol.end(), Complex(0, 0));
    for (size_t i = 0; i < config.fft_size && (start + i) < baseband.size(); ++i) {
        symbol[i] = baseband[start + i];
    }

    auto& freq = freq_domain_scratch;
    freq.resize(config.fft_size);
    fft.forward(symbol.data(), freq.data());

    if (&baseband == &baseband_scratch && start < baseband_phasor_.size()) {
        cancelMirrorImage(freq, baseband_phasor_[start]);
    }
    return freq;
}

// The receive input is REAL: r = Re{s} = (s + s*)/2, s the carriers' complex passband (+ complex
// noise). Mixed down by the phasor p_n the demodulator applies (p_n = e^{-j gamma_n}, gamma
// advancing 2 pi f_mix / fs per sample, f_mix = center + CFO correction), it gives
//     b[n] = (v[n] + conj(v[n]) p_n^2) / 2,   v = s p   (the wanted baseband, on the carrier grid),
// and its symbol FFT, carrier bin m, is
//     B[m] = V[m]/2 + p_s^2 Sum_q conj(V[q]/2) K(-q - m - nu),   nu = 2 f_mix N / fs,
// with p_s the phasor at the FFT window's first sample and K the DFT of a fractional shift,
//     K(x) = (1/N) Sum_{n<N} e^{j 2 pi x n / N}.
// The second term is the input's negative-frequency half, mirrored 2 f_mix below the band. When
// nu is an integer (the mix-down at a whole bin: 1500 Hz, no CFO) it lands on bins orthogonal to
// the carriers and vanishes; at any other CFO it is off-grid by 2 CFO / bin spacing and its
// Dirichlet tails leak into every carrier - 1/d of the distance d, ~6 bins for the lowest
// wideband carrier: at 7 Hz the lowest carrier read 21 dB on a 50 dB channel, the top 33
// (BUG-OFDM-RX-MIRROR-IMAGE). The leak is a known linear function of the carriers' own values,
// so C = V/2 solves C = B - w Km conj(C) (w = p_s^2, Km[m][q] = K(-q - m - nu)), i.e.
//     (I - Km conj(Km)) C = B - w Km conj(B),   C = G B - w (G Km) conj(B),  G = (I - Km conj(Km))^-1,
// exact to rounding. (Iterating C = B - w Km conj(C) gains only ~9 dB a pass: the leaks of 59
// carriers add coherently.) G and G Km depend on nu alone: computed once per CFO, then two
// nc x nc products a symbol. Only the carrier bins are summed: the other bins hold noise, whose
// image is ~20 dB below the noise.
void OFDMDemodulator::Impl::cancelMirrorImage(std::vector<Complex>& freq, Complex phasor_at_start) {
    using cd = std::complex<double>;
    const int N = static_cast<int>(config.fft_size);
    const size_t nc = std::min<size_t>(config.num_carriers, all_carrier_fft_indices.size());
    if (nc == 0 || static_cast<int>(freq.size()) != N) return;
    if (mirror_bins_.size() != nc) {
        mirror_bins_.resize(nc);
        for (size_t l = 0; l < nc; ++l) {
            const int b = all_carrier_fft_indices[l];
            mirror_bins_[l] = b < N / 2 ? b : b - N;  // signed bin
        }
        mirror_nu_ = std::numeric_limits<double>::quiet_NaN();
    }
    const double nu = 2.0 * baseband_mix_hz_ * N / static_cast<double>(config.sample_rate);
    if (!(nu == mirror_nu_)) {
        mirror_nu_ = nu;
        mirror_active_ = false;
        // Km[m][q] = K(x), x = -(q + m) - nu. Whole-bin x: 1 at x = 0 mod N, else exactly 0.
        std::vector<cd> km(nc * nc);
        for (size_t m = 0; m < nc; ++m) {
            for (size_t q = 0; q < nc; ++q) {
                const double x = -static_cast<double>(mirror_bins_[q] + mirror_bins_[m]) - nu;
                const double xr = std::round(x);
                cd k(0.0, 0.0);
                if (std::abs(x - xr) < 1e-9) {
                    if (static_cast<long long>(xr) % N == 0) k = 1.0;
                } else {
                    k = (1.0 - std::polar(1.0, 2.0 * M_PI * x)) /
                        (static_cast<double>(N) * (1.0 - std::polar(1.0, 2.0 * M_PI * x / N)));
                }
                km[m * nc + q] = k;
                mirror_active_ = mirror_active_ || std::abs(k) > 1e-9;
            }
        }
        if (mirror_active_) {
            // Solve (I - Km conj(Km)) [G | G Km] = [I | Km] by Gauss-Jordan with partial pivoting.
            const size_t w2 = 3 * nc;
            std::vector<cd> aug(nc * w2, cd(0.0, 0.0));
            for (size_t m = 0; m < nc; ++m) {
                for (size_t q = 0; q < nc; ++q) {
                    cd kk(0.0, 0.0);
                    for (size_t j = 0; j < nc; ++j) kk += km[m * nc + j] * std::conj(km[j * nc + q]);
                    aug[m * w2 + q] = (m == q ? 1.0 : 0.0) - kk;
                    aug[m * w2 + 2 * nc + q] = km[m * nc + q];
                }
                aug[m * w2 + nc + m] = 1.0;
            }
            for (size_t c = 0; c < nc; ++c) {
                size_t piv = c;
                for (size_t r = c + 1; r < nc; ++r) {
                    if (std::abs(aug[r * w2 + c]) > std::abs(aug[piv * w2 + c])) piv = r;
                }
                if (piv != c) {
                    for (size_t j = 0; j < w2; ++j) std::swap(aug[c * w2 + j], aug[piv * w2 + j]);
                }
                const cd d = aug[c * w2 + c];
                for (size_t j = 0; j < w2; ++j) aug[c * w2 + j] /= d;
                for (size_t r = 0; r < nc; ++r) {
                    if (r == c) continue;
                    const cd f = aug[r * w2 + c];
                    if (f == cd(0.0, 0.0)) continue;
                    for (size_t j = c; j < w2; ++j) aug[r * w2 + j] -= f * aug[c * w2 + j];
                }
            }
            mirror_g_.resize(nc * nc);
            mirror_gk_.resize(nc * nc);
            for (size_t m = 0; m < nc; ++m) {
                for (size_t q = 0; q < nc; ++q) {
                    const cd g = aug[m * w2 + nc + q], gk = aug[m * w2 + 2 * nc + q];
                    mirror_g_[m * nc + q] = Complex(static_cast<float>(g.real()), static_cast<float>(g.imag()));
                    mirror_gk_[m * nc + q] = Complex(static_cast<float>(gk.real()), static_cast<float>(gk.imag()));
                }
            }
        }
    }
    if (!mirror_active_) return;  // the image is orthogonal to every carrier: nothing to remove

    const Complex w = phasor_at_start * phasor_at_start;
    auto& b = mirror_b_;
    b.resize(nc);
    for (size_t l = 0; l < nc; ++l) b[l] = freq[static_cast<size_t>(all_carrier_fft_indices[l])];
    for (size_t m = 0; m < nc; ++m) {
        Complex direct(0, 0), image(0, 0);
        const Complex* g = &mirror_g_[m * nc];
        const Complex* gk = &mirror_gk_[m * nc];
        for (size_t q = 0; q < nc; ++q) {
            direct += g[q] * b[q];
            image += gk[q] * std::conj(b[q]);
        }
        freq[static_cast<size_t>(all_carrier_fft_indices[m])] = direct - w * image;
    }
}

} // namespace ultra
