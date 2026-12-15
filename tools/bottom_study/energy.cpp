// A frame's energy after the transmitter's peak control, reported quantity by quantity
// (study.hpp, EnergyReport). The envelope is the analytic signal's, the spectrum a Welch average
// (4096-point Hann, half overlap) of the whole keyed output.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "base/rung.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "study.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace bs {

namespace {
constexpr double kPeak = 0.5;  // common.cpp's
constexpr ultra::dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};
}  // namespace

EnergyReport measureEnergy(std::span<const float> frame) {
    using namespace ultra;
    const tx::Controlled controlled =
        tx::controlPeak(frame, tx::robustPeakControl(Modulation::Fsk16), kPeak);
    EnergyReport e;
    e.body_s = static_cast<double>(frame.size()) / kFs;
    e.keyed_s = static_cast<double>(controlled.samples.size()) / kFs;
    e.body_papr_db = tx::envelopePaprDb(std::span(controlled.samples).subspan(controlled.lead, frame.size()));
    // The envelope, aligned: output n + delay is input n's analytic sample.
    dsp::AnalyticFilter analytic(kAnalytic, kFs);
    const std::size_t delay = analytic.delaySamples();
    std::vector<float> padded(controlled.samples);
    padded.resize(padded.size() + delay, 0.0F);
    std::vector<dsp::Complex> z(padded.size());
    analytic.process(padded, z);
    double body = 0.0, keyed = 0.0, peak = 0.0;
    for (std::size_t n = 0; n < controlled.samples.size(); ++n) {
        const double p = std::norm(std::complex<double>(z[n + delay]));
        keyed += p;
        if (n >= controlled.lead && n < controlled.lead + frame.size()) body += p;
        peak = std::max(peak, p);
    }
    e.body_energy_peak_s = body / (kPeak * kPeak) / kFs;
    e.keyed_energy_peak_s = keyed / (kPeak * kPeak) / kFs;
    e.peak_db = 10.0 * std::log10(peak / (kPeak * kPeak));
    // Welch spectrum of the keyed output.
    constexpr std::size_t kN = 4096;
    dsp::Fft fft(kN);
    std::vector<double> psd(kN / 2 + 1, 0.0);
    std::vector<dsp::Complex> buf(kN);
    const std::size_t total = controlled.samples.size();
    for (std::size_t start = 0; start + kN <= std::max(total, kN); start += kN / 2) {
        for (std::size_t n = 0; n < kN; ++n) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * n / kN);
            const float v = start + n < total ? controlled.samples[start + n] : 0.0F;
            buf[n] = dsp::Complex(static_cast<float>(w * v), 0.0F);
        }
        fft.forward(buf);
        for (std::size_t k = 0; k <= kN / 2; ++k) psd[k] += std::norm(std::complex<double>(buf[k]));
        if (start + kN >= total) break;
    }
    double sum = 0.0, outside = 0.0;
    for (std::size_t k = 0; k <= kN / 2; ++k) {
        sum += psd[k];
        const double f = k * kFs / kN;
        if (f < 300.0 || f > 2700.0) outside += psd[k];
    }
    double acc = 0.0;
    bool lo_set = false;
    for (std::size_t k = 0; k <= kN / 2; ++k) {
        acc += psd[k];
        if (!lo_set && acc >= 0.005 * sum) {
            e.occupied_lo_hz = k * kFs / kN;
            lo_set = true;
        }
        if (acc >= 0.995 * sum) {
            e.occupied_hi_hz = k * kFs / kN;
            break;
        }
    }
    e.outside_band_db = 10.0 * std::log10(std::max(outside, 1e-300) / sum);
    return e;
}

void printEnergy(const std::string& name, const EnergyReport& e) {
    std::printf("# %s\n# body_s keyed_s body_papr_db body_energy_peak_s keyed_energy_peak_s peak_db occ99_lo_hz occ99_hi_hz outside_300_2700_db\n",
                name.c_str());
    std::printf("%.4f %.4f %.3f %.4f %.4f %.3f %.0f %.0f %.1f\n", e.body_s, e.keyed_s, e.body_papr_db,
                e.body_energy_peak_s, e.keyed_energy_peak_s, e.peak_db, e.occupied_lo_hz, e.occupied_hi_hz,
                e.outside_band_db);
}

}  // namespace bs
