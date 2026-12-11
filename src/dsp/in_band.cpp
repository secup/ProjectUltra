#include "ultra/in_band.hpp"

#include <cmath>
#include <map>
#include <memory>
#include <mutex>

namespace ultra::in_band {

namespace {

struct RateEntry {
    std::vector<float> coeffs;
    double noise_bandwidth_hz = 0.0;
    double rho2_sum = 0.0;  // sum over every lag of the output's squared normalized autocorrelation
};

RateEntry makeEntry(double fs) {
    RateEntry e;
    e.coeffs = FIRFilter::bandpass(kTaps, kLowHz, kHighHz, static_cast<float>(fs)).coefficients();
    double sum_h2 = 0.0;
    for (const float h : e.coeffs) sum_h2 += static_cast<double>(h) * static_cast<double>(h);
    e.noise_bandwidth_hz = sum_h2 * fs / 2.0;
    const size_t n = e.coeffs.size();
    for (size_t k = 0; k < n; ++k) {
        double r = 0.0;
        for (size_t i = 0; i + k < n; ++i) {
            r += static_cast<double>(e.coeffs[i]) * static_cast<double>(e.coeffs[i + k]);
        }
        const double rho = sum_h2 > 0.0 ? r / sum_h2 : 0.0;
        e.rho2_sum += (k == 0 ? 1.0 : 2.0) * rho * rho;
    }
    return e;
}

// One entry per sample rate, never erased: references handed out stay valid.
const RateEntry& entryFor(double fs) {
    static const RateEntry k48 = makeEntry(kSampleRateHz);
    if (fs == kSampleRateHz) return k48;
    static std::mutex mutex;
    static std::map<double, std::unique_ptr<const RateEntry>> others;
    std::lock_guard<std::mutex> lock(mutex);
    auto& slot = others[fs];
    if (!slot) slot = std::make_unique<const RateEntry>(makeEntry(fs));
    return *slot;
}

}  // namespace

const std::vector<float>& coefficients(double fs) { return entryFor(fs).coeffs; }

FIRFilter filter(double fs) { return FIRFilter(entryFor(fs).coeffs); }

double noiseBandwidthHz(double fs) { return entryFor(fs).noise_bandwidth_hz; }

double powerResponse(double hz, double fs) {
    const std::vector<float>& h = entryFor(fs).coeffs;
    double re = 0.0, im = 0.0;
    for (size_t i = 0; i < h.size(); ++i) {
        const double ph = 2.0 * 3.14159265358979323846 * hz * static_cast<double>(i) / fs;
        re += static_cast<double>(h[i]) * std::cos(ph);
        im -= static_cast<double>(h[i]) * std::sin(ph);
    }
    return re * re + im * im;
}

double meanPowerResponse(const std::vector<float>& hz, double fs) {
    if (hz.empty()) return 1.0;
    double sum = 0.0;
    for (const float f : hz) sum += powerResponse(static_cast<double>(f), fs);
    return sum / static_cast<double>(hz.size());
}

double meanPowerRelativeSd(size_t outputs, double fs) {
    if (outputs == 0) return 1.0;
    return std::sqrt(2.0 * entryFor(fs).rho2_sum / static_cast<double>(outputs));
}

float powerRatioSdDb(float snr_db, double ratio_rel_sd) {
    if (!std::isfinite(snr_db) || !(ratio_rel_sd >= 0.0)) return std::nanf("");
    const double snr = std::pow(10.0, static_cast<double>(snr_db) / 10.0);
    return static_cast<float>(10.0 / std::log(10.0) * (1.0 + 1.0 / snr) * ratio_rel_sd);
}

double normalUpperQuantile(double p) {
    if (!(p > 0.0 && p < 1.0)) return std::nan("");
    double lo = -40.0, hi = 40.0;
    for (int it = 0; it < 200; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (0.5 * std::erfc(mid / std::sqrt(2.0)) > p) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

double noisePowerFraction(double fs) { return noiseBandwidthHz(fs) / (fs / 2.0); }

double broadbandToInBandDb(double fs) { return 10.0 * std::log10((fs / 2.0) / noiseBandwidthHz(fs)); }

Power spanPower(std::span<const float> x, size_t settle, double fs) {
    Power p;
    if (x.size() <= settle) return p;
    FIRFilter f = filter(fs);
    for (size_t i = 0; i < settle; ++i) f.process(x[i]);
    double sum_sq = 0.0;
    for (size_t i = settle; i < x.size(); ++i) {
        const float y = f.process(x[i]);
        sum_sq += static_cast<double>(y) * static_cast<double>(y);
    }
    p.samples = x.size() - settle;
    p.mean = sum_sq / static_cast<double>(p.samples);
    return p;
}

}  // namespace ultra::in_band
