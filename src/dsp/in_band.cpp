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
};

RateEntry makeEntry(double fs) {
    RateEntry e;
    e.coeffs = FIRFilter::bandpass(kTaps, kLowHz, kHighHz, static_cast<float>(fs)).coefficients();
    double sum_h2 = 0.0;
    for (const float h : e.coeffs) sum_h2 += static_cast<double>(h) * static_cast<double>(h);
    e.noise_bandwidth_hz = sum_h2 * fs / 2.0;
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
