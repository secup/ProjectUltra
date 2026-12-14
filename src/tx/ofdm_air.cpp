#include "tx/ofdm_air.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "dsp/fft.hpp"
#include "tx/band_filter.hpp"

namespace ultra::tx {

namespace {

constexpr double kModulateRms = 0.1;  // phy's level before G; only ratios survive
constexpr std::size_t kOversample = 4;

}  // namespace

const sync::ChirpGeometry& ofdmChirp(const phy::OfdmGeometry& geometry) {
    return geometry == phy::kNarrowOfdm ? sync::kNarrowChirp : sync::kWideChirp;
}

double envelopePeak(std::span<const float> audio) {
    std::size_t length = 1;
    while (length < audio.size() + 64)
        length *= 2;
    std::vector<dsp::Complex> z(length);
    std::copy(audio.begin(), audio.end(), z.begin());
    dsp::Fft(length).forward(z);
    const dsp::Fft fine(length * kOversample);
    std::vector<dsp::Complex> spectrum(fine.length());
    for (std::size_t k = 1; k < length / 2; ++k)
        spectrum[k] = 2.0F * static_cast<float>(kOversample) * z[k];
    fine.inverse(spectrum);
    double largest = 0.0;
    for (const dsp::Complex& s : spectrum)
        largest = std::max(largest, static_cast<double>(std::abs(s)));
    return largest;
}

OfdmFrameOnAir ofdmFrameOnAir(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                              const OfdmAirSettings& settings) {
    const double peak = settings.peak;
    const std::span<const float> taps = settings.taps;
    std::vector<float> frame;
    phy::ofdmModulate(tables, air, kModulateRms, frame);
    const std::vector<float> controlled = controlOfdmPeaks(tables, frame, settings.control);
    BandFiltered filtered = filterBand(controlled, taps);
    const double measured = envelopePeak(filtered.samples);
    assert(std::isfinite(peak) && peak > 0.0 && std::isfinite(measured) && measured > 0.0);
    const double gain = peak / measured;
    for (float& s : filtered.samples)
        s = static_cast<float>(s * gain);
    return {.samples = std::move(filtered.samples),
            .frame_start = filtered.lead,
            .frame_samples = controlled.size()};
}

OfdmKeyDown ofdmKeyDown(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                        sync::ChirpOrder order, const OfdmAirSettings& settings) {
    const double peak = settings.peak;
    const std::span<const float> taps = settings.taps;
    std::vector<float> frame;
    phy::ofdmModulate(tables, air, kModulateRms, frame);
    const std::vector<float> controlled = controlOfdmPeaks(tables, frame, settings.control);
    // The chirp's plateau at the filtered frame's peak, so one G puts both at the PEP.
    const double frame_peak = envelopePeak(filterBand(controlled, taps).samples);
    std::vector<float> job = sync::dualChirp(ofdmChirp(tables.shape.geometry), frame_peak, order);
    assert(std::isfinite(frame_peak) && frame_peak > 0.0);
    const std::size_t chirp_samples = job.size();
    job.insert(job.end(), controlled.begin(), controlled.end());
    BandFiltered filtered = filterBand(job, taps);
    const double measured = envelopePeak(filtered.samples);
    assert(std::isfinite(peak) && peak > 0.0 && std::isfinite(measured) && measured > 0.0);
    const double gain = peak / measured;
    for (float& s : filtered.samples)
        s = static_cast<float>(s * gain);
    return {.samples = std::move(filtered.samples),
            .chirp_start = filtered.lead,
            .frame_start = filtered.lead + chirp_samples,
            .frame_samples = controlled.size(),
            .chirp_amplitude = frame_peak * gain / peak};
}

}  // namespace ultra::tx
