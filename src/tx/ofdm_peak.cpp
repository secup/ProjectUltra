#include "tx/ofdm_peak.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace ultra::tx {

namespace {

using dsp::Complex;

std::size_t symbolStart(const phy::OfdmGeometry& geometry, std::size_t data_symbol) {
    return (phy::kLtsSymbols + data_symbol) * phy::symbolSamples(geometry);
}

// The symbol's analytic spectrum: twice its positive-frequency carriers, nothing else. Its
// inverse FFT is the analytic signal, whose real part is the body.
std::vector<Complex> analyticSpectrum(const phy::OfdmGeometry& geometry, const dsp::Fft& fft,
                                      std::span<const float> body) {
    std::vector<Complex> z(body.begin(), body.end());
    fft.forward(z);
    std::vector<Complex> spectrum(geometry.fft_size);
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        const std::size_t bin = phy::carrierBin(geometry, c);
        spectrum[bin] = 2.0F * z[bin];
    }
    return spectrum;
}

float envelopeRms(std::span<const Complex> signal) {
    double sum = 0.0;
    for (const Complex& z : signal)
        sum += static_cast<double>(std::norm(z));
    return static_cast<float>(std::sqrt(sum / static_cast<double>(signal.size())));
}

struct Symbol {
    const phy::OfdmTables& tables;
    const dsp::Fft& fft;
    std::size_t index;            // data symbol
    std::vector<Complex> wanted;  // the analytic spectrum phy built
};

// One pass on `spectrum`: each envelope sample over `level` is pulled in by (level / magnitude)
// to the power `strength`, then only the carriers are kept, the pilots among them as clipped.
void clipAndProject(const Symbol& symbol, float level, float strength,
                    std::vector<Complex>& spectrum) {
    const phy::OfdmGeometry& geometry = symbol.tables.shape.geometry;
    symbol.fft.inverse(spectrum);
    for (Complex& z : spectrum) {
        const float magnitude = std::abs(z);
        if (magnitude > level) z *= std::pow(level / magnitude, strength);
    }
    symbol.fft.forward(spectrum);
    std::vector<Complex> kept(geometry.fft_size);
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        const std::size_t bin = phy::carrierBin(geometry, c);
        kept[bin] = spectrum[bin];
    }
    spectrum = std::move(kept);
}

// The whole symbol scaled by 1 / a, a its coherent gain on the wanted cells.
void restoreGain(const Symbol& symbol, std::vector<Complex>& spectrum) {
    std::complex<double> cross = 0.0;
    double power = 0.0;
    for (std::size_t n = 0; n < spectrum.size(); ++n) {
        cross +=
            std::conj(std::complex<double>(symbol.wanted[n])) * std::complex<double>(spectrum[n]);
        power += static_cast<double>(std::norm(symbol.wanted[n]));
    }
    if (power <= 0.0) return;
    // The clip keeps each sample's phase, so the clipped symbol correlates positively with the
    // wanted one.
    assert(std::abs(cross) > 0.0);
    const auto inverse = static_cast<Complex>(power / cross);
    for (Complex& z : spectrum)
        z *= inverse;
}

// The pull's exponent on pass `pass` of `passes`: 1 (onto the level) rising to kLastPassStrength.
float passStrength(int pass, int passes) {
    if (passes < 2) return 1.0F;
    return 1.0F +
           (kLastPassStrength - 1.0F) * static_cast<float>(pass) / static_cast<float>(passes - 1);
}

}  // namespace

std::vector<dsp::Complex> symbolCells(const phy::OfdmGeometry& geometry,
                                      std::span<const float> frame, std::size_t symbol,
                                      CellAperture aperture) {
    const std::size_t advance =
        aperture == CellAperture::Receiver ? phy::defaultOfdmAdvance(geometry) : 0;
    const std::size_t body = symbol * phy::symbolSamples(geometry) + geometry.cp_samples - advance;
    assert(body + geometry.fft_size <= frame.size());
    std::vector<Complex> z(frame.begin() + static_cast<std::ptrdiff_t>(body),
                           frame.begin() + static_cast<std::ptrdiff_t>(body + geometry.fft_size));
    const dsp::Fft fft(geometry.fft_size);
    fft.forward(z);
    std::vector<Complex> cells(geometry.carriers);
    for (std::size_t c = 0; c < geometry.carriers; ++c)
        cells[c] = z[phy::carrierBin(geometry, c)];
    return cells;
}

std::vector<float> controlOfdmPeaks(const phy::OfdmTables& tables, std::span<const float> frame,
                                    const OfdmPeakControl& control) {
    const phy::OfdmGeometry& geometry = tables.shape.geometry;
    assert(frame.size() == phy::frameSamples(tables.shape));
    assert(isValid(control));
    std::vector<float> out(frame.begin(), frame.end());
    // No pass is no change, bit for bit (Codex on e094c995: an FFT round trip is not a bypass).
    if (control.iterations == 0) return out;
    const dsp::Fft fft(geometry.fft_size);
    for (std::size_t s = 0, symbols = phy::dataSymbols(tables.shape); s < symbols; ++s) {
        const std::size_t start = symbolStart(geometry, s);
        const std::span<const float> body =
            frame.subspan(start + geometry.cp_samples, geometry.fft_size);
        const Symbol symbol{tables, fft, s, analyticSpectrum(geometry, fft, body)};
        std::vector<Complex> spectrum = symbol.wanted;
        fft.inverse(spectrum);
        const float level = static_cast<float>(control.clip_ratio) * envelopeRms(spectrum);
        spectrum = symbol.wanted;
        for (int i = 0; i < control.iterations; ++i)
            clipAndProject(symbol, level, passStrength(i, control.iterations), spectrum);
        if (control.unit_gain) restoreGain(symbol, spectrum);
        fft.inverse(spectrum);
        // The body, then its last cp_samples copied in front: the CP is the processed symbol's.
        for (std::size_t n = 0; n < geometry.fft_size; ++n)
            out[start + geometry.cp_samples + n] = spectrum[n].real();
        for (std::size_t n = 0; n < geometry.cp_samples; ++n)
            out[start + n] = spectrum[geometry.fft_size - geometry.cp_samples + n].real();
    }
    return out;
}

CarrierCellSums carrierCellSums(std::size_t carriers) {
    return {.cross = std::vector<std::complex<double>>(carriers),
            .px = std::vector<double>(carriers, 0.0),
            .py = std::vector<double>(carriers, 0.0),
            .cells = std::vector<std::size_t>(carriers, 0),
            .unit = 0.0};
}

void addCell(CarrierCellSums& sums, std::size_t k, std::complex<double> x, std::complex<double> y) {
    sums.cross[k] += y * std::conj(x);
    sums.px[k] += std::norm(x);
    sums.py[k] += std::norm(y);
    ++sums.cells[k];
}

namespace {

using CarrierSums = CarrierCellSums;

// The sums over the cells of one role: the data cells (role >= 0) or the pilots.
CarrierSums carrierSums(const phy::OfdmTables& tables, std::span<const float> rendered,
                        std::span<const float> reference, CellAperture aperture,
                        bool pilots_only = false) {
    using Wide = std::complex<double>;
    const phy::OfdmGeometry& g = tables.shape.geometry;
    CarrierSums sums = carrierCellSums(g.carriers);
    double pilot_power = 0.0;
    std::size_t pilots = 0;
    for (std::size_t d = 0, symbols = phy::dataSymbols(tables.shape); d < symbols; ++d) {
        const auto y = symbolCells(g, rendered, phy::kLtsSymbols + d, aperture);
        const auto x = symbolCells(g, reference, phy::kLtsSymbols + d, aperture);
        for (std::size_t c = 0; c < g.carriers; ++c) {
            const std::int32_t role = tables.roles[d * g.carriers + c];
            const Wide xc(x[c].real(), x[c].imag());
            if (role == phy::kPilotCell) {
                pilot_power += std::norm(xc);
                ++pilots;
            }
            if (pilots_only ? role != phy::kPilotCell : role < 0) continue;
            addCell(sums, c, xc, Wide(y[c].real(), y[c].imag()));
        }
    }
    sums.unit = pilots == 0 ? 0.0 : pilot_power / static_cast<double>(pilots);
    return sums;
}

}  // namespace

DataCellPowers dataCellPowers(const phy::OfdmTables& tables, std::span<const float> rendered,
                              std::span<const float> reference, CellAperture aperture) {
    const CarrierSums sums = carrierSums(tables, rendered, reference, aperture);
    double coherent = 0.0;
    double total = 0.0;
    std::size_t data_cells = 0;
    for (std::size_t c = 0; c < sums.px.size(); ++c) {
        data_cells += sums.cells[c];
        if (sums.px[c] <= 0.0) continue;
        coherent += std::norm(sums.cross[c]) / sums.px[c];
        total += sums.py[c];
    }
    if (data_cells == 0 || sums.unit <= 0.0) return {0.0, 0.0};
    const double cells = static_cast<double>(data_cells);
    return {coherent / cells / sums.unit, total / cells / sums.unit};
}

std::vector<DataCellPowers> dataCellPowersPerCarrier(const phy::OfdmTables& tables,
                                                     std::span<const float> rendered,
                                                     std::span<const float> reference,
                                                     CellAperture aperture) {
    const CarrierSums sums = carrierSums(tables, rendered, reference, aperture);
    std::vector<DataCellPowers> out(sums.px.size(), DataCellPowers{0.0, 0.0});
    if (sums.unit <= 0.0) return out;
    for (std::size_t c = 0; c < out.size(); ++c) {
        if (sums.cells[c] == 0 || sums.px[c] <= 0.0) continue;
        const double cells = static_cast<double>(sums.cells[c]);
        out[c] = {std::norm(sums.cross[c]) / sums.px[c] / cells / sums.unit,
                  sums.py[c] / cells / sums.unit};
    }
    return out;
}

CarrierCellSums pilotCellSumsPerCarrier(const phy::OfdmTables& tables,
                                        std::span<const float> rendered,
                                        std::span<const float> reference, CellAperture aperture) {
    return carrierSums(tables, rendered, reference, aperture, true);
}

}  // namespace ultra::tx
