#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/band_filter.hpp"
#include "dsp/fft.hpp"
#include "sim/if_filter.hpp"
#include "sim/if_tilt.hpp"
#include "sim/receiver.hpp"

namespace ultra::sim {

namespace {

// Two SSB filters a radio offers, 150 Hz skirts.
constexpr IfFilterConfig kWide{.low_hz = 300.0, .high_hz = 2900.0, .transition_hz = 150.0};
constexpr IfFilterConfig kSsb{.low_hz = 300.0, .high_hz = 2700.0, .transition_hz = 150.0};

IfFilterConfig tilted(IfFilterConfig config, double tilt_db) {
    config.tilt_db = tilt_db;
    return config;
}

// The tilt as stated, from the config alone: tilt_db more at high_hz than at low_hz, 0 dB midway.
double statedGain(const IfFilterConfig& config, double f_hz) {
    const double middle_hz = (config.low_hz + config.high_hz) / 2.0;
    return std::pow(10.0,
                    config.tilt_db * (f_hz - middle_hz) / (config.high_hz - config.low_hz) / 20.0);
}

// e, the IF model's error budget, and the promise over the flat band: e (1 + e) + e.
double budget() {
    return std::pow(10.0, -kIfStopbandDb / 20.0);
}
double flatPromise() {
    return budget() * (1.0 + budget()) + budget();
}
// The cascade's taps are rounded to float after a double sum (2^-24 of each tap), and the
// measuring FFT runs in float: each moves the response by ~1e-7 of the taps' absolute sum (~2
// here). 1e-5 covers both fifty times over and is 1 % of the promise.
constexpr double kFloatRounding = 1e-5;

// A filter's zero-phase response at k fs / points, k = 0 .. points / 2, from one FFT.
std::vector<double> measuredResponse(std::span<const dsp::Complex> taps, std::size_t points) {
    std::vector<dsp::Complex> spectrum(points);
    std::copy(taps.begin(), taps.end(), spectrum.begin());
    dsp::Fft(points).forward(spectrum);
    const std::size_t middle = taps.size() / 2;
    const auto centre = static_cast<double>(middle);
    std::vector<double> response(points / 2 + 1);
    for (std::size_t k = 0; k < response.size(); ++k) {
        const double phase =
            2.0 * std::numbers::pi * static_cast<double>(k) * centre / static_cast<double>(points);
        const std::complex<double> bin(spectrum[k].real(), spectrum[k].imag());
        response[k] = (bin * std::polar(1.0, phase)).real();
    }
    return response;
}

// The response at f_hz, summed directly in double.
double responseAt(std::span<const dsp::Complex> taps, double f_hz) {
    const std::size_t c = taps.size() / 2;
    double sum = taps[c].real();
    for (std::size_t j = 1; j <= c; ++j)
        sum += 2.0 * static_cast<double>(taps[c + j].real()) *
               std::cos(2.0 * std::numbers::pi * static_cast<double>(j) * f_hz / kSampleRateHz);
    return sum;
}

struct Measured {
    double flat_error = 0.0;  // the worst |H / T - 1| over the flat band
    double flat_peak = 0.0;   // the largest |H| there
    double stop_peak = 0.0;   // the largest |H| in the stopbands
};

// The response measured on a 2^20-point grid (0.046 Hz): far finer than any filter's ripple.
Measured measure(const IfFilter& filter) {
    constexpr std::size_t kPoints = std::size_t{1} << 20U;
    const IfFilterConfig& config = filter.config();
    const double half = config.transition_hz / 2.0;
    const std::vector<double> response = measuredResponse(filter.taps(), kPoints);
    Measured measured;
    for (std::size_t k = 0; k < response.size(); ++k) {
        const double f = kSampleRateHz * static_cast<double>(k) / static_cast<double>(kPoints);
        const double h = response[k];
        if (f >= config.low_hz + half && f <= config.high_hz - half) {
            measured.flat_error =
                std::max(measured.flat_error, std::abs(h / statedGain(config, f) - 1.0));
            measured.flat_peak = std::max(measured.flat_peak, std::abs(h));
        }
        if (f <= config.low_hz - half || f >= config.high_hz + half)
            measured.stop_peak = std::max(measured.stop_peak, std::abs(h));
    }
    return measured;
}

// The tilt FIR is certified within the budget over the fitted range. The cascade, measured,
// tracks the stated tilt within the flat-band promise, its -6 dB edges sit at half the stated
// gain (the band filter's 0.5 times the tilt), and its stopbands stay 60 dB under the flat band's
// peak.
void checkTiltedFilter(const IfFilterConfig& config) {
    const std::optional<IfTilt> tilt = designIfTilt(config);
    const std::optional<IfFilter> filter = IfFilter::design(config);
    CHECK(tilt.has_value() && filter.has_value());
    if (!tilt || !filter) return;
    CHECK(tilt->worst_error <= budget());
    CHECK(ifFilterWorstError(filter->taps(), config) <= flatPromise());
    const Measured measured = measure(*filter);
    CHECK(measured.flat_error <= flatPromise() + kFloatRounding);
    CHECK(dbFromAmplitudeRatio(measured.flat_peak / measured.stop_peak) >= kIfStopbandDb);
    // At a -6 dB edge the band filter is within e of 0.5 (its transition is antisymmetric about
    // the edge), and the tilt FIR within e of T.
    const double edge_error = (1.0 + 2.0 * budget()) * (1.0 + budget()) - 1.0;
    for (const double edge_hz : {config.low_hz, config.high_hz}) {
        const double edge = responseAt(filter->taps(), edge_hz);
        CHECK_NEAR(edge / (0.5 * statedGain(config, edge_hz)), 1.0, edge_error + kFloatRounding);
    }
}

}  // namespace

ULTRA_TEST(aTiltedFilterKeepsItsPromiseWhereMeasured) {
    for (const IfFilterConfig& base : {kWide, kSsb})
        for (const double tilt_db : {-12.0, -6.0, -3.0, 3.0, 6.0, 12.0})
            checkTiltedFilter(tilted(base, tilt_db));
}

namespace {

// Noise power through a receiver, per bin of a periodic-Hann-windowed DFT of kNoiseBlock samples
// (10 Hz bins), summed over the blocks. The window's square has DFT terms at 0, +-1 and +-2 only,
// so on locally white noise bins three or more apart are independent.
constexpr std::size_t kNoiseBlock = 4800;

std::vector<double> noisePowerPerBin(Receiver& receiver, std::size_t blocks) {
    for (std::size_t n = 0; n < 2 * receiver.latencySamples(); ++n)
        receiver.step(0.0F, false);
    const dsp::Fft fft(kNoiseBlock);
    std::vector<dsp::Complex> block(kNoiseBlock);
    std::vector<double> power(kNoiseBlock / 2 + 1, 0.0);
    for (std::size_t b = 0; b < blocks; ++b) {
        for (std::size_t n = 0; n < kNoiseBlock; ++n) {
            const double phase =
                2.0 * std::numbers::pi * static_cast<double>(n) / static_cast<double>(kNoiseBlock);
            const double window = 0.5 - 0.5 * std::cos(phase);
            block[n] = dsp::Complex(
                static_cast<float>(window * static_cast<double>(receiver.step(0.0F, false))), 0.0F);
        }
        fft.forward(block);
        for (std::size_t k = 0; k < power.size(); ++k)
            power[k] += std::norm(std::complex<double>(block[k].real(), block[k].imag()));
    }
    return power;
}

}  // namespace

// Noise through a tilted receiver: the power in 11 bins around 700 Hz and around 2500 Hz, three
// bins apart, differs by the stated tilt between them, tilt_db (2500 - 700) / (high - low) dB (the
// bins sit symmetrically, so the stated gain's exponential shape cancels). Each bin's power over
// the blocks is a sum of independent exponentials, so ln of a group's sum has variance
// sum mu^2 / (sum mu)^2 / blocks, mu the stated power per bin. Tolerance: four standard errors of
// the difference, plus what the flat-band promise allows the response to stray, both ways.
ULTRA_TEST(noiseThroughATiltedReceiverFollowsTheTilt) {
    constexpr std::size_t kBlocks = 400;
    constexpr double kBinHz = kSampleRateHz / static_cast<double>(kNoiseBlock);
    const IfFilterConfig config = tilted(kWide, kMaxIfTiltDb);
    Receiver receiver({.noise_sigma = 0.01, .if_filter = IfFilter::design(config)}, Random(11));
    const std::vector<double> power = noisePowerPerBin(receiver, kBlocks);
    double log_variance = 0.0;
    double group_db[2] = {0.0, 0.0};
    const double centres_hz[2] = {700.0, 2500.0};
    for (std::size_t g = 0; g < 2; ++g) {
        double sum = 0.0;
        double stated = 0.0;
        double stated_squares = 0.0;
        for (int i = -5; i <= 5; ++i) {
            const double f = centres_hz[g] + 3.0 * kBinHz * static_cast<double>(i);
            sum += power[static_cast<std::size_t>(std::lround(f / kBinHz))];
            const double mu = std::pow(statedGain(config, f), 2.0);
            stated += mu;
            stated_squares += mu * mu;
        }
        group_db[g] = dbFromPowerRatio(sum);
        log_variance += stated_squares / (stated * stated) / static_cast<double>(kBlocks);
    }
    const double expected_db =
        config.tilt_db * (centres_hz[1] - centres_hz[0]) / (config.high_hz - config.low_hz);
    const double tolerance_db = 4.0 * 10.0 / std::numbers::ln10 * std::sqrt(log_variance) +
                                dbFromAmplitudeRatio((1.0 + flatPromise()) / (1.0 - flatPromise()));
    CHECK_NEAR(group_db[1] - group_db[0], expected_db, tolerance_db);
}

// With no tilt the filter is today's band filter, tap for tap: the tilt FIR is the unit impulse
// and the band filter's rejection is kIfStopbandDb exactly.
ULTRA_TEST(aZeroTiltIsTheBandFilterBitForBit) {
    const IfFilterConfig configs[] = {
        kWide, kSsb, {.low_hz = 1250.0, .high_hz = 1750.0, .transition_hz = 100.0}};
    for (const IfFilterConfig& config : configs) {
        const std::optional<IfTilt> tilt = designIfTilt(config);
        CHECK(tilt.has_value() && tilt->taps == std::vector<float>{1.0F});
        const std::optional<IfFilter> filter = IfFilter::design(config);
        const std::optional<std::vector<float>> band =
            dsp::designBandFilter({.low_hz = config.low_hz,
                                   .high_hz = config.high_hz,
                                   .transition_hz = config.transition_hz,
                                   .stopband_db = kIfStopbandDb});
        CHECK(filter.has_value() && band.has_value());
        if (!filter || !band) continue;
        const std::span<const dsp::Complex> taps = filter->taps();
        CHECK(taps.size() == band->size());
        bool identical = taps.size() == band->size();
        for (std::size_t n = 0; identical && n < taps.size(); ++n)
            identical = taps[n] == dsp::Complex((*band)[n], 0.0F);
        CHECK(identical);
    }
}

// A tilt past kMaxIfTiltDb, or not finite, is refused by the validator and the designer alike;
// the bound itself is designed.
ULTRA_TEST(aTiltOutOfRangeIsRefused) {
    for (const double tilt_db : {-kMaxIfTiltDb, kMaxIfTiltDb}) {
        CHECK(isValid(tilted(kSsb, tilt_db)));
        CHECK(IfFilter::design(tilted(kSsb, tilt_db)).has_value());
    }
    const double past = std::nextafter(kMaxIfTiltDb, std::numeric_limits<double>::infinity());
    for (const double tilt_db :
         {-past, past, -2.0 * kMaxIfTiltDb, std::numeric_limits<double>::infinity(),
          std::numeric_limits<double>::quiet_NaN()}) {
        CHECK(!isValid(tilted(kSsb, tilt_db)));
        CHECK(!designIfTilt(tilted(kSsb, tilt_db)).has_value());
        CHECK(!IfFilter::design(tilted(kSsb, tilt_db)).has_value());
    }
}

}  // namespace ultra::sim
