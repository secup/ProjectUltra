#include "ofdm_peak_probe/measure.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <limits>
#include <numbers>
#include <span>

#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "sim/random.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::peakprobe {

namespace {

using dsp::Complex;
using Cd = std::complex<double>;

constexpr double kPeak = 0.5;
constexpr double kRms = 0.1;                 // phy's level for the reference cells
constexpr std::size_t kDataCells = 2592;     // ofdm_fer's codeword: every rung's air bits / bits
constexpr std::size_t kOversample = 4;       // envelope peaks between samples
constexpr std::size_t kGuardSamples = 1024;  // silence each side, so the envelope does not wrap

double db10(double ratio) {
    return 10.0 * std::log10(ratio);
}

std::vector<Complex> paddedSpectrum(std::span<const float> audio) {
    std::vector<Complex> z(audio.size() + 2 * kGuardSamples);
    std::copy(audio.begin(), audio.end(), z.begin() + kGuardSamples);
    dsp::Fft(z.size()).forward(z);
    return z;
}

double hzOf(std::size_t bin, std::size_t length) {
    return static_cast<double>(bin) * kSampleRateHz / static_cast<double>(length);
}

bool inBand(std::size_t bin, std::size_t length, Channel channel) {
    const double hz = hzOf(bin, length);
    return hz >= channel.low_hz && hz <= channel.high_hz;
}

}  // namespace

Channel channelOf(const phy::OfdmGeometry& geometry) {
    constexpr double kCentreHz = 1500.0;
    const double width = geometry == phy::kNarrowOfdm ? 500.0 : 2800.0;
    return {.low_hz = kCentreHz - width / 2.0, .high_hz = kCentreHz + width / 2.0};
}

double adjacentShare(std::span<const float> audio, Channel channel) {
    const std::vector<Complex> z = paddedSpectrum(audio);
    const double width = channel.high_hz - channel.low_hz;
    const double below_high = channel.low_hz - kAdjacentGuardHz;
    const double above_low = channel.high_hz + kAdjacentGuardHz;
    double below = 0.0;
    double above = 0.0;
    double all = 0.0;
    for (std::size_t k = 1; k < z.size() / 2; ++k) {
        const double hz = hzOf(k, z.size());
        const auto power = static_cast<double>(std::norm(z[k]));
        all += power;
        if (hz >= below_high - width && hz <= below_high) below += power;
        if (hz >= above_low && hz <= above_low + width) above += power;
    }
    return std::max(below, above) / all;
}

double paprDb(std::span<const float> audio, Interval frame, const Channel* channel) {
    const std::vector<Complex> z = paddedSpectrum(audio);
    const dsp::Fft fine(z.size() * kOversample);
    std::vector<Complex> spectrum(fine.length());
    for (std::size_t k = 1; k < z.size() / 2; ++k)
        if (channel == nullptr || inBand(k, z.size(), *channel))
            spectrum[k] = 2.0F * static_cast<float>(kOversample) * z[k];
    fine.inverse(spectrum);
    double largest = 0.0;
    double sum = 0.0;
    const std::size_t first = (kGuardSamples + frame.from) * kOversample;
    const std::size_t count = frame.length * kOversample;
    for (std::size_t i = first; i < first + count; ++i) {
        const double magnitude = std::abs(spectrum[i]);
        largest = std::max(largest, magnitude);
        sum += magnitude * magnitude;
    }
    return 20.0 * std::log10(largest / std::sqrt(sum / static_cast<double>(count)));
}

namespace {

double outOfBandShare(std::span<const float> audio, Channel channel) {
    const std::vector<Complex> z = paddedSpectrum(audio);
    double outside = 0.0;
    double all = 0.0;
    for (std::size_t k = 1; k < z.size() / 2; ++k) {
        const auto power = static_cast<double>(std::norm(z[k]));
        all += power;
        if (!inBand(k, z.size(), channel)) outside += power;
    }
    return outside / all;
}

// The taps' response at each carrier.
std::vector<double> filterAtCarriers(const phy::OfdmGeometry& geometry,
                                     std::span<const float> taps) {
    std::vector<double> response(geometry.carriers);
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        const double f = static_cast<double>(phy::carrierBin(geometry, c)) *
                         phy::carrierSpacingHz(geometry) / kSampleRateHz;
        Cd sum = 0.0;
        for (std::size_t n = 0; n < taps.size(); ++n)
            sum += static_cast<double>(taps[n]) *
                   std::polar(1.0, -2.0 * std::numbers::pi * f * static_cast<double>(n));
        response[c] = std::abs(sum);
    }
    return response;
}

struct Sums {
    std::vector<Cd> cross;      // per carrier, sum conj(H X) Y over data cells
    std::vector<double> power;  // per carrier, sum |H X|^2
    double data_error = 0.0;
    double data_power = 0.0;
    double known_error = 0.0;
    double known_power = 0.0;
};

// The LTS pair's gain at each carrier: the key-down's cells over phy's, both symbols averaged.
std::vector<Cd> ltsGain(const phy::OfdmGeometry& geometry, std::span<const float> reference,
                        std::span<const float> sent) {
    std::vector<Cd> gain(geometry.carriers);
    for (std::size_t symbol = 0; symbol < phy::kLtsSymbols; ++symbol) {
        const std::vector<Complex> x = tx::symbolCells(geometry, reference, symbol);
        const std::vector<Complex> y = tx::symbolCells(geometry, sent, symbol);
        for (std::size_t c = 0; c < geometry.carriers; ++c)
            gain[c] += Cd(y[c]) / Cd(x[c]) / static_cast<double>(phy::kLtsSymbols);
    }
    return gain;
}

// Every data symbol's cells against H X; returns the trial's |a| (all carriers together).
double readCells(const phy::OfdmTables& tables, std::span<const float> reference,
                 std::span<const float> sent, const std::vector<Cd>& h, Sums& sums) {
    const phy::OfdmGeometry& geometry = tables.shape.geometry;
    Cd cross = 0.0;
    double power = 0.0;
    for (std::size_t s = 0, symbols = phy::dataSymbols(tables.shape); s < symbols; ++s) {
        const std::vector<Complex> x = tx::symbolCells(geometry, reference, phy::kLtsSymbols + s);
        const std::vector<Complex> y = tx::symbolCells(geometry, sent, phy::kLtsSymbols + s);
        for (std::size_t c = 0; c < geometry.carriers; ++c) {
            const Cd z = h[c] * Cd(x[c]);
            const double error = std::norm(Cd(y[c]) - z);
            if (tables.roles[s * geometry.carriers + c] < 0) {
                sums.known_error += error;
                sums.known_power += std::norm(z);
                continue;
            }
            sums.cross[c] += std::conj(z) * Cd(y[c]);
            sums.power[c] += std::norm(z);
            sums.data_error += error;
            sums.data_power += std::norm(z);
            cross += std::conj(z) * Cd(y[c]);
            power += std::norm(z);
        }
    }
    return std::abs(cross) / power;
}

// The LTS pair's difference as the receiver reads it (each body's cells at the carriers,
// sum |L1 - L2|^2 over sum |L1|^2), and the LTS gain's departure from the filter's response
// (common gain removed), both dB.
std::pair<double, double> readLts(const phy::OfdmGeometry& geometry, std::span<const float> sent,
                                  const std::vector<Cd>& h, const std::vector<double>& filter) {
    const std::vector<Complex> first = tx::symbolCells(geometry, sent, 0);
    const std::vector<Complex> second = tx::symbolCells(geometry, sent, 1);
    double difference = 0.0;
    double pair = 0.0;
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        difference += static_cast<double>(std::norm(second[c] - first[c]));
        pair += static_cast<double>(std::norm(first[c]));
    }
    std::vector<double> ratio_db(geometry.carriers);
    double mean = 0.0;
    for (std::size_t c = 0; c < geometry.carriers; ++c) {
        ratio_db[c] = 20.0 * std::log10(std::abs(h[c]) / filter[c]);
        mean += ratio_db[c] / static_cast<double>(geometry.carriers);
    }
    double worst = 0.0;
    for (const double r : ratio_db)
        worst = std::max(worst, std::abs(r - mean));
    return {db10(difference / pair), worst};
}

double stdOf(const std::vector<double>& values) {
    double mean = 0.0;
    for (const double v : values)
        mean += v / static_cast<double>(values.size());
    double sum = 0.0;
    for (const double v : values)
        sum += (v - mean) * (v - mean);
    return std::sqrt(sum / static_cast<double>(values.size()));
}

void readCarriers(const phy::OfdmGeometry& geometry, const Sums& sums, Result& r) {
    r.gain_min_db = std::numeric_limits<double>::max();
    r.gain_max_db = std::numeric_limits<double>::lowest();
    double edge = 0.0;
    const std::size_t last = geometry.carriers - 1;
    for (std::size_t c = 0; c <= last; ++c) {
        const double db = 20.0 * std::log10(std::abs(sums.cross[c]) / sums.power[c]);
        r.gain_min_db = std::min(r.gain_min_db, db);
        r.gain_max_db = std::max(r.gain_max_db, db);
        if (c < 2 || c + 2 > last) edge += db / 4.0;
        if (c == last / 2) r.gain_centre_db = db;
    }
    r.gain_edge_db = edge;
    r.evm_db = db10(sums.data_error / sums.data_power);
    r.known_db = sums.known_power > 0.0 ? db10(sums.known_error / sums.known_power) : 0.0;
}

std::vector<std::uint8_t> randomAir(sim::Random& random, std::size_t bits) {
    std::vector<std::uint8_t> air((bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.next());
    return air;
}

struct Run {
    Result result{};
    double below_sum = 0.0;
    std::vector<double> payload_gains_db;
};

// What every trial of a run shares: the frame's tables, the in-band filter's taps and its power
// response per carrier, and the setup.
struct TrialInputs {
    const phy::OfdmTables* tables;
    std::span<const float> taps;
    const std::vector<double>* filter;
    const Setup* setup;
};

void readTrial(const TrialInputs& in, std::span<const std::uint8_t> air, Sums& sums, Run& run) {
    const phy::OfdmTables& tables = *in.tables;
    const std::span<const float> taps = in.taps;
    const std::vector<double>& filter = *in.filter;
    const Setup& setup = *in.setup;
    const phy::OfdmGeometry& geometry = tables.shape.geometry;
    std::vector<float> reference;
    phy::ofdmModulate(tables, air, kRms, reference);
    const tx::OfdmKeyDown key =
        tx::ofdmKeyDown(tables, air, sync::ChirpOrder::UpDown,
                        {.peak = kPeak, .control = setup.control, .taps = taps});
    const std::span<const float> sent(key.samples.data() + key.frame_start, key.frame_samples);
    const std::vector<Cd> h = ltsGain(geometry, reference, sent);
    run.payload_gains_db.push_back(20.0 * std::log10(readCells(tables, reference, sent, h, sums)));
    const auto [pair_db, vs_filter_db] = readLts(geometry, sent, h, filter);
    Result& r = run.result;
    r.lts_pair_db = std::max(r.lts_pair_db, pair_db);
    r.lts_vs_filter_db = std::max(r.lts_vs_filter_db, vs_filter_db);
    const std::span<const float> data =
        sent.subspan(phy::kLtsSymbols * phy::symbolSamples(geometry));
    double power = 0.0;
    for (const float s : data)
        power += static_cast<double>(s) * s;
    run.below_sum += db10(2.0 * power / static_cast<double>(data.size()) / (kPeak * kPeak));
    const Channel channel = channelOf(geometry);
    const Interval frame{.from = key.frame_start, .length = key.frame_samples};
    r.papr_db = std::max(r.papr_db, paprDb(key.samples, frame, nullptr));
    r.papr_band_db = std::max(r.papr_band_db, paprDb(key.samples, frame, &channel));
    r.out_of_band_db = std::max(r.out_of_band_db, db10(outOfBandShare(key.samples, channel)));
    r.adjacent_db = std::max(r.adjacent_db, db10(adjacentShare(key.samples, channel)));
    // The worst trial's chirp level against the PEP (its plateau after G; 0 dB is at the PEP).
    const double chirp_db = 20.0 * std::log10(key.chirp_amplitude);
    if (std::abs(chirp_db) > std::abs(r.chirp_below_pep_db)) r.chirp_below_pep_db = chirp_db;
    r.samples = key.samples.size();
    r.tail = key.samples.size() - key.frame_start - key.frame_samples;
}

}  // namespace

Result measure(const Setup& setup) {
    const std::size_t air_bits =
        kDataCells * static_cast<std::size_t>(bitsPerSymbol(setup.modulation));
    const phy::OfdmTables tables = phy::ofdmTables({.geometry = setup.geometry,
                                                    .modulation = setup.modulation,
                                                    .pilot_spacing = setup.pilot_spacing,
                                                    .air_bits = air_bits});
    const std::vector<float>& taps = setup.taps;
    const std::vector<double> filter = filterAtCarriers(setup.geometry, taps);
    Sums sums{.cross = std::vector<Cd>(setup.geometry.carriers),
              .power = std::vector<double>(setup.geometry.carriers)};
    Run run;
    run.result.lts_pair_db = -400.0;
    run.result.out_of_band_db = -400.0;
    run.result.adjacent_db = -400.0;
    sim::Random random(setup.seed);
    for (std::size_t t = 0; t < setup.trials; ++t)
        readTrial({.tables = &tables, .taps = taps, .filter = &filter, .setup = &setup},
                  randomAir(random, air_bits), sums, run);
    readCarriers(setup.geometry, sums, run.result);
    run.result.data_below_pep_db = run.below_sum / static_cast<double>(setup.trials);
    run.result.gain_payload_std_db = stdOf(run.payload_gains_db);
    return run.result;
}

namespace {

// 0.5 s of a tone at `hz` and amplitude `amplitude`, 20 ms raised-cosine ramps: its crests every
// 32 samples from sample 0 at 1500 Hz.
std::vector<float> rampedTone(double hz, double amplitude) {
    constexpr std::size_t kLength = 24000;
    constexpr std::size_t kRamp = 960;
    std::vector<float> tone(kLength);
    for (std::size_t n = 0; n < kLength; ++n) {
        const std::size_t edge = std::min(n, kLength - 1 - n);
        const double ramp =
            edge >= kRamp ? 1.0
                          : 0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(edge) /
                                                 static_cast<double>(kRamp));
        tone[n] = static_cast<float>(
            amplitude * ramp *
            std::cos(2.0 * std::numbers::pi * hz * static_cast<double>(n) / kSampleRateHz));
    }
    return tone;
}

int checkPapr() {
    const std::vector<float> tone = rampedTone(1500.0, 1.0);
    int failures = 0;
    // A crest (n = 9600) and a zero crossing (n = 9608) as the interval's first sample.
    for (const std::size_t from : {std::size_t{9600}, std::size_t{9608}}) {
        const double papr = paprDb(tone, {.from = from, .length = 4800}, nullptr);
        if (!(std::abs(papr) <= 0.05)) {
            std::printf("self-test: a steady tone from sample %zu reads %.3f dB, expected 0\n",
                        from, papr);
            ++failures;
        }
    }
    return failures;
}

// The second tone inside a 500 Hz neighbour reads its share; outside both, nothing.
int checkAdjacent() {
    const Channel channel = channelOf(phy::kNarrowOfdm);
    const double inside = 10.0 * std::log10(0.01 / 1.01);
    int failures = 0;
    for (const double hz : {1175.0, 1825.0, 500.0, 2500.0}) {
        std::vector<float> audio = rampedTone(1500.0, 1.0);
        const std::vector<float> second = rampedTone(hz, 0.1);
        for (std::size_t n = 0; n < audio.size(); ++n)
            audio[n] += second[n];
        const double dbc = db10(adjacentShare(audio, channel));
        const bool counted = hz > 1000.0 && hz < 2000.0;
        const bool holds = counted ? std::abs(dbc - inside) <= 0.05 : dbc <= -60.0;
        if (!holds) {
            std::printf(
                "self-test: a tone at %.0f Hz reads %.2f dBc next to the 500 Hz channel, "
                "expected %s\n",
                hz, dbc, counted ? "-20.04" : "under -60");
            ++failures;
        }
    }
    return failures;
}

}  // namespace

int selfTest() {
    const int failures = checkPapr() + checkAdjacent();
    if (failures == 0) std::printf("self-test passed\n");
    return failures == 0 ? 0 : 1;
}

}  // namespace ultra::peakprobe
