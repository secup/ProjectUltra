// chirp_probe: how often ChirpDetector finds a dual chirp of a given geometry through a simulated
// path, and how well it locks (docs/design/sync.md, Short chirps). One line per SNR on stdout.
//
// chirp_probe --sweep-s S --gap-s G --band LOW:HIGH --fading awgn|good|moderate|poor
//             --snr-db A[,B...] [--cfo-hz F] [--seeds N] [--seed FIRST]
// chirp_probe --self-test

#include <algorithm>
#include <charconv>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "base/design_channel.hpp"
#include "base/units.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace {

using namespace ultra;

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr SampleTime kLead = 12345;

struct Options {
    sync::ChirpGeometry geometry = sync::kWideChirp;
    std::optional<ItuChannel> fading;
    std::vector<double> snrs_db;
    double cfo_hz = 7.3;
    std::uint64_t seeds = 200;
    std::uint64_t first_seed = 1;
};

std::optional<double> number(std::string_view text) {
    double value = 0.0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

// One option's value into `options`; false for a value it refuses.
bool fading(std::string_view value, Options& options) {
    if (value == "good")
        options.fading = kItuGood;
    else if (value == "moderate")
        options.fading = kItuModerate;
    else if (value == "poor")
        options.fading = kItuPoor;
    return value == "awgn" || options.fading.has_value();
}

bool band(std::string_view value, Options& options) {
    const auto colon = value.find(':');
    if (colon == std::string_view::npos) return false;
    const auto low = number(value.substr(0, colon));
    const auto high = number(value.substr(colon + 1));
    if (!low || !high || *low <= 0.0 || *high <= *low) return false;
    options.geometry.low_hz = *low;
    options.geometry.high_hz = *high;
    return true;
}

bool snrs(std::string_view value, Options& options) {
    while (!value.empty()) {
        const auto comma = value.find(',');
        const auto snr = number(value.substr(0, comma));
        if (!snr) return false;
        options.snrs_db.push_back(*snr);
        value = comma == std::string_view::npos ? std::string_view{} : value.substr(comma + 1);
    }
    return true;
}

bool scalar(std::string_view key, std::string_view value, Options& options) {
    const auto parsed = number(value);
    if (!parsed) return false;
    if (key == "--sweep-s" && *parsed > 0.0)
        options.geometry.sweep_s = *parsed;
    else if (key == "--gap-s" && *parsed > 0.0)
        options.geometry.gap_s = *parsed;
    else if (key == "--cfo-hz" && std::abs(*parsed) <= sync::kMaxChirpCfoHz)
        options.cfo_hz = *parsed;
    else if (key == "--seeds" && *parsed >= 1.0)
        options.seeds = static_cast<std::uint64_t>(*parsed);
    else if (key == "--seed" && *parsed >= 0.0)
        options.first_seed = static_cast<std::uint64_t>(*parsed);
    else
        return false;
    return true;
}

std::optional<Options> parse(int argc, char** argv) {
    Options options;
    if (argc % 2 == 0) return std::nullopt;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string_view key = argv[i];
        const std::string_view value = argv[i + 1];
        const bool ok = key == "--fading"   ? fading(value, options)
                        : key == "--band"   ? band(value, options)
                        : key == "--snr-db" ? snrs(value, options)
                                            : scalar(key, value, options);
        if (!ok) return std::nullopt;
    }
    if (options.snrs_db.empty()) return std::nullopt;
    return options;
}

// A dual chirp kLead samples into the stream, through the path and the receiver, then quiet: 2 s,
// or as long as the detector needs to report a chirp at kLead (a 500 Hz chirp needs more, Codex on
// cut21).
std::vector<float> received(const Options& options, double snr_db, std::uint64_t seed,
                            SampleTime report_lag) {
    const sync::ChirpGeometry& geometry = options.geometry;
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead));
    for (const bool up : {true, false}) {
        for (const dsp::Complex& sample : sync::chirpSweep(geometry, up))
            analytic.push_back(kAmplitude * std::complex<double>(sample));
        analytic.resize(analytic.size() +
                        static_cast<std::size_t>(samplesFromSeconds(geometry.gap_s)));
    }
    const auto quiet = std::max(static_cast<SampleTime>(2.0 * kSampleRateHz),
                                kLead + report_lag + 1 - static_cast<SampleTime>(analytic.size()));
    analytic.resize(analytic.size() + static_cast<std::size_t>(quiet));
    const sim::Random random(seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, kAmplitude, kNoiseSigma);
    path_config.fading = options.fading;
    path_config.dial_offset_hz = options.cfo_hz;
    sim::Path path(path_config, random);
    std::vector<float> audio(analytic.size());
    path.process(analytic, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

struct Point {
    std::uint64_t found = 0;
    std::uint64_t false_pairs = 0;  // detections away from the chirp, or in the wrong order
    double start_sum = 0.0;
    double start_squares = 0.0;
    double cfo_squares = 0.0;
};

void trial(const Options& options, double snr_db, std::uint64_t seed, Point& point) {
    sync::ChirpDetector detector(options.geometry, 1.0);
    const std::vector<float> audio = received(options, snr_db, seed, detector.reportLag());
    std::vector<sync::ChirpDetection> detections;
    detector.push(audio, detections);
    const sync::ChirpDetection* best = nullptr;
    for (const sync::ChirpDetection& detection : detections) {
        const double error =
            static_cast<double>(detection.start - kLead) + detection.start_fraction;
        if (detection.order != sync::ChirpOrder::UpDown || std::abs(error) > sync::kChirpMargin) {
            ++point.false_pairs;
            continue;
        }
        if (!best || detection.strength > best->strength) best = &detection;
    }
    if (!best) return;
    const double error = static_cast<double>(best->start - kLead) + best->start_fraction;
    ++point.found;
    point.start_sum += error;
    point.start_squares += error * error;
    point.cfo_squares += (best->cfo_hz - options.cfo_hz) * (best->cfo_hz - options.cfo_hz);
}

Point measure(const Options& options, double snr_db) {
    Point point;
    for (std::uint64_t s = 0; s < options.seeds; ++s)
        trial(options, snr_db, options.first_seed + s, point);
    return point;
}

// The wideband chirp as sync.md measures it (AWGN, -14 dB: every seed found, under a sample of
// spread, the CFO at its bound), a quarter-length sweep found on every seed at 0 dB, and the
// 500 Hz chirp found once and timed within a sample at 20 dB, 0 Hz.
int selfTest() {
    Options wide;
    wide.cfo_hz = 12.0;
    wide.seeds = 20;
    const Point at_floor = measure(wide, -14.0);
    const double n = static_cast<double>(at_floor.found);
    const bool wide_ok = at_floor.found == wide.seeds && at_floor.false_pairs == 0 &&
                         at_floor.start_squares / n < 1.0 && at_floor.cfo_squares / n < 0.2 * 0.2;
    Options quarter = wide;
    quarter.geometry.sweep_s = 0.125;
    quarter.geometry.gap_s = 0.025;
    const Point strong = measure(quarter, 0.0);
    const bool quarter_ok = strong.found == quarter.seeds && strong.false_pairs == 0;
    Options narrow;
    narrow.geometry = sync::kNarrowChirp;
    narrow.cfo_hz = 0.0;
    narrow.seeds = 1;
    const Point clean = measure(narrow, 20.0);
    const bool narrow_ok = clean.found == 1 && clean.false_pairs == 0 && clean.start_squares < 1.0;
    std::printf("chirp_probe self-test: wide %s, quarter %s, 500 Hz %s\n",
                wide_ok ? "ok" : "FAILED", quarter_ok ? "ok" : "FAILED",
                narrow_ok ? "ok" : "FAILED");
    return wide_ok && quarter_ok && narrow_ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--self-test") return selfTest();
        const std::optional<Options> options = parse(argc, argv);
        if (!options) {
            std::fputs(
                "usage: chirp_probe --sweep-s S --gap-s G --band LOW:HIGH --fading "
                "awgn|good|moderate|poor --snr-db A[,B...] [--cfo-hz F] [--seeds N] "
                "[--seed FIRST]\n",
                stderr);
            return 2;
        }
        std::printf("snr_db,found,seeds,start_mean,start_spread,cfo_rms_hz,false_pairs\n");
        for (const double snr_db : options->snrs_db) {
            const Point point = measure(*options, snr_db);
            const double n = static_cast<double>(point.found);
            const double mean = n > 0 ? point.start_sum / n : 0.0;
            const double spread =
                n > 0 ? std::sqrt(std::max(0.0, point.start_squares / n - mean * mean)) : 0.0;
            const double cfo = n > 0 ? std::sqrt(point.cfo_squares / n) : 0.0;
            std::printf("%g,%llu,%llu,%.2f,%.2f,%.3f,%llu\n", snr_db,
                        static_cast<unsigned long long>(point.found),
                        static_cast<unsigned long long>(options->seeds), mean, spread, cfo,
                        static_cast<unsigned long long>(point.false_pairs));
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "chirp_probe: %s\n", error.what());
        return 1;
    }
}
