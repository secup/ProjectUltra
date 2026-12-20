// chirp_probe: how often ChirpDetector finds a dual chirp of a given geometry through a simulated
// path, and how well it locks (docs/design/sync.md, Short chirps). One line per SNR on stdout.
//
// chirp_probe --snr-db A[,B...] [--sweep-s S] [--gap-s G] [--band LOW:HIGH]
//             [--fading awgn|good|moderate|poor] [--cfo-hz F] [--seeds N] [--seed FIRST]
// chirp_probe --self-test
// The geometry defaults to the full wideband chirp's, the channel to AWGN. The tools' strict
// command line (sweep::parseOptions): each option once, every value whole, counts as integers;
// a malformed one exits 2 before any line.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "base/design_channel.hpp"
#include "base/units.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sweep_common/options.hpp"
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
    std::string channel = "awgn";
    std::vector<double> snrs_db;
    double cfo_hz = 7.3;
    std::uint64_t seeds = 200;
    std::uint64_t first_seed = 1;
};

std::optional<double> number(std::string_view text) {
    return sweep::parseNumber(std::string(text));
}

// One option's value into `options`; false for a value it refuses.
bool fading(const std::string& value, Options& options) {
    options.channel = value;
    options.fading = value == "good"       ? std::optional(kItuGood)
                     : value == "moderate" ? std::optional(kItuModerate)
                     : value == "poor"     ? std::optional(kItuPoor)
                                           : std::nullopt;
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

// The seeds as whole counts, never through a double: at least one, the last within uint64.
bool seeds(const std::string& key, const std::string& value, Options& options) {
    const std::optional<std::uint64_t> count = sweep::parseCount(value);
    if (!count) return false;
    (key == "seeds" ? options.seeds : options.first_seed) = *count;
    return true;
}

bool scalar(const std::string& key, const std::string& value, Options& options) {
    const auto parsed = number(value);
    if (!parsed) return false;
    if (key == "sweep-s" && *parsed > 0.0)
        options.geometry.sweep_s = *parsed;
    else if (key == "gap-s" && *parsed > 0.0)
        options.geometry.gap_s = *parsed;
    else if (key == "cfo-hz" && std::abs(*parsed) <= sync::kMaxChirpCfoHz)
        options.cfo_hz = *parsed;
    else
        return false;
    return true;
}

bool option(const std::string& key, const std::string& value, Options& options) {
    if (key == "fading") return fading(value, options);
    if (key == "band") return band(value, options);
    if (key == "seeds" || key == "seed") return seeds(key, value, options);
    if (key == "snr-db") {
        const std::optional<std::vector<double>> snrs = sweep::parseNumbers(value);
        if (snrs) options.snrs_db = *snrs;
        return snrs.has_value();
    }
    return scalar(key, value, options);
}

std::optional<Options> parse(std::span<const std::string> args) {
    const std::optional<sweep::Options> given = sweep::parseOptions(
        args, {"sweep-s", "gap-s", "band", "fading", "snr-db", "cfo-hz", "seeds", "seed"});
    if (!given || !given->contains("snr-db")) return std::nullopt;
    Options options;
    for (const auto& [key, value] : *given)
        if (!option(key, value, options)) return std::nullopt;
    const std::uint64_t last_room = std::numeric_limits<std::uint64_t>::max() - options.first_seed;
    if (options.seeds == 0 || options.seeds - 1 > last_room) return std::nullopt;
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
// Codex on cut22: the command line refuses what it cannot run as written.
bool commandLineOk() {
    const auto parsed = [](std::vector<std::string> args) {
        args.insert(args.begin(), {"--snr-db", "0"});
        return parse(args);
    };
    const auto first = [&](const char* seed) {
        const auto options = parsed({"--seed", seed});
        return options ? options->first_seed : 0;
    };
    const bool seeds_whole = first("9007199254740993") == 9007199254740993ULL &&
                             first("9007199254740992") == 9007199254740992ULL &&
                             parsed({"--seed", "18446744073709551615", "--seeds", "1"}) &&
                             !parsed({"--seed", "18446744073709551615", "--seeds", "2"}) &&
                             !parsed({"--seeds", "1.9"}) && !parsed({"--seeds", "0"});
    const auto channel = parsed({"--fading", "poor"});
    const bool channel_once = channel && channel->channel == "poor" &&
                              !parsed({"--fading", "poor", "--fading", "awgn"}) &&
                              !parsed({"--fading", "awgn", "--fading", "poor"}) &&
                              !parsed({"--fading", "poorer"});
    const std::vector<std::string> trailing{"--snr-db", "0,"};
    return seeds_whole && channel_once && !parse(trailing) && !parsed({"--snr-db", "3"});
}

int selfTest() {
    const bool command_ok = commandLineOk();
    Options wide;
    wide.cfo_hz = 12.0;
    wide.seeds = 20;
    const Point at_floor = measure(wide, -14.0);
    const double n = static_cast<double>(at_floor.found);
    const bool wide_ok = at_floor.found == wide.seeds && at_floor.false_pairs == 0 &&
                         at_floor.start_squares / n < 1.0 && at_floor.cfo_squares / n < 0.2 * 0.2;
    Options quarter = wide;
    quarter.geometry = sync::kWideShortChirp;
    const Point strong = measure(quarter, 0.0);
    const bool quarter_ok = strong.found == quarter.seeds && strong.false_pairs == 0;
    Options narrow;
    narrow.geometry = sync::kNarrowChirp;
    narrow.cfo_hz = 0.0;
    narrow.seeds = 1;
    const Point clean = measure(narrow, 20.0);
    const bool narrow_ok = clean.found == 1 && clean.false_pairs == 0 && clean.start_squares < 1.0;
    std::printf("chirp_probe self-test: command line %s, wide %s, quarter %s, 500 Hz %s\n",
                command_ok ? "ok" : "FAILED", wide_ok ? "ok" : "FAILED",
                quarter_ok ? "ok" : "FAILED", narrow_ok ? "ok" : "FAILED");
    return command_ok && wide_ok && quarter_ok && narrow_ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--self-test") return selfTest();
        const std::vector<std::string> args(argv + 1, argv + argc);
        const std::optional<Options> options = parse(args);
        if (!options) {
            std::fputs(
                "usage: chirp_probe --snr-db A[,B...] [--sweep-s S] [--gap-s G] "
                "[--band LOW:HIGH] [--fading awgn|good|moderate|poor] [--cfo-hz F] [--seeds N] "
                "[--seed FIRST]\n",
                stderr);
            return 2;
        }
        std::printf(
            "channel,first_seed,snr_db,found,seeds,start_mean,start_spread,cfo_rms_hz,"
            "false_pairs\n");
        for (const double snr_db : options->snrs_db) {
            const Point point = measure(*options, snr_db);
            const double n = static_cast<double>(point.found);
            const double mean = n > 0 ? point.start_sum / n : 0.0;
            const double spread =
                n > 0 ? std::sqrt(std::max(0.0, point.start_squares / n - mean * mean)) : 0.0;
            const double cfo = n > 0 ? std::sqrt(point.cfo_squares / n) : 0.0;
            std::printf("%s,%llu,%g,%llu,%llu,%.2f,%.2f,%.3f,%llu\n", options->channel.c_str(),
                        static_cast<unsigned long long>(options->first_seed), snr_db,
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
