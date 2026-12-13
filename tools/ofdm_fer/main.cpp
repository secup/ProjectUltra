// ofdm_fer: the OFDM data frame's frame error rate through the modem's own OFDM receiver
// (docs/design/tools.md), the M4 gate's measurement (SPEC, M4).
//
//   ofdm_fer --rung 4[,5,...] --snr-db S[,S...] [--fading awgn|good|moderate|poor]
//            [--geometry wide|narrow] [--prior design|channel] [--pilot-spacing 0]
//            [--noise truth|read|flat|residual] [--if-filter LOW,HIGH]
//            [--frames 200] [--seed 1] [--jobs 1] [--dial-hz 7.3] [--require-fer F]
//            [--outcomes FILE]
//
// One markdown row per rung and SNR: frames decoded, the FER and its 95 % Wilson interval, the
// mean turbo iterations, and v1's 50 %-FER point where v1 measured one (wideband, ITU Good, its
// in-band SNR + 0.35 dB). SNR is per-carrier Es/N0. Frame f of a point is seed + f, so a row is
// the same for any --jobs. --prior design: the estimate's prior is the design channel's (ITU Poor,
// as before a reading resolves); channel: the profile's own. --pilot-spacing 0 is the
// geometry's own (phy::pilotSpacing), 1 is refused. --noise: what the receiver's estimate and soft
// bits take as each carrier's noise: truth (the noise and the Doppler's ICI through the IF filter),
// read (the frame's LTS, phy::noisePerCarrier), flat (the LTS difference's mean over the band) or
// residual (the pilots' leave-one-out residuals, phy::residualNoise).
// --if-filter LOW,HIGH: the receiver's IF filter, -6 dB edges in Hz (sim::IfFilter::design).
// --dial-hz within +-100 (the chirp's acquisition).
// --require-fer F exits 3 when a row's FER is F or more. A malformed command line exits 2.

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "ofdm_fer/frame.hpp"
#include "ofdm_fer/measure.hpp"
#include "ofdm_fer/outcomes.hpp"

namespace ultra::ofdmfer {

namespace {

struct Plan {
    std::vector<std::uint8_t> rungs;
    std::vector<double> snrs;
    std::string fading = "good";
    bool narrow = false;
    bool channel_prior = false;
    NoiseSource noise = NoiseSource::Truth;
    std::optional<sim::IfFilter> if_filter;
    std::size_t pilot_spacing = 0;
    std::uint64_t frames = 200;
    std::uint64_t seed = 1;
    std::uint64_t jobs = 1;
    double dial_hz = 7.3;
    double require_fer = 2.0;
    std::string outcomes;  // a CSV file each frame's outcome is appended to; none if empty
};

std::optional<double> number(const std::string& text) {
    if (text.empty()) return std::nullopt;
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value))
        return std::nullopt;
    return value;
}

std::optional<std::vector<double>> numbers(const std::string& list) {
    std::vector<double> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t comma = list.find(',', at);
        const std::optional<double> value = number(list.substr(at, comma - at));
        if (!value) return std::nullopt;
        out.push_back(*value);
        if (comma == std::string::npos) return out;
        at = comma + 1;
    }
}

std::optional<std::uint64_t> whole(const std::string& text, std::uint64_t most) {
    const std::optional<double> value = number(text);
    if (!value || *value < 0.0 || *value > static_cast<double>(most) ||
        std::floor(*value) != *value)
        return std::nullopt;
    return static_cast<std::uint64_t>(*value);
}

std::optional<sim::FadingProfile> profileOf(const std::string& name) {
    if (name == "good") return sim::kItuGood;
    if (name == "moderate") return sim::kItuModerate;
    if (name == "poor") return sim::kItuPoor;
    return std::nullopt;
}

bool readRungs(const std::string& text, Plan& plan) {
    const std::optional<std::vector<double>> codes = numbers(text);
    if (!codes) return false;
    for (const double code : *codes) {
        if (std::floor(code) != code || code < 0.0 || code > 255.0) return false;
        const Rung* rung = rungOfCode({static_cast<std::uint8_t>(code)});
        if (rung == nullptr || rung->waveform != Waveform::Ofdm) return false;
        plan.rungs.push_back(static_cast<std::uint8_t>(code));
    }
    return !plan.rungs.empty();
}

// The numeric options: each whole and in range, or finite.
bool readNumber(const std::string& key, const std::string& value, Plan& plan) {
    const auto count = [&value](std::uint64_t least, std::uint64_t most, std::uint64_t& out) {
        const std::optional<std::uint64_t> parsed = whole(value, most);
        if (!parsed || *parsed < least) return false;
        out = *parsed;
        return true;
    };
    const auto real = [&value](double& out) {
        const std::optional<double> parsed = number(value);
        if (!parsed) return false;
        out = *parsed;
        return true;
    };
    if (key == "pilot-spacing") {
        // 0 is the geometry's own; 1 would make every cell a pilot.
        std::uint64_t d = 0;
        if (!count(0, 32, d) || d == 1) return false;
        plan.pilot_spacing = static_cast<std::size_t>(d);
        return true;
    }
    if (key == "frames") return count(1, 1000000, plan.frames);
    if (key == "seed") return count(0, 1ULL << 40U, plan.seed);
    if (key == "jobs") return count(1, 64, plan.jobs);
    if (key == "dial-hz") {
        // The tool limits the sweep to the specified acquisition range, +-100 Hz (SPEC: the
        // chirp's CFO, and the truth tests' CFO range); the path's and the front end's phases stay
        // exact over any run. (At -1000 Hz the wideband band's low carriers pass 0 Hz: in the
        // tool's wideband fixture no frame decodes there.)
        return real(plan.dial_hz) && std::abs(plan.dial_hz) <= 100.0;
    }
    if (key == "require-fer") return real(plan.require_fer);
    return false;
}

bool readOption(const std::string& key, const std::string& value, Plan& plan) {
    if (key == "rung") return readRungs(value, plan);
    if (key == "snr-db") {
        // Within [-60, 120] dB the noise and the signal stay far from underflow and overflow.
        const auto list = numbers(value);
        plan.snrs = list.value_or(std::vector<double>{});
        return list.has_value() && std::all_of(plan.snrs.begin(), plan.snrs.end(), [](double snr) {
                   return snr >= -60.0 && snr <= 120.0;
               });
    }
    if (key == "fading") {
        plan.fading = value;
        return value == "awgn" || profileOf(value).has_value();
    }
    if (key == "geometry") {
        plan.narrow = value == "narrow";
        return value == "wide" || value == "narrow";
    }
    if (key == "noise") {
        for (const NoiseSource source :
             {NoiseSource::Truth, NoiseSource::Read, NoiseSource::Flat, NoiseSource::Residual}) {
            if (value == noiseName(source)) {
                plan.noise = source;
                return true;
            }
        }
        return false;
    }
    if (key == "if-filter") {
        // Designed once, before any worker starts: a filter that cannot keep its promise is
        // refused here.
        const std::optional<std::vector<double>> edges = numbers(value);
        if (!edges || edges->size() != 2) return false;
        plan.if_filter = sim::IfFilter::design({.low_hz = (*edges)[0], .high_hz = (*edges)[1]});
        return plan.if_filter.has_value();
    }
    if (key == "prior") {
        plan.channel_prior = value == "channel";
        return value == "design" || value == "channel";
    }
    if (key == "outcomes") {
        plan.outcomes = value;
        return !value.empty();
    }
    return readNumber(key, value, plan);
}

phy::OfdmGeometry geometryOf(const Plan& plan) {
    return plan.narrow ? phy::kNarrowOfdm : phy::kWideOfdm;
}

std::size_t spacingOf(const Plan& plan, const Rung& rung) {
    return plan.pilot_spacing == 0 ? phy::pilotSpacing(geometryOf(plan), rung) : plan.pilot_spacing;
}

std::optional<Plan> planOf(int argc, char** argv) {
    Plan plan;
    std::set<std::string> seen;
    if (argc % 2 == 0) return std::nullopt;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string flag = argv[i];
        if (flag.rfind("--", 0) != 0 || !seen.insert(flag).second) return std::nullopt;
        if (!readOption(flag.substr(2), argv[i + 1], plan)) return std::nullopt;
    }
    if (plan.rungs.empty() || plan.snrs.empty()) return std::nullopt;
    // Every frame the plan asks for can be built, before any worker starts.
    for (const std::uint8_t code : plan.rungs) {
        const Rung& rung = *rungOfCode({code});
        if (!phy::isValid({.geometry = geometryOf(plan),
                           .modulation = rung.modulation,
                           .pilot_spacing = spacingOf(plan, rung),
                           .air_bits = airBitsOf(rung)}))
            return std::nullopt;
    }
    return plan;
}

// v1's measured 50 %-FER points, wideband ITU Good, in its in-band SNR (latent_rate_controller.hpp:
// QPSK and 8PSK on its LDPC frames; 16QAM and up on its turbo frames, the lower of its two sweeps
// where they disagree: 16QAM R2/3 12.1 against 14.3); NaN where it has none.
double v1HalfFerInBand(std::uint8_t code) {
    // Rung codes 4-13, in order.
    constexpr std::array<double, 10> kPoints{4.9,  7.3,  10.3, 12.3, 14.7,
                                             12.1, 16.0, 18.8, 18.8, 20.0};
    return code >= 4 && code <= 13 ? kPoints[code - 4U] : std::nan("");
}

const char* modulationName(Modulation modulation) {
    switch (modulation) {
        case Modulation::Qpsk:
            return "QPSK";
        case Modulation::Psk8:
            return "8PSK";
        case Modulation::Qam16:
            return "16QAM";
        case Modulation::Qam32:
            return "32QAM";
        case Modulation::Qam64:
            return "64QAM";
        default:
            return "?";
    }
}

// v1's 50 %-FER point as per-carrier Es/N0 (its in-band SNR + 10 log(3000 / 2765.6)), or "-".
std::string v1Column(std::uint8_t code, bool narrow) {
    const double v1 = v1HalfFerInBand(code);
    if (std::isnan(v1) || narrow) return "-";
    std::array<char, 16> text{};
    std::snprintf(text.data(), text.size(), "%.2f", v1 + 0.35);
    return text.data();
}

phy::ChannelPrior priorOf(const Plan& plan) {
    if (!plan.channel_prior) return phy::kDesignChannel;
    const std::optional<sim::FadingProfile> profile = profileOf(plan.fading);
    if (!profile) return {.doppler_hz = 0.1, .delay_rms_s = 0.00025};
    return {.doppler_hz = profile->spread_hz, .delay_rms_s = profile->delay_s / 2.0};
}

// --outcomes: every frame's outcome appended as a CSV line, so arms run on the same seeds can be
// compared frame by frame (paired) and resampled; a header starts a new file.
// --noise residual: the frames the residuals read of those measured, the frames with a carrier
// they did not cover, and the reading's mean rise over the LTS reading; "-" for another noise.
std::string residualColumn(const Plan& plan, const Point& point) {
    if (plan.noise != NoiseSource::Residual) return "-";
    std::array<char, 96> text{};
    const double rise =
        point.residual_read == 0 ? 0.0 : point.rise_db / static_cast<double>(point.residual_read);
    std::snprintf(text.data(), text.size(), "read %llu/%llu, partial %llu, %+.2f dB",
                  static_cast<unsigned long long>(point.residual_read),
                  static_cast<unsigned long long>(plan.frames),
                  static_cast<unsigned long long>(point.partial), rise);
    return text.data();
}

void printHeader() {
    std::printf(
        "| rung | geometry | channel | IF filter | noise | prior | d | Es/N0 dB | decoded | FER | "
        "FER 95 %% | iterations | v1 50 %% point | dial Hz | first seed | residuals |\n| --- | --- "
        "| --- | --- | --- | --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: | "
        "--- |\n");
}

FrameSetup setupOf(const Plan& plan, const Rung& rung, double snr) {
    return {.geometry = geometryOf(plan),
            .rung = rung,
            .pilot_spacing = spacingOf(plan, rung),
            .fading = profileOf(plan.fading),
            .snr_db = snr,
            .prior = priorOf(plan),
            .dial_hz = plan.dial_hz,
            .if_filter = plan.if_filter,
            .noise = plan.noise};
}

// Every input as given, so a row can be run again.
struct Labels {
    std::string filter;
    std::string dial;
};

Labels labelsOf(const Plan& plan) {
    return {.filter = plan.if_filter ? exact(plan.if_filter->config().low_hz) + "-" +
                                           exact(plan.if_filter->config().high_hz) + " Hz"
                                     : "none",
            .dial = exact(plan.dial_hz)};
}

// One point's row; its FER.
double printRow(const Plan& plan, const FrameSetup& setup, const Point& point,
                const Labels& labels) {
    const Rung& rung = setup.rung;
    const std::uint64_t failures = plan.frames - point.decoded;
    const double fer = static_cast<double>(failures) / static_cast<double>(plan.frames);
    const auto [low, high] = wilson(failures, plan.frames);
    std::printf(
        "| %u %s R%u/%u | %s | %s | %s | %s | %s | %zu | %s | %llu/%llu | %.3f | "
        "%.3f-%.3f | %.1f | %s | %s | %llu | %s |\n",
        rung.code.value, modulationName(rung.modulation), rung.rate.numerator,
        rung.rate.denominator, plan.narrow ? "500 Hz" : "wide", plan.fading.c_str(),
        labels.filter.c_str(), noiseName(plan.noise), plan.channel_prior ? "channel" : "design",
        setup.pilot_spacing, exact(setup.snr_db).c_str(),
        static_cast<unsigned long long>(point.decoded),
        static_cast<unsigned long long>(plan.frames), fer, low, high,
        static_cast<double>(point.iterations) / static_cast<double>(plan.frames),
        v1Column(rung.code.value, plan.narrow).c_str(), labels.dial.c_str(),
        static_cast<unsigned long long>(plan.seed), residualColumn(plan, point).c_str());
    std::fflush(stdout);
    return fer;
}

int run(const Plan& plan) {
    printHeader();
    const Labels labels = labelsOf(plan);
    Outcomes outcomes(plan.outcomes);
    if (!outcomes.ok()) {
        std::fprintf(stderr, "ofdm_fer: cannot append to %s (or it holds another header)\n",
                     plan.outcomes.c_str());
        return 4;
    }
    bool failed = false;
    for (const std::uint8_t code : plan.rungs) {
        const Rung& rung = *rungOfCode({code});
        for (const double snr : plan.snrs) {
            const FrameSetup setup = setupOf(plan, rung, snr);
            const Point point = measure(setup, plan.frames, plan.seed, plan.jobs);
            failed = printRow(plan, setup, point, labels) >= plan.require_fer || failed;
            const std::string snr_text = exact(snr);
            outcomes.write({.rung = code,
                            .geometry = plan.narrow ? "narrow" : "wide",
                            .channel = plan.fading,
                            .if_filter = labels.filter,
                            .dial_hz = labels.dial,
                            .pilot_spacing = setup.pilot_spacing,
                            .prior = plan.channel_prior ? "channel" : "design",
                            .noise = noiseName(plan.noise),
                            .snr_db = snr_text},
                           point.frames, plan.seed);
            if (!outcomes.ok()) {
                std::fprintf(stderr, "ofdm_fer: writing to %s failed\n", plan.outcomes.c_str());
                return 4;
            }
        }
    }
    outcomes.close();
    if (!outcomes.ok()) {
        std::fprintf(stderr, "ofdm_fer: closing %s failed\n", plan.outcomes.c_str());
        return 4;
    }
    return failed ? 3 : 0;
}

}  // namespace

}  // namespace ultra::ofdmfer

int main(int argc, char** argv) {
    try {
        const std::optional<ultra::ofdmfer::Plan> plan = ultra::ofdmfer::planOf(argc, argv);
        if (!plan) {
            std::fprintf(stderr,
                         "usage: ofdm_fer --rung 4[,5,...] --snr-db S[,S...] (see the source)\n");
            return 2;
        }
        return ultra::ofdmfer::run(*plan);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "ofdm_fer: %s\n", error.what());
        return 1;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("ofdm_fer: an unknown exception\n", stderr);
        return 1;
    }
}
