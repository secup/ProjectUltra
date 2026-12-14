// ofdm_peak_probe: what tx's OFDM peak control does to a frame before any channel
// (docs/design/tools.md, ofdm_peak_probe). One markdown row per geometry, modulation and data-gain
// mode: the envelope's PAPR, the data power it buys at the PEP, whether the LTS or the data sets
// the peak, the data cells' coherent gain per carrier and per payload, and the EVM.
//
//   ofdm_peak_probe [--trials 50] [--clip 1.6] [--iterations 4] [--pilot-spacing 0] [--seed 1]
//                   [--transition-hz 100] [--geometry both|wide|narrow]
//
// --pilot-spacing 0 is phy's rule per geometry (phy::pilotSpacing: 8 wideband, 6 at 500 Hz), the
// frame the receiver reads; another value is a labelled experiment. Each row gives its spacing.
// A transition the band filter's designer refuses for a geometry asked for (a skirt reaching
// 0 Hz: wideband over ~117 Hz) exits 2 before any row.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "ofdm_peak_probe/measure.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::peakprobe {

namespace {

struct Options {
    std::size_t trials = 50;
    double clip = 1.6;
    int iterations = 4;
    std::size_t pilot_spacing = 0;  // phy's rule
    std::uint64_t seed = 1;
    double transition_hz = 100.0;
    bool wide = true;
    bool narrow = true;
};

std::optional<double> numberOf(const std::string& text) {
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (text.empty() || end != text.c_str() + text.size()) return std::nullopt;
    return value;
}

bool setOption(Options& options, const std::string& name, double value) {
    if (name == "--trials" && value >= 1 && value <= 10000)
        options.trials = static_cast<std::size_t>(value);
    else if (name == "--clip" && value >= tx::kMinClipRatio && value <= tx::kMaxClipRatio)
        options.clip = value;
    else if (name == "--iterations" && value >= 0 && value <= tx::kMaxPeakPasses)
        options.iterations = static_cast<int>(value);
    else if (name == "--pilot-spacing" && (value == 0 || (value >= 2 && value <= 32)))
        options.pilot_spacing = static_cast<std::size_t>(value);
    else if (name == "--transition-hz" && value >= 20.0 && value <= 400.0)
        options.transition_hz = value;
    else if (name == "--seed" && value >= 0 && value <= 1e15)
        options.seed = static_cast<std::uint64_t>(value);
    else
        return false;
    return true;
}

std::optional<Options> parse(const std::vector<std::string>& args) {
    Options options;
    for (std::size_t i = 0; i < args.size(); i += 2) {
        if (i + 1 >= args.size()) return std::nullopt;
        if (args[i] == "--geometry") {
            const std::string& g = args[i + 1];
            if (g != "both" && g != "wide" && g != "narrow") return std::nullopt;
            options.wide = g != "narrow";
            options.narrow = g != "wide";
            continue;
        }
        const std::optional<double> value = numberOf(args[i + 1]);
        if (!value) return std::nullopt;
        if (args[i] != "--clip" && args[i] != "--transition-hz" && *value != std::floor(*value))
            return std::nullopt;  // counts
        if (!setOption(options, args[i], *value)) return std::nullopt;
    }
    return options;
}

const char* nameOf(Modulation modulation) {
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

void printRow(const char* geometry, std::size_t spacing, Modulation modulation, bool controlled,
              const Result& r) {
    std::printf("| %s | %zu | %s | %s | %.2f | %.2f / %.2f | %.1f | %.1f | %.2f | %.1f | %.3f ",
                geometry, spacing, nameOf(modulation), controlled ? "clip+1/a" : "none",
                r.data_below_pep_db, r.papr_db, r.papr_band_db, r.out_of_band_db, r.adjacent_db,
                r.chirp_below_pep_db, r.lts_pair_db, r.lts_vs_filter_db);
    std::printf("| %+.2f / %+.2f | %+.2f / %+.2f | %.3f | %.1f | %.1f | %zu / %zu |\n",
                r.gain_min_db, r.gain_max_db, r.gain_edge_db, r.gain_centre_db,
                r.gain_payload_std_db, r.evm_db, r.known_db, r.samples, r.tail);
}

struct GeometryRun {
    const char* name;
    phy::OfdmGeometry geometry;
    std::vector<float> taps;
};

// The pilot spacing of a modulation's frame: the override, else phy's for the modulation's first
// OFDM rung (phy::pilotSpacing, the frame the receiver reads).
std::size_t spacingOf(const Options& options, const phy::OfdmGeometry& geometry,
                      Modulation modulation) {
    if (options.pilot_spacing != 0) return options.pilot_spacing;
    for (const Rung& rung : kRungs)
        if (rung.waveform == Waveform::Ofdm && rung.modulation == modulation)
            return phy::pilotSpacing(geometry, rung);
    return 0;  // not an OFDM modulation: never asked for
}

// Every geometry asked for and its filter; nothing if the designer refuses one (no row
// is printed then).
std::optional<std::vector<GeometryRun>> geometriesOf(const Options& options) {
    std::vector<GeometryRun> runs;
    const std::pair<const char*, phy::OfdmGeometry> all[] = {{"wide", phy::kWideOfdm},
                                                             {"500 Hz", phy::kNarrowOfdm}};
    for (const auto& [name, geometry] : all) {
        if (!(geometry == phy::kWideOfdm ? options.wide : options.narrow)) continue;
        auto taps = tx::bandFilterTaps(
            tx::ofdmBand(geometry, sync::ofdmChirp(geometry), options.transition_hz));
        if (!taps) {
            std::fprintf(stderr,
                         "ofdm_peak_probe: no band filter for %s at a %.0f Hz transition (its "
                         "lower skirt reaches 0 Hz)\n",
                         name, options.transition_hz);
            return std::nullopt;
        }
        runs.push_back({name, geometry, std::move(*taps)});
    }
    return runs;
}

int run(const Options& options) {
    const auto geometries = geometriesOf(options);
    if (!geometries) return 2;
    std::printf(
        "clip %.2f x RMS, %d passes, pilot spacing %s, %zu trials, seed %llu, transition "
        "%.0f Hz\n\n",
        options.clip, options.iterations,
        options.pilot_spacing == 0 ? "phy's (8 wide, 6 at 500 Hz)" : "overridden", options.trials,
        static_cast<unsigned long long>(options.seed), options.transition_hz);
    std::printf(
        "| geometry | pilot spacing | modulation | control | data below PEP dB | frame PAPR whole "
        "/ "
        "in band dB | out of band dB | adjacent dBc | chirp below PEP dB (worst) | LTS pair "
        "difference dB | LTS vs filter dB | a_k min / max dB | a_k edge / centre dB | a payload "
        "std "
        "dB | EVM dB | known cells dB | samples / tail |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    const Modulation modulations[] = {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                      Modulation::Qam32, Modulation::Qam64};
    for (const GeometryRun& g : *geometries) {
        for (const Modulation modulation : modulations) {
            const std::size_t spacing = spacingOf(options, g.geometry, modulation);
            for (const bool controlled : {false, true}) {
                const Result r =
                    measure({.geometry = g.geometry,
                             .modulation = modulation,
                             .pilot_spacing = spacing,
                             .control = {.clip_ratio = options.clip,
                                         .iterations = controlled ? options.iterations : 0,
                                         .unit_data_gain = controlled},
                             .trials = options.trials,
                             .seed = options.seed,
                             .transition_hz = options.transition_hz,
                             .taps = g.taps});
                printRow(g.name, spacing, modulation, controlled, r);
            }
        }
    }
    return 0;
}

}  // namespace

}  // namespace ultra::peakprobe

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        if (args.size() == 1 && args[0] == "--self-test") return ultra::peakprobe::selfTest();
        const auto options = ultra::peakprobe::parse(args);
        if (!options) {
            std::fputs(
                "usage: ofdm_peak_probe [--trials N] [--clip R] [--iterations I] "
                "[--pilot-spacing D (0: phy's)] [--seed S] [--transition-hz T] "
                "[--geometry both|wide|narrow] | --self-test\n",
                stderr);
            return 2;
        }
        return ultra::peakprobe::run(*options);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "ofdm_peak_probe: %s\n", error.what());
        return 2;
    } catch (...) {
        std::fputs("ofdm_peak_probe: an unknown exception\n", stderr);
        return 2;
    }
}
