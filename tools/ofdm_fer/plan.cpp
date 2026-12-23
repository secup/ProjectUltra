#include "ofdm_fer/plan.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <set>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/options.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::ofdmfer {

const char* estimateName(EstimateSource source) {
    switch (source) {
        case EstimateSource::Read:
            return "read";
        case EstimateSource::Truth:
            return "truth";
        case EstimateSource::Oracle:
            return "oracle";
        case EstimateSource::Redecode:
            return "redecode";
        case EstimateSource::Resoft:
            return "resoft";
    }
    return "?";
}

std::string outcomeTag(EstimateSource source) {
    if (source == EstimateSource::Read) return "";
    return std::string("/est-") + (source == EstimateSource::Truth ? "path" : estimateName(source));
}

const char* noiseName(NoiseSource source) {
    switch (source) {
        case NoiseSource::Truth:
            return "truth";
        case NoiseSource::Full:
            return "full";
        case NoiseSource::Read:
            return "read";
        case NoiseSource::Flat:
            return "flat";
        case NoiseSource::Residual:
            return "residual";
    }
    return "?";
}

std::optional<sim::FadingProfile> profileOf(const std::string& name) {
    if (name == "good") return sim::kItuGood;
    if (name == "moderate") return sim::kItuModerate;
    if (name == "poor") return sim::kItuPoor;
    return std::nullopt;
}

namespace {

std::optional<std::uint64_t> whole(const std::string& text, std::uint64_t most) {
    const std::optional<double> value = sweep::parseNumber(text);
    if (!value || *value < 0.0 || *value > static_cast<double>(most) ||
        std::floor(*value) != *value)
        return std::nullopt;
    return static_cast<std::uint64_t>(*value);
}

bool readRungs(const std::string& text, Plan& plan) {
    const std::optional<std::vector<double>> codes = sweep::parseNumbers(text);
    if (!codes) return false;
    for (const double code : *codes) {
        if (std::floor(code) != code || code < 0.0 || code > 255.0) return false;
        if (!isOfdm(RungCode{static_cast<std::uint8_t>(code)})) return false;
        plan.rungs.push_back(static_cast<std::uint8_t>(code));
    }
    return !plan.rungs.empty();
}

bool readPilotSpacing(const std::string& value, Plan& plan) {
    // 0 selects the geometry's own spacing. 1 would make every cell a pilot.
    const auto spacing = whole(value, 32);
    if (!spacing || *spacing == 1) return false;
    plan.pilot_spacing = static_cast<std::size_t>(*spacing);
    return true;
}

bool readFrameCells(const std::string& value, Plan& plan) {
    // Multiples of 8 cells give whole bytes at every modulation. The production count
    // shares the default's pairing key. Only shorter frames need a separate label.
    const auto cells = whole(value, kProductionCells);
    if (!cells || *cells < 8 || *cells % 8 != 0) return false;
    if (*cells != kProductionCells) plan.frame_cells = static_cast<std::size_t>(*cells);
    return true;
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
        const std::optional<double> parsed = sweep::parseNumber(value);
        if (!parsed) return false;
        out = *parsed;
        return true;
    };
    if (key == "pilot-spacing") return readPilotSpacing(value, plan);
    if (key == "frame-cells") return readFrameCells(value, plan);
    if (key == "frames") return count(1, 1000000, plan.frames);
    if (key == "clock-ppm") return real(plan.clock_ppm) && std::abs(plan.clock_ppm) <= 200.0;
    if (key == "rx-gain-db") return real(plan.rx_gain_db) && std::abs(plan.rx_gain_db) <= 60.0;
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
    if (key == "extrinsic-scale") {
        double scale = 0.0;
        if (!real(scale) || scale <= 0.0 || scale > 4.0) return false;
        plan.extrinsic_scale = scale;  // a given 1 too: only resoft may be given a scale
        return true;
    }
    if (key == "advance" || key == "lock-error") {
        double value_read = 0.0;
        if (!real(value_read)) return false;
        (key == "advance" ? plan.advance : plan.lock_error) = value_read;
        return true;  // the range is the geometry's CP (planOf)
    }
    return false;
}

// --tx-clip C: a clip ratio peak control supports (tx::isValid's range).
bool readClip(const std::string& value, Plan& plan) {
    if (value == "station") {
        plan.tx_station = true;
        return true;
    }
    const std::optional<double> clip = sweep::parseNumber(value);
    if (!clip || !(*clip >= tx::kMinClipRatio && *clip <= tx::kMaxClipRatio)) return false;
    plan.tx_clip = clip;
    return true;
}

// With --tx-clip, the in-band filter both arms go through; false when the band is refused.
bool readyTx(Plan& plan) {
    if (!plan.tx_clip) return true;
    const phy::OfdmGeometry geometry = geometryOf(plan);
    const auto taps = tx::bandFilterTaps(tx::ofdmBand(geometry, sync::ofdmChirp(geometry)));
    if (!taps) return false;
    plan.tx_taps = *taps;
    return true;
}

bool readPrefix(const std::string& value, Plan& plan) {
    const auto samples = whole(value, phy::kWideOfdm.fft_size);
    if (!samples || *samples < phy::kDesignDelaySamples) return false;
    plan.cp = static_cast<std::size_t>(*samples);
    return true;
}

bool readNoise(const std::string& value, Plan& plan) {
    for (const NoiseSource source : {NoiseSource::Truth, NoiseSource::Full, NoiseSource::Read,
                                     NoiseSource::Flat, NoiseSource::Residual}) {
        if (value != noiseName(source)) continue;
        plan.noise = source;
        return true;
    }
    return false;
}

bool readEstimate(const std::string& value, Plan& plan) {
    for (const EstimateSource source :
         {EstimateSource::Read, EstimateSource::Truth, EstimateSource::Oracle,
          EstimateSource::Redecode, EstimateSource::Resoft}) {
        if (value != estimateName(source)) continue;
        plan.estimate = source;
        return true;
    }
    return false;
}

bool readPrior(const std::string& value, Plan& plan) {
    for (const char* name : {"chosen", "design", "channel"}) {
        if (value != name) continue;
        plan.prior = name;
        return true;
    }
    return false;
}

bool readOption(const std::string& key, const std::string& value, Plan& plan) {
    if (key == "cp") return readPrefix(value, plan);
    if (key == "observations") {
        // A tool-only comparison of phy's CPU budget (kEstimateObservations).
        const auto count = whole(value, 256);
        if (!count || *count < 8) return false;
        plan.observations = static_cast<std::size_t>(*count);
        return true;
    }
    if (key == "tx-clip") return readClip(value, plan);
    if (key == "rung") return readRungs(value, plan);
    if (key == "snr-db") {
        // Within [-60, 120] dB the noise and the signal stay far from underflow and overflow.
        const auto list = sweep::parseNumbers(value);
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
    if (key == "noise") return readNoise(value, plan);
    if (key == "estimate") return readEstimate(value, plan);
    if (key == "prior") return readPrior(value, plan);
    if (key == "if-filter") {
        // Designed once, before any worker starts: a filter that cannot keep its promise is
        // refused here.
        plan.if_filter = sweep::parseIfFilter(value);
        return plan.if_filter.has_value();
    }
    if (key == "outcomes") {
        plan.outcomes = value;
        return !value.empty();
    }
    if (key == "reliability") {
        plan.reliability = value;
        return !value.empty();
    }
    return readNumber(key, value, plan);
}

// The transmitter's gain and distortion are learned from each carrier's data cells (genie.hpp).
bool dataOnEveryCarrier(const phy::OfdmShape& shape) {
    const phy::OfdmTables tables = phy::ofdmTables(shape);
    std::vector<bool> carries(shape.geometry.carriers, false);
    for (std::size_t i = 0; i < tables.roles.size(); ++i)
        if (tables.roles[i] >= 0) carries[i % carries.size()] = true;
    return std::ranges::all_of(carries, std::identity());
}

}  // namespace

phy::OfdmGeometry geometryOf(const Plan& plan) {
    phy::OfdmGeometry geometry = plan.narrow ? phy::kNarrowOfdm : phy::kWideOfdm;
    if (plan.cp) geometry.cp_samples = *plan.cp;
    return geometry;
}

std::size_t spacingOf(const Plan& plan) {
    return plan.pilot_spacing == 0 ? phy::pilotSpacing(geometryOf(plan)) : plan.pilot_spacing;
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
    if (plan.cp && plan.narrow) return std::nullopt;
    if (plan.cp == phy::kWideOfdm.cp_samples) plan.cp.reset();
    const auto cp = static_cast<double>(geometryOf(plan).cp_samples);
    if (plan.advance && (*plan.advance < 0.0 || *plan.advance > cp)) return std::nullopt;
    if (plan.lock_error && std::abs(*plan.lock_error) > cp) return std::nullopt;
    // The true channel is taken at one phase a carrier: the grid must run at the sender's clock.
    if (takesPath(plan.estimate, plan.noise) && plan.clock_ppm != 0.0) return std::nullopt;
    if (!readyTx(plan)) return std::nullopt;
    if ((plan.extrinsic_scale || !plan.reliability.empty()) &&
        plan.estimate != EstimateSource::Resoft)
        return std::nullopt;
    // Every frame the plan asks for can be built, before any worker starts or a row is written:
    // phy's shape and the codec's (a short frame can leave a rung too few information bits for
    // its tail, fec::isValid).
    const std::size_t cells = plan.frame_cells.value_or(kProductionCells);
    for (const std::uint8_t code : plan.rungs) {
        const Rung& rung = *rungOfCode({code});
        const phy::OfdmShape shape{.geometry = geometryOf(plan),
                                   .modulation = rung.modulation,
                                   .pilot_spacing = spacingOf(plan),
                                   .air_bits = rx::ofdmDataCode(rung, cells).air_bits};
        if (!phy::canModulate(shape) ||
            (takesPath(plan.estimate, plan.noise) && !dataOnEveryCarrier(shape)) ||
            !fec::isValid({.info_bits = rx::ofdmDataCode(rung, cells).info_bits,
                           .air_bits = rx::ofdmDataCode(rung, cells).air_bits}))
            return std::nullopt;
    }
    return plan;
}

}  // namespace ultra::ofdmfer
