// ofdm_fer: the OFDM data frame's frame error rate through the modem's own OFDM receiver
// (docs/design/tools.md), the M4 gate's measurement (SPEC, M4).
//
//   ofdm_fer --rung 4[,5,...] --snr-db S[,S...] [--fading awgn|good|moderate|poor]
//            [--geometry wide|narrow] [--prior chosen|design|channel] [--pilot-spacing 0]
//            [--noise truth|read|flat|residual] [--estimate read|truth|oracle|redecode|resoft]
//            [--if-filter LOW,HIGH[,SKIRT[,TILT]]]
//            [--frames 200] [--seed 1] [--jobs 1] [--dial-hz 7.3] [--require-fer F]
//            [--outcomes FILE] [--advance A] [--lock-error E] [--tx-clip C|station]
//            [--frame-cells N]
//            [--cp N] [--clock-ppm P] [--observations N] [--extrinsic-scale A]
//            [--reliability FILE] [--rx-gain-db G]
//
// --cp N varies the wideband prefix for a measurement only (96..1024 samples).
// --clock-ppm P sets the receiver clock relative to the transmitter (within +-200 ppm).
// The grid keeps nominal timing from the centre of the two chirp sweeps.
//
// One markdown row per rung and SNR: frames decoded, the FER and its 95 % Wilson interval, the
// mean turbo iterations, and v1's 50 %-FER point where v1 measured one (wideband, ITU Good, its
// in-band SNR + 0.35 dB). SNR is per-carrier Es/N0. Frame f of a point is seed + f, so a row is
// the same for any --jobs. --prior chosen (the default, the receiver's): each frame's own,
// phy::choosePrior; design: the design channel's (ITU Poor);
// channel: the profile's own. --pilot-spacing 0 is the
// geometry's own (phy::pilotSpacing), 1 is refused. --noise: what the receiver's estimate and soft
// bits take as each carrier's noise: truth (the noise and the Doppler's ICI through the IF filter),
// read (the frame's LTS, phy::noisePerCarrier), flat (the LTS difference's mean over the band) or
// residual (the pilots' leave-one-out residuals, phy::residualNoise).
// --estimate truth: the decoder is handed the channel itself (genie.hpp), from the path's taps
// and the filters: the ceiling of every channel estimate. read (the default): the receiver's own
// estimate. oracle: the receiver's with every data cell known (the bound of any data-aided
// estimate); redecode: a failed frame read again with its own decode's hard decisions as known data
// cells; resoft: its bits' extrinsic information as soft symbols (EstimateSource).
// --observations N (8..256): each cell's estimate's budget in place of phy's 32, a CPU comparison.
// --extrinsic-scale A (0 < A <= 4, resoft only): the extrinsic LLRs scaled by A before they make
// the soft symbols (a max-log decoder's overconfidence), and one line after the row: the scaled
// extrinsic's reliability on the failed first reads by |L| bin, each bin's bits, the error rate
// their |L| predicts and the rate measured against the bits sent (printed for every resoft row).
// --reliability FILE (resoft only): the same per frame, appended as CSV (kReliabilityHeader).
// --if-filter LOW,HIGH[,SKIRT[,TILT]]: the receiver's IF filter, -6 dB edges in Hz, its skirt in Hz
// (default 100) and its tilt in dB (default 0) (sweep::parseIfFilter, sim::IfFilter::design).
// --dial-hz within +-100 (the chirp's acquisition).
// --advance A: the FFT window opens A samples (0 to the CP) before each symbol's body; by default
// phy::defaultOfdmAdvance, 24 samples wideband and 48 at
// 500 Hz. --lock-error E: the receiver's grid placed E samples late (negative: early) against the
// truth, |E| up to the CP: the timing margin the advance buys (docs/design/tools.md, ofdm_fer).
// Either given, the geometry column says so.
// --require-fer F exits 3 when a row's FER is F or more. A malformed command line exits 2.
// --tx-clip C (tx::kMinClipRatio..kMaxClipRatio, 0.5..10): every point runs twice on the same
// seeds, bits and noise, the frame as the transmitter renders it (tx::ofdmFrameOnAir: through the
// OFDM band's in-band filter, its envelope's peak the PEP): "plain" without peak control, "clipC"
// clipped at C x the envelope RMS (kTxPasses passes, the data scaled by 1/a). The SNR is then the
// channel SNR, PEP over the noise in 3 kHz (docs/design/sim.md), so the arms compare at equal PEP;
// each row gives the per-carrier Es/N0 its data cells delivered coherently and their coherent power
// over their distortion (data SDR: the clip's noise, which rx's LTS and pilot readings do not see).
// The two SNR scales never pair (paired_outcomes.py refuses phy against a rendered TX).
// --tx-clip station: one arm, "station", each rung rendered as the station sends it
// (tx::ofdmAirSettings: the rung's held clip and limit, the geometry's band), on the channel SNR
// scale: the frames rate's carrier curves and shifts are fitted on (rate.md, The crossing).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "base/rung.hpp"
#include "ofdm_fer/frame.hpp"
#include "ofdm_fer/measure.hpp"
#include "ofdm_fer/outcomes.hpp"
#include "ofdm_fer/plan.hpp"
#include "ofdm_fer/recording.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/statistics.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::ofdmfer {

namespace {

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
    if (std::string_view(plan.prior) != "channel") return phy::kDesignChannel;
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

void printHeader(const Plan& plan) {
    std::printf(
        "| rung | geometry | channel | IF filter | noise | prior | d | %s | decoded | FER | "
        "FER 95 %% | iterations | v1 50 %% point | dial Hz | first seed | residuals | TX | "
        "delivered coherent Es/N0 dB | data SDR dB |\n| --- | --- | --- | --- | --- | --- | ---: | "
        "---: | ---: | ---: | "
        "--- | ---: | ---: | ---: | ---: | --- | --- | ---: | ---: |\n",
        plan.tx_clip || plan.tx_station ? "channel SNR dB" : "Es/N0 dB");
}

// The clip's passes over each data symbol (tools/ofdm_peak_probe's).
constexpr int kTxPasses = 4;

std::vector<Arm> armsOf(const Plan& plan, const FrameSetup& setup) {
    if (plan.tx_station) {
        const tx::OfdmAirSettings station =
            tx::ofdmAirSettings(setup.geometry, setup.rung.code, kTxPeak);
        return {{.name = "station",
                 .tx = TxRender{.control = station.control,
                                .taps = {station.taps.begin(), station.taps.end()},
                                .final_limit = station.final_limit,
                                .peak = station.peak}}};
    }
    if (!plan.tx_clip) return {{.name = "phy", .tx = std::nullopt}};
    const auto render = [&plan](int passes) {
        return TxRender{
            .control = {.clip_ratio = *plan.tx_clip, .iterations = passes, .unit_gain = true},
            .taps = plan.tx_taps};
    };
    return {{.name = "plain", .tx = render(0)},
            {.name = "clip" + exact(*plan.tx_clip), .tx = render(kTxPasses)}};
}

FrameSetup setupOf(const Plan& plan, const Rung& rung) {
    return {.geometry = geometryOf(plan),
            .rung = rung,
            .pilot_spacing = spacingOf(plan),
            .fading = profileOf(plan.fading),
            .snr_db = plan.snrs.front(),
            .prior = priorOf(plan),
            .choose_prior = std::string_view(plan.prior) == "chosen",
            .dial_hz = plan.dial_hz,
            .if_filter = plan.if_filter,
            .noise = plan.noise,
            .advance = plan.advance,
            .lock_error = plan.lock_error.value_or(0.0),
            .data_cells = plan.frame_cells.value_or(kProductionCells),
            .clock_ppm = plan.clock_ppm,
            .rx_gain_db = plan.rx_gain_db,
            .estimate = plan.estimate,
            .observations = plan.observations.value_or(phy::kEstimateObservations),
            .extrinsic_scale = plan.extrinsic_scale.value_or(1.0)};
}

// Every input as given, so a row can be run again.
struct Labels {
    std::string filter;
    std::string dial;
    std::string geometry;  // non-default frame and receiver settings
};

Labels labelsOf(const Plan& plan) {
    return {
        .filter = sweep::ifFilterText(plan.if_filter),
        .dial = exact(plan.dial_hz),
        .geometry =
            std::string(plan.narrow ? "500 Hz" : "wide") +
            (plan.cp ? ", CP " + std::to_string(*plan.cp) : "") +
            (plan.clock_ppm != 0.0 ? ", clock " + exact(plan.clock_ppm) + " ppm" : "") +
            (plan.rx_gain_db != 0.0 ? ", RX gain " + exact(plan.rx_gain_db) + " dB" : "") +
            (plan.advance ? ", advance " + exact(*plan.advance) : "") +
            (plan.lock_error ? ", lock " + exact(*plan.lock_error) : "") +
            (plan.frame_cells ? ", " + std::to_string(*plan.frame_cells) + " cells" : "") +
            (plan.estimate != EstimateSource::Read
                 ? std::string(", estimate ") + estimateName(plan.estimate)
                 : "") +
            (plan.observations ? ", " + std::to_string(*plan.observations) + " observations" : "") +
            (scaleTag(plan) ? ", extrinsic x" + exact(scaleTag(plan).value_or(1.0)) : "")};
}

// --estimate truth: the receiver's estimate error by data symbol, its mean over the frames in dB
// against the channel's power, one line after the row (the edge symbols against the middle).
void printProfile(const FrameSetup& setup, const Point& point) {
    if (point.profiled == 0) return;
    std::printf("profile rung %u %s dB:", setup.rung.code.value, exact(setup.snr_db).c_str());
    for (const double sum : point.symbol_error)
        std::printf(" %.1f", 10.0 * std::log10(sum / static_cast<double>(point.profiled)));
    std::printf("\n");
}

// resoft: the scaled extrinsic's reliability on the failed first reads, by |L| bin: its bits, the
// error rate their |L| predicts and the rate measured against the bits sent (%).
void printReliability(const FrameSetup& setup, const Point& point) {
    if (point.reliability.empty()) return;
    std::vector<double> sums(kReliabilitySums * kReliabilityEdges.size(), 0.0);
    for (const std::optional<FrameReliability>& frame : point.reliability) {
        if (!frame.has_value()) continue;
        const std::vector<double>& bins = frame.value().bins;
        for (std::size_t i = 0; i < bins.size(); ++i)
            sums[i] += bins[i];
    }
    std::printf("reliability rung %u %s dB:", setup.rung.code.value, exact(setup.snr_db).c_str());
    for (std::size_t b = 0; b < kReliabilityEdges.size(); ++b) {
        const double n = sums[kReliabilitySums * b];
        if (n == 0.0) continue;
        std::printf(" |L|>=%g n=%.0f pred=%.2f%% meas=%.2f%%;", kReliabilityEdges[b], n,
                    100.0 * sums[kReliabilitySums * b + 2] / n,
                    100.0 * sums[kReliabilitySums * b + 1] / n);
    }
    std::printf("\n");
}

// One point's row; its FER.
double printRow(const Plan& plan, const FrameSetup& setup, const Point& point, const Labels& labels,
                const Arm& arm) {
    const Rung& rung = setup.rung;
    const std::uint64_t failures = plan.frames - point.decoded;
    const double fer = static_cast<double>(failures) / static_cast<double>(plan.frames);
    const auto [low, high] = sweep::wilson(failures, plan.frames);
    std::printf(
        "| %u %s R%u/%u | %s | %s | %s | %s | %s | %zu | %s | %llu/%llu | %.3f | "
        "%.3f-%.3f | %.1f | %s | %s | %llu | %s | %s | %s | %s |\n",
        rung.code.value, modulationName(rung.modulation), rung.rate.numerator,
        rung.rate.denominator, labels.geometry.c_str(), plan.fading.c_str(), labels.filter.c_str(),
        noiseName(plan.noise), plan.prior, setup.pilot_spacing, exact(setup.snr_db).c_str(),
        static_cast<unsigned long long>(point.decoded),
        static_cast<unsigned long long>(plan.frames), fer, low, high,
        static_cast<double>(point.iterations) / static_cast<double>(plan.frames),
        v1Column(rung.code.value, plan.narrow).c_str(), labels.dial.c_str(),
        static_cast<unsigned long long>(plan.seed), residualColumn(plan, point).c_str(),
        arm.name.c_str(), arm.tx ? exact(std::round(point.es_n0_db * 100.0) / 100.0).c_str() : "-",
        arm.tx ? exact(std::round(-point.evm_db * 10.0) / 10.0).c_str() : "-");
    std::fflush(stdout);
    return fer;
}

// One arm of one point: measured, its row printed, its frames appended. Its FER; nothing when the
// outcomes could not be written.
std::optional<double> runArm(const Plan& plan, const Labels& labels, Outcomes& outcomes,
                             const FrameSetup& setup, const Arm& arm) {
    const Point point = measure(setup, plan.frames, plan.seed, plan.jobs);
    const double fer = printRow(plan, setup, point, labels, arm);
    printProfile(setup, point);
    printReliability(setup, point);
    const std::string snr_text = exact(setup.snr_db);
    const std::string advance_text = exact(windowAdvance(setup));
    const std::string lock_text = exact(setup.lock_error);
    // A different prefix, clock, frame size or channel estimate cannot pair with the production
    // measurement.
    const std::string geometry_text =
        std::string(plan.narrow ? "narrow" : "wide") +
        (plan.frame_cells ? "/" + std::to_string(*plan.frame_cells) : "") + "/cp" +
        std::to_string(setup.geometry.cp_samples) +
        (plan.clock_ppm != 0.0 ? "/ppm" + exact(plan.clock_ppm) : "") +
        (plan.rx_gain_db != 0.0 ? "/gain" + exact(plan.rx_gain_db) : "") +
        (plan.estimate != EstimateSource::Read ? std::string("/est-") + estimateName(plan.estimate)
                                               : "") +
        (plan.observations ? "/obs" + std::to_string(*plan.observations) : "") +
        (scaleTag(plan) ? "/xs" + exact(scaleTag(plan).value_or(1.0)) : "");
    const std::string key = setup.tx ? geometry_text + "/pre" +
                                           std::to_string(setup.tx->interval.before) + "/post" +
                                           std::to_string(setup.tx->interval.after)
                                     : geometry_text;
    const OutcomePoint columns{.rung = setup.rung.code.value,
                               .geometry = key.c_str(),
                               .channel = plan.fading,
                               .if_filter = labels.filter,
                               .dial_hz = labels.dial,
                               .pilot_spacing = setup.pilot_spacing,
                               .advance = advance_text,
                               .lock_error = lock_text,
                               .prior = plan.prior,
                               .noise = noiseName(plan.noise),
                               .tx = arm.name,
                               .snr_db = snr_text};
    outcomes.write(columns, point.frames, plan.seed, point.readings);
    outcomes.writeReliability(columns, point.reliability, point.frames.size(), plan.seed);
    if (!outcomes.ok()) return std::nullopt;
    return fer;
}

// Every rung, SNR and arm the plan asks for: whether any point's FER reached --require-fer, or
// none when an outcome could not be written.
std::optional<bool> runPoints(const Plan& plan, const Labels& labels, Outcomes& outcomes) {
    bool failed = false;
    for (const std::uint8_t code : plan.rungs) {
        FrameSetup setup = setupOf(plan, *rungOfCode({code}));
        std::vector<Arm> arms = armsOf(plan, setup);
        alignRecordings(arms, setup.shape());
        for (const double snr : plan.snrs) {
            setup.snr_db = snr;
            for (const Arm& arm : arms) {
                setup.tx = arm.tx;
                const std::optional<double> fer = runArm(plan, labels, outcomes, setup, arm);
                if (!fer) return std::nullopt;
                failed = *fer >= plan.require_fer || failed;
            }
        }
    }
    return failed;
}

int run(const Plan& plan) {
    const Labels labels = labelsOf(plan);
    Outcomes outcomes(plan.outcomes, plan.reliability);
    if (!outcomes.ok()) {
        std::fprintf(stderr, "ofdm_fer: cannot append to %s or %s (or one holds another header)\n",
                     plan.outcomes.c_str(), plan.reliability.c_str());
        return 4;
    }
    printHeader(plan);
    const std::optional<bool> failed = runPoints(plan, labels, outcomes);
    if (!failed) {
        std::fprintf(stderr, "ofdm_fer: writing to %s failed\n", plan.outcomes.c_str());
        return 4;
    }
    outcomes.close();
    if (!outcomes.ok()) {
        std::fprintf(stderr, "ofdm_fer: closing %s failed\n", plan.outcomes.c_str());
        return 4;
    }
    return *failed ? 3 : 0;
}

}  // namespace
}  // namespace ultra::ofdmfer

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--self-test")
            return ultra::ofdmfer::recordingSelfTest();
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
