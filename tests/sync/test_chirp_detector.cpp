#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr SampleTime kLead = 12345;

struct Air {
    double snr_db = 40.0;
    double cfo_hz = 0.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    std::uint64_t seed = 1;
    ChirpOrder order = ChirpOrder::UpDown;
};

constexpr std::array<ChirpOrder, 2> kOrders{ChirpOrder::UpDown, ChirpOrder::DownUp};

// A dual chirp kLead samples into the stream, through a simulated path and receiver, then enough
// quiet for the detector to report it.
std::vector<float> received(const Air& air) {
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead));
    const bool up_first = air.order == ChirpOrder::UpDown;
    for (const bool up : {up_first, !up_first}) {
        for (const dsp::Complex& sample : chirpSweep(kWideChirp, up))
            analytic.push_back(kAmplitude * std::complex<double>(sample));
        analytic.resize(analytic.size() +
                        static_cast<std::size_t>(samplesFromSeconds(kWideChirp.gap_s)));
    }
    analytic.resize(analytic.size() + static_cast<std::size_t>(2.0 * kSampleRateHz));
    const sim::Random random(air.seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(air.snr_db, kAmplitude, kNoiseSigma);
    path_config.fading = air.fading;
    path_config.dial_offset_hz = air.cfo_hz;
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

std::vector<ChirpDetection> detect(const std::vector<float>& audio,
                                   std::optional<SampleTime> max_report_lag = std::nullopt) {
    ChirpDetector detector(kWideChirp, 1.0, {}, max_report_lag);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    return found;
}

double startOf(const ChirpDetection& detection) {
    return static_cast<double>(detection.start) + detection.start_fraction;
}

// One sweep spacing of a stream: a sweep (up or down, at `level` of kAmplitude, starting `shift`
// samples late) or nothing.
struct Slot {
    std::optional<bool> up;
    double level = 1.0;
    SampleTime shift = 0;
};

// Slots back to back from kLead, through a simulated path at `air`'s SNR and CFO, then quiet.
std::vector<float> slotsReceived(const std::vector<Slot>& slots, const Air& air) {
    const auto spacing = static_cast<std::size_t>(sweepSpacingSamples(kWideChirp));
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead) +
                                               (slots.size() + 4) * spacing);
    for (std::size_t n = 0; n < slots.size(); ++n) {
        const std::optional<bool> up = slots[n].up;
        if (!up.has_value()) continue;
        std::size_t at = static_cast<std::size_t>(kLead + slots[n].shift) + n * spacing;
        for (const dsp::Complex& sample : chirpSweep(kWideChirp, up.value()))
            analytic[at++] = kAmplitude * slots[n].level * std::complex<double>(sample);
    }
    const sim::Random random(air.seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(air.snr_db, kAmplitude, kNoiseSigma);
    path_config.dial_offset_hz = air.cfo_hz;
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

// The detector fed in pieces of 1 to 6000 samples, then finished.
std::vector<ChirpDetection> detectInPieces(const std::vector<float>& audio, std::uint64_t seed) {
    ChirpDetector detector(kWideChirp, 1.0);
    sim::Random random(seed);
    std::vector<ChirpDetection> found;
    for (std::size_t at = 0; at < audio.size();) {
        const std::size_t piece =
            std::min(audio.size() - at, 1 + static_cast<std::size_t>(random.uniform() * 6000.0));
        detector.push(std::span(audio).subspan(at, piece), found);
        at += piece;
    }
    detector.finish(found);
    return found;
}

// Of ten chirps at 20 dB and -40 Hz on `profile`, how many are found once, in their order, with
// a CFO within `bound` of the truth.
int foundWithin(const sim::FadingProfile& profile, ChirpOrder order, double bound) {
    int count = 0;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const std::vector<ChirpDetection> found = detect(received(
            {.snr_db = 20.0, .cfo_hz = -40.0, .fading = profile, .seed = seed, .order = order}));
        const bool within = found.size() == 1 && found[0].order == order &&
                            std::abs(found[0].cfo_hz + 40.0) <= bound;
        count += within ? 1 : 0;
    }
    return count;
}

}  // namespace

ULTRA_TEST(chirpThresholdFollowsTheFalseAlarmBudget) {
    // One false sweep an hour over a 2500 Hz band: -ln(1 / (3600 * 2500)) = 16.0.
    CHECK_NEAR(ChirpDetector(kWideChirp, 1.0).threshold(), 16.0, 0.05);
    CHECK_NEAR(ChirpDetector(kWideChirp, 10.0).threshold(), 16.0 - std::log(10.0), 0.05);
}

// Either sweep order: its first sweep's start, the CFO with its sign, and the order.
ULTRA_TEST(chirpGivesTimingAndCfoAcrossTheRange) {
    for (const ChirpOrder order : kOrders) {
        for (const double cfo : {-100.0, -37.5, 0.0, 7.3, 100.0}) {
            const std::vector<ChirpDetection> found =
                detect(received({.cfo_hz = cfo, .order = order}));
            CHECK(found.size() == 1);
            if (found.size() != 1) continue;
            CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 0.1);
            CHECK_NEAR(found[0].cfo_hz, cfo, 0.02);
            CHECK(found[0].order == order);
        }
    }
}

// Chirps of both orders in turn, every transition between them (UpDown after UpDown, DownUp after
// UpDown, DownUp after DownUp, UpDown after DownUp), 0 dB, a second of quiet between: each found
// once, in order, with its own order, start and CFO.
ULTRA_TEST(chirpsOfBothOrdersInOneStreamEachReadTheirOwn) {
    constexpr std::array<ChirpOrder, 6> kSequence{ChirpOrder::UpDown, ChirpOrder::UpDown,
                                                  ChirpOrder::DownUp, ChirpOrder::DownUp,
                                                  ChirpOrder::UpDown, ChirpOrder::DownUp};
    std::vector<float> stream;
    std::vector<double> starts;
    std::vector<ChirpOrder> orders;
    for (std::uint64_t k = 0; k < kSequence.size(); ++k) {
        const ChirpOrder order = kSequence[k];
        const std::vector<float> one =
            received({.snr_db = 0.0, .cfo_hz = -15.0, .seed = 40 + k, .order = order});
        starts.push_back(static_cast<double>(stream.size()) + static_cast<double>(kLead));
        orders.push_back(order);
        stream.insert(stream.end(), one.begin(), one.end());
    }
    const std::vector<ChirpDetection> found = detect(stream);
    CHECK(found.size() == starts.size());
    for (std::size_t k = 0; k < std::min(found.size(), starts.size()); ++k) {
        CHECK_NEAR(startOf(found[k]), starts[k], 3.0);
        CHECK_NEAR(found[k].cfo_hz, -15.0, 0.3);
        CHECK(found[k].order == orders[k]);
    }
}

ULTRA_TEST(chirpIsFoundAtLowSnr) {
    // About the Cramer-Rao bound at -12 dB: 0.6 samples of timing, 0.06 Hz of CFO; five times
    // that, plus the parabola's bias.
    int missed = 0;
    for (const ChirpOrder order : kOrders) {
        for (std::uint64_t seed = 1; seed <= 10; ++seed) {
            const std::vector<ChirpDetection> found =
                detect(received({.snr_db = -12.0, .cfo_hz = 23.0, .seed = seed, .order = order}));
            if (found.size() != 1) {
                ++missed;
                continue;
            }
            CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 3.0);
            CHECK_NEAR(found[0].cfo_hz, 23.0, 0.3);
            CHECK(found[0].order == order);
        }
    }
    CHECK(missed == 0);
}

// At -8 dB the first sidelobe (0.05 of the peak, 29 samples early) with the noise passed the
// tenth on about 5 % of sweeps: a chirp 15 samples early with 1.5 Hz of CFO. Seed 2 did.
ULTRA_TEST(aSidelobeIsNotTakenForAnEarlierPath) {
    for (const ChirpOrder order : kOrders) {
        for (std::uint64_t seed = 1; seed <= 30; ++seed) {
            const std::vector<ChirpDetection> found =
                detect(received({.snr_db = -8.0, .cfo_hz = 23.0, .seed = seed, .order = order}));
            CHECK(found.size() == 1);
            if (found.size() != 1) continue;
            CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 3.0);
            CHECK_NEAR(found[0].cfo_hz, 23.0, 0.3);
        }
    }
}

ULTRA_TEST(chirpIsNotFoundInNoise) {
    sim::Random random(3);
    std::vector<float> noise(static_cast<std::size_t>(60.0 * kSampleRateHz));
    for (float& sample : noise)
        sample = static_cast<float>(random.gaussian());
    CHECK(detect(noise).empty());
}

// A keyed receiver hears digital silence: beside a loud signal it must read nothing, though the
// filters' rounding there is all the window holds.
ULTRA_TEST(chirpIsNotFoundBesideDigitalSilence) {
    sim::Random random(4);
    std::vector<float> audio;
    for (int burst = 0; burst < 3; ++burst) {
        audio.resize(audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0f);
        for (int n = 0; n < static_cast<int>(0.5 * kSampleRateHz); ++n)
            audio.push_back(static_cast<float>(0.3 * random.gaussian()));
    }
    audio.resize(audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0f);
    CHECK(detect(audio).empty());
}

// On fading both sweeps time the earliest path. When it fades below a tenth of the strongest in
// one sweep only, the pair reads a phantom CFO: the delay spread's tau k / 2 (2.4 Hz on Moderate,
// 4.8 on Poor), plus the paths' own Doppler.
ULTRA_TEST(chirpCfoStaysInsideThePhantomBound) {
    for (const sim::FadingProfile profile : {sim::kItuModerate, sim::kItuPoor}) {
        const double bound =
            profile.delay_s * kWideChirp.sweepRateHzPerS() / 2.0 + profile.spread_hz;
        for (const ChirpOrder order : kOrders)
            CHECK(foundWithin(profile, order, bound) == 10);
    }
}

// Codex on #130: a stray sweep one spacing before a chirp, of the kind its second sweep is, could
// pair with the chirp's first sweep and leave its second alone, a chirp of the other order 0.6 s
// early. Pairs compete for a sweep and the stronger takes it: the chirp alone is found, in its
// order and at its start, for both orders, whole or fed in pieces; a lone sweep is no chirp.
ULTRA_TEST(aStraySweepBeforeAChirpDoesNotTakeItsFirstSweep) {
    const auto spacing = static_cast<double>(sweepSpacingSamples(kWideChirp));
    for (const ChirpOrder order : kOrders) {
        const bool up_first = order == ChirpOrder::UpDown;
        const std::vector<float> audio =
            slotsReceived({{.up = !up_first, .level = 0.3}, {.up = up_first}, {.up = !up_first}},
                          {.snr_db = 10.0, .cfo_hz = 20.0});
        for (const bool pieces : {false, true}) {
            std::vector<ChirpDetection> found = detect(audio);
            if (pieces) found = detectInPieces(audio, 5);
            CHECK(found.size() == 1);
            if (found.size() != 1) continue;
            CHECK(found[0].order == order);
            CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead) + spacing, 2.0);
        }
    }
    for (const bool up : {true, false})
        CHECK(detectInPieces(slotsReceived({{.up = up}}, {.snr_db = 10.0}), 7).empty());
}

// At either end of the CFO range, with the strongest path moving 48 samples (1 ms) between the
// sweeps (Codex on #130: at +-100 Hz the spacing gate had no margin for it): found, in its order.
ULTRA_TEST(aChirpAtTheCfoRangesEdgeSurvivesAPathSwitch) {
    struct Edge {
        ChirpOrder order;
        double cfo_hz;
        SampleTime shift;
    };
    std::vector<Edge> edges;
    for (const ChirpOrder order : kOrders)
        for (const double cfo_hz : {-kMaxChirpCfoHz, kMaxChirpCfoHz})
            for (const SampleTime shift : {SampleTime{-48}, SampleTime{48}})
                edges.push_back({order, cfo_hz, shift});
    for (const Edge& edge : edges) {
        const bool up_first = edge.order == ChirpOrder::UpDown;
        const std::vector<ChirpDetection> found =
            detectInPieces(slotsReceived({{.up = up_first}, {.up = !up_first, .shift = edge.shift}},
                                         {.snr_db = 10.0, .cfo_hz = edge.cfo_hz}),
                           11);
        CHECK(found.size() == 1);
        if (found.size() == 1) CHECK(found[0].order == edge.order);
    }
}

namespace {

// The detector fed a sample at a time and never finished; every chirp must come out within
// reportLag() of its start.
std::vector<ChirpDetection> detectOnTime(const std::vector<float>& audio,
                                         std::optional<SampleTime> max_report_lag) {
    ChirpDetector detector(kWideChirp, 1.0, {}, max_report_lag);
    std::vector<ChirpDetection> found;
    for (std::size_t at = 0; at < audio.size(); ++at) {
        const std::size_t before = found.size();
        detector.push(std::span(audio).subspan(at, 1), found);
        for (std::size_t n = before; n < found.size(); ++n)
            CHECK(static_cast<SampleTime>(at) <= found[n].start + detector.reportLag());
    }
    return found;
}

// Sweeps one spacing apart at `levels`, alternating from `order`'s first sweep, and the slots
// the pairs found start at.
struct Chain {
    std::vector<double> levels;
    std::vector<std::size_t> pairs;
};

// The chain received at 20 dB and fed a sample at a time: its pairs, in `order`, at their starts.
void checkChain(const Chain& chain, ChirpOrder order,
                std::optional<SampleTime> max_report_lag = std::nullopt) {
    std::vector<Slot> slots;
    slots.reserve(chain.levels.size());
    for (std::size_t n = 0; n < chain.levels.size(); ++n)
        slots.push_back(
            {.up = (n % 2 == 0) == (order == ChirpOrder::UpDown), .level = chain.levels[n]});
    const std::vector<ChirpDetection> found =
        detectOnTime(slotsReceived(slots, {.snr_db = 20.0}), max_report_lag);
    CHECK(found.size() == chain.pairs.size());
    const auto spacing = static_cast<double>(sweepSpacingSamples(kWideChirp));
    for (std::size_t n = 0; n < std::min(found.size(), chain.pairs.size()); ++n) {
        CHECK(found[n].order == order);
        CHECK_NEAR(startOf(found[n]),
                   static_cast<double>(kLead) + static_cast<double>(chain.pairs[n]) * spacing, 2.0);
    }
}

}  // namespace

// Codex on #130: in a chain of sweeps one spacing apart, alternating up and down and growing
// stronger, each pair has a stronger rival in the next, and a pair that waited on its rivals'
// rivals came out after reportLag() (the first of four 55,345 samples late). Fed a sample at a
// time and never finished, every chirp is reported within reportLag() of its start: rising chains
// of 4 and 6 sweeps keep their last (strongest) pair, a falling chain of 4 its two pairs, for
// both orders.
ULTRA_TEST(everyChirpIsReportedWithinItsLagWhateverItsRivals) {
    const std::vector<Chain> chains{{.levels = {0.4, 0.6, 0.8, 1.0}, .pairs = {2}},
                                    {.levels = {0.3, 0.45, 0.6, 0.75, 0.9, 1.0}, .pairs = {4}},
                                    {.levels = {1.0, 0.8, 0.6, 0.4}, .pairs = {0, 2}}};
    for (const ChirpOrder order : kOrders)
        for (const Chain& chain : chains)
            checkChain(chain, order);
}

// A report bound below the default lag shortens the matched filters' FFT blocks: the wide chirp's
// 24,000 taps go from 65,536-point to 32,768-point blocks, the shortest that holds them, so a
// bound below that lag is out of reach and a caller learns so before it builds one. The chirps
// found are the same - at -12 dB, on ITU Poor, and in rival chains fed a sample at a time, within
// the shorter lag - their timing, CFO and strength equal to the filters' rounding.
ULTRA_TEST(aBoundedReportLagFindsTheSameChirpsSooner) {
    const SampleTime unbounded = ChirpDetector(kWideChirp, 1.0).reportLag();
    const std::optional<SampleTime> within =
        ChirpDetector::reportLagWithin(kWideChirp, unbounded - 1);
    CHECK(within.has_value());
    if (!within) return;
    const SampleTime bounded = *within;
    CHECK(bounded == unbounded - 32768);  // a block of 41,537 samples becomes 8,769
    CHECK(ChirpDetector(kWideChirp, 1.0, {}, bounded).reportLag() == bounded);
    CHECK(ChirpDetector::reportLagWithin(kWideChirp, bounded) == within);
    CHECK(!ChirpDetector::reportLagWithin(kWideChirp, bounded - 1).has_value());
    CHECK(ChirpDetector::reportLagWithin(kWideChirp, unbounded) == unbounded);
    const std::vector<Air> airs{
        {.snr_db = -12.0, .cfo_hz = 23.0},
        {.snr_db = 20.0, .cfo_hz = -40.0, .fading = sim::kItuPoor},
    };
    for (Air air : airs) {
        for (const ChirpOrder order : kOrders) {
            for (std::uint64_t seed = 1; seed <= 5; ++seed) {
                air.order = order;
                air.seed = seed;
                const std::vector<float> audio = received(air);
                const std::vector<ChirpDetection> reference = detect(audio);
                const std::vector<ChirpDetection> sooner = detect(audio, bounded);
                CHECK(reference.size() == 1);
                CHECK(sooner.size() == reference.size());
                for (std::size_t n = 0; n < std::min(sooner.size(), reference.size()); ++n) {
                    CHECK(sooner[n].order == reference[n].order);
                    CHECK_NEAR(startOf(sooner[n]), startOf(reference[n]), 1e-3);
                    CHECK_NEAR(sooner[n].cfo_hz, reference[n].cfo_hz, 1e-3);
                    CHECK_NEAR(sooner[n].strength / reference[n].strength, 1.0, 1e-4);
                }
            }
        }
    }
    const Chain rising{.levels = {0.4, 0.6, 0.8, 1.0}, .pairs = {2}};
    for (const ChirpOrder order : kOrders)
        checkChain(rising, order, bounded);
}

}  // namespace ultra::sync
