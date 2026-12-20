#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/design_channel.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "chirp_air.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

using test::detect;
using test::kLead;
using test::kOrders;
using test::received;
using test::slotsReceived;
using test::startOf;

namespace {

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

// The detections that start before `to`, the capture pushed `step` samples at a time (0: at once)
// and never finished: finish() would settle pairs the stream has not closed.
std::vector<ChirpDetection> startingBefore(const std::vector<float>& audio,
                                           const ChirpGeometry& geometry, std::size_t step,
                                           SampleTime to) {
    ChirpDetector detector(geometry, 1.0);
    std::vector<ChirpDetection> found;
    const std::size_t block = step == 0 ? audio.size() : step;
    for (std::size_t n = 0; n < audio.size(); n += block)
        detector.push(std::span(audio).subspan(n, std::min(block, audio.size() - n)), found);
    std::erase_if(found, [to](const ChirpDetection& detection) { return detection.start >= to; });
    return found;
}

// One length sent over one channel, seeds 1-5, both detectors on the same capture: long enough
// for the slower of them to report a chirp at the sent one's start (Codex on cut21: with the
// short chirp's 2 s of quiet the full detector could report nothing). The sent length's own
// detector finds it once, the other nothing that starts within the chirp.
void checkLengthAlone(const ChirpGeometry& sent, const ChirpGeometry& other,
                      const std::optional<sim::FadingProfile>& fading) {
    const SampleTime horizon =
        std::max(ChirpDetector(sent, 1.0).reportLag(), ChirpDetector(other, 1.0).reportLag()) + 1;
    const SampleTime to = kLead + 2 * sweepSpacingSamples(sent);
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        const std::vector<float> audio = received({.snr_db = 20.0,
                                                   .cfo_hz = 7.3,
                                                   .fading = fading,
                                                   .seed = seed,
                                                   .geometry = &sent,
                                                   .quiet_samples = horizon});
        for (const std::size_t step : {std::size_t{0}, std::size_t{127}}) {
            const std::vector<ChirpDetection> own = startingBefore(audio, sent, step, to);
            CHECK(own.size() == 1 && own[0].order == ChirpOrder::UpDown);
            CHECK(startingBefore(audio, other, step, to).empty());
        }
    }
}

}  // namespace

// Each length's detector finds its own chirp and pairs nothing from the other's (sync.md, Short
// chirps): a Full sweep runs at a quarter of a Short template's rate, so their correlation builds
// only where the two frequencies cross. At 20 dB and 7.3 Hz on AWGN, Good and Poor.
ULTRA_TEST(eachChirpLengthIgnoresTheOther) {
    const std::array<std::optional<sim::FadingProfile>, 3> channels{std::nullopt, kItuGood,
                                                                    kItuPoor};
    for (const std::optional<sim::FadingProfile>& fading : channels) {
        checkLengthAlone(kWideChirp, kWideShortChirp, fading);
        checkLengthAlone(kWideShortChirp, kWideChirp, fading);
    }
}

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

}  // namespace ultra::sync
