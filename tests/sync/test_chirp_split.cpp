// A strong 500 Hz chirp on ITU Poor, whose Doppler smears each sweep's arrival past the span one
// cluster may take, is one chirp (docs/design/sync.md, Arrivals).

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <vector>

#include "check.hpp"
#include "chirp_air.hpp"
#include "dsp/fft.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

struct Split {
    std::uint64_t seed;
    ChirpOrder order;
};

// Of 4,000 chirps a level at 8 and 25 dB, those reported twice when each piece of an arrival was a
// sweep of its own.
constexpr Split kSplit[] = {{881174, ChirpOrder::DownUp}, {881259, ChirpOrder::UpDown},
                            {881400, ChirpOrder::DownUp}, {882489, ChirpOrder::UpDown},
                            {883138, ChirpOrder::DownUp}, {883478, ChirpOrder::DownUp},
                            {883579, ChirpOrder::UpDown}};

void checkOneChirp(const Split& split, double snr_db) {
    const std::vector<float> audio = test::received({.snr_db = snr_db,
                                                     .cfo_hz = 7.3,
                                                     .fading = sim::kItuPoor,
                                                     .seed = split.seed,
                                                     .order = split.order,
                                                     .geometry = &kNarrowChirp,
                                                     .quiet_samples = 300'000});
    for (const auto& bound : test::reportBounds(kNarrowChirp)) {
        const auto found = test::detect(audio, bound, kNarrowChirp);
        CHECK(found.size() == 1);
        if (found.empty()) continue;
        CHECK(found.front().order == split.order);
        CHECK(std::abs(found.front().start - test::kLead) < 240);
    }
}

struct Heard {
    SampleTime at;
    bool first_kind;
    double amplitude;
};

// Lone wideband sweeps in noise, those of the first kind up sweeps or down sweeps.
std::vector<ChirpDetection> heard(const std::vector<Heard>& sweeps, bool first_up) {
    ChirpDetector detector(kWideChirp, 1.0);
    std::vector<float> audio(240'000);
    sim::Random noise(77);
    for (float& sample : audio)
        sample = static_cast<float>(noise.gaussian());
    for (const Heard& sweep : sweeps) {
        auto at = static_cast<std::size_t>(sweep.at);
        for (const dsp::Complex& sample : chirpSweep(kWideChirp, sweep.first_kind == first_up))
            audio[at++] += static_cast<float>(sweep.amplitude) * sample.real();
    }
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    return found;
}

}  // namespace

// The middle sweep's arrival is in two pieces 600 samples apart. A weak pair ends in the first; the
// strong one begins in the second, and its last sweep closes after every rival of the first piece
// is known (or, 100 samples sooner, before).
ULTRA_TEST(aPairWaitsForTheRivalsOfItsArrivalsLastPiece) {
    constexpr SampleTime kMiddle = 60'000;
    for (const bool first_up : {true, false}) {
        for (const SampleTime sooner : {SampleTime{0}, SampleTime{100}}) {
            const auto found = heard({{kMiddle - 30'655, true, 0.27},
                                      {kMiddle, false, 0.33},
                                      {kMiddle + 200, false, 0.22},
                                      {kMiddle + 400, false, 0.22},
                                      {kMiddle + 600, false, 0.45},
                                      {kMiddle + 31'355 - sooner, true, 0.45}},
                                     first_up);
            CHECK(found.size() == 1);
            if (found.empty()) continue;
            CHECK(found.front().order == (first_up ? ChirpOrder::DownUp : ChirpOrder::UpDown));
        }
    }
}

ULTRA_TEST(aSmearedArrivalIsOneChirp) {
    for (const Split& split : kSplit)
        for (const double snr_db : {8.0, 25.0})
            checkOneChirp(split, snr_db);
}

}  // namespace ultra::sync
