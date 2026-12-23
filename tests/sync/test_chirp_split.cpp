// A strong 500 Hz chirp on ITU Poor, whose Doppler smears each sweep's arrival past the span one
// cluster may take, is one chirp (docs/design/sync.md, Arrivals).

#include <cstdint>
#include <cstdlib>
#include <vector>

#include "check.hpp"
#include "chirp_air.hpp"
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

}  // namespace

ULTRA_TEST(aSmearedArrivalIsOneChirp) {
    for (const Split& split : kSplit)
        for (const double snr_db : {8.0, 25.0})
            checkOneChirp(split, snr_db);
}

}  // namespace ultra::sync
