// The time a send should take, told before it is made (engine.md, The expected time).

#include <array>
#include <cstddef>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/send_time.hpp"
#include "link/callsign_item.hpp"
#include "link/turns.hpp"
#include "wire/data_frame.hpp"

namespace ultra::engine {

namespace {

constexpr link::PeerTiming kTiming{.my_deaf_after = samplesFromMs(100),
                                   .peer_deaf_after = samplesFromMs(100)};

double totalSeconds(Band band, int snr_db, std::size_t bytes) {
    const std::optional<SendEstimate> estimate = expectedSend(band, snr_db, bytes, kTiming);
    CHECK(estimate && carries(band, estimate->rung));
    return estimate ? estimate->setup_s + estimate->data_s : 0.0;
}

}  // namespace

ULTRA_TEST(aSendTakesLongerWithMoreBytesOrLessSignal) {
    constexpr std::array<std::size_t, 4> kSizes{40, 1000, 20'000, 1'000'000};
    for (const Band band : kBands)
        for (int snr = -9; snr <= 24; ++snr)
            for (std::size_t i = 0; i < kSizes.size(); ++i) {
                const double seconds = totalSeconds(band, snr, kSizes.at(i));
                CHECK(i == 0 || seconds > totalSeconds(band, snr, kSizes.at(i - 1)));
                CHECK(seconds >= totalSeconds(band, snr + 1, kSizes.at(i)));
            }
}

// Simulated transfers on ITU Moderate took these times (medians of five): the estimate stays
// within a third of each.
ULTRA_TEST(theExpectedTimeIsNearWhatTransfersTook) {
    struct Took {
        int snr_db;
        std::size_t bytes;
        double data_s;
    };
    constexpr std::array<Took, 8> kTook{{{0, 1008, 52.7},
                                         {0, 20'008, 651.5},
                                         {6, 1008, 19.0},
                                         {6, 20'008, 201.9},
                                         {12, 1008, 10.6},
                                         {12, 20'008, 111.5},
                                         {20, 1008, 10.6},
                                         {20, 20'008, 52.4}}};
    for (const Took& took : kTook) {
        const auto estimate = expectedSend(Band::Wide, took.snr_db, took.bytes, kTiming);
        CHECK(estimate && estimate->data_s < took.data_s * 4 / 3 &&
              estimate->data_s > took.data_s * 2 / 3);
    }
}

// A short call's stream starts with the caller's callsign item, so 33 bytes no longer fit one
// 50-byte robust frame; a stream too long for a short call goes without it.
ULTRA_TEST(theCallsignItemCounts) {
    const auto estimate_of = [](std::size_t bytes) {
        const auto estimate = expectedSend(Band::Wide, -8.0, bytes, kTiming);
        CHECK(estimate && !isOfdm(estimate->rung));
        return estimate ? *estimate : SendEstimate{};
    };
    constexpr std::size_t kOneFrame = 50 - link::kCallsignItemBytes;
    CHECK(estimate_of(1).data_s == estimate_of(kOneFrame).data_s);
    CHECK(estimate_of(kOneFrame + 1).data_s > estimate_of(kOneFrame).data_s);
    constexpr std::size_t kLongestShort = wire::kStreamLimit - link::kCallsignItemBytes;
    CHECK(estimate_of(kLongestShort + 1).setup_s != estimate_of(kLongestShort).setup_s);
    CHECK(estimate_of(kLongestShort + 1).data_s <= estimate_of(kLongestShort).data_s);
    CHECK(!expectedSend(Band::Wide, -8.0, wire::kStreamLimit + 1, kTiming));
}

ULTRA_TEST(nothingIsPromisedWithoutAReadingOrBelowTheLastRung) {
    CHECK(!expectedSend(Band::Wide, std::numeric_limits<double>::quiet_NaN(), 100, kTiming));
    CHECK(!expectedSend(Band::Wide, -60.0, 100, kTiming));
    CHECK(!expectedSend(Band::Wide, 10.0, 0, kTiming));
}

}  // namespace ultra::engine
