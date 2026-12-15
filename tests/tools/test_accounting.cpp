#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "check.hpp"
#include "link/file_stream.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

ULTRA_TEST(recutAcrossHolesCountsEachFileByteOnce) {
    FileCoverage ack(16);
    constexpr std::size_t kHeader = link::kFileHeaderBytes;
    CHECK(ack.acknowledge(0, kHeader) == std::vector<FileRange>{});
    CHECK((ack.acknowledge(kHeader + 8, 4) == std::vector<FileRange>{{8, 12}}));
    CHECK((ack.acknowledge(kHeader + 2, 2) == std::vector<FileRange>{{2, 4}}));
    CHECK(ack.covered() == 6);
    CHECK((ack.acknowledge(0, kHeader + 14) == std::vector<FileRange>{{0, 2}, {4, 8}, {12, 14}}));
    CHECK(ack.covered() == 14);
    CHECK(ack.acknowledge(kHeader + 1, 12) == std::vector<FileRange>{});
    CHECK((ack.acknowledge(kHeader + 12, 4) == std::vector<FileRange>{{14, 16}}));
    CHECK(ack.acknowledge(0, kHeader + 16) == std::vector<FileRange>{});
    CHECK(ack.covered() == 16);
}

ULTRA_TEST(malformedStreamRangesNeverClaimBytes) {
    FileCoverage ack(7);
    constexpr auto kMax = std::numeric_limits<std::size_t>::max();
    CHECK(!ack.acknowledge(kMax, 1));
    CHECK(!ack.acknowledge(1, kMax));
    CHECK(!ack.acknowledge(link::kFileHeaderBytes, 8));
    CHECK(!ack.acknowledge(0, 0));
    CHECK(!FileCoverage(link::kMaxFileBytes + 1).acknowledge(0, 1));
    CHECK(ack.covered() == 0);
    FileCoverage largest(link::kMaxFileBytes);
    CHECK(largest.acknowledge(wire::kStreamLimit - 1, 1).has_value());
    CHECK(largest.covered() == 1);
}

ULTRA_TEST(failureCostsItsEntireCallEvenWithNoConnect) {
    // Three 100-byte successes in 10 s each and two failures in 20 s and 50 s.
    const CallSample calls[]{{10, 2, 100, FileVerdict::Exact},
                             {10, 3, 100, FileVerdict::Exact},
                             {10, 4, 100, FileVerdict::Exact},
                             {20, 7, 0},
                             {50, {}, 0}};
    const auto s = summarize(calls);
    CHECK(s.has_value());
    if (!s) return;
    CHECK(s->failures == 2 && s->failed_s == 70);
    CHECK(s->mean_connect_s == 4);
    CHECK(s->per_seed.bps == 48);
    CHECK(s->per_airtime.bps == 24);
    // A draw with at most one success has probability .4^5 + 5 * .6 * .4^4.
    CHECK(s->per_seed.lower_bps == 16);
    CHECK(s->per_seed.upper_bps == 80);
    CHECK(s->per_airtime.lower_bps < s->per_seed.lower_bps);
    CHECK(s->per_airtime.upper_bps == 80);
}

ULTRA_TEST(onlyARefusedFileCountsAsCorruptAndAnAcceptedMismatchInvalidatesTheRun) {
    TransferResult run{};
    CHECK(fileVerdict(run) == FileVerdict::None);
    run.b_failed = true;
    run.b_end = engine::TransferEnd::LinkLost;
    CHECK(fileVerdict(run) == FileVerdict::None);
    run.b_end = engine::TransferEnd::FileCorrupt;
    CHECK(fileVerdict(run) == FileVerdict::Corrupt);
    run = TransferResult{};
    run.b_received = true;
    CHECK(!fileVerdict(run));
    run.file_taken = true;
    CHECK(!fileVerdict(run));
    run.file_matches = true;
    CHECK(fileVerdict(run) == FileVerdict::Exact);
    run.b_received = false;
    CHECK(!fileVerdict(run));
}

ULTRA_TEST(aRefusedFileAndAnUnconfirmedFileBothCostTheirAirtime) {
    // Complete at B without the last ACK, refused by B, and delivered.
    CallSample calls[]{{20, 1, 0, FileVerdict::Exact},
                       {30, 1, 0, FileVerdict::Corrupt},
                       {10, 1, 120, FileVerdict::Exact}};
    const auto result = summarize(calls);
    CHECK(result.has_value());
    if (!result) return;
    CHECK(result->failures == 2 && result->failed_s == 50);
    CHECK(result->corrupt_files == 1);
    CHECK(result->per_airtime.bps == 16);
    calls[2].file_verdict = FileVerdict::Corrupt;
    CHECK(!summarize(calls));
    calls[2].file_verdict = FileVerdict::None;
    CHECK(!summarize(calls));
}

ULTRA_TEST(noDeliveriesStillHaveAirtime) {
    std::array<CallSample, 5> calls;
    calls.fill({15, {}, 0});
    const auto s = summarize(calls);
    CHECK(s.has_value());
    if (!s) return;
    CHECK(!s->mean_connect_s && s->failed_s == 75 && s->failures == calls.size());
    CHECK(s->per_seed.bps == 0 && s->per_airtime.bps == 0);
    CHECK(s->per_seed.upper_bps == 0 && s->per_airtime.upper_bps == 0);
    CHECK(!summarize({}));
    CHECK(!summarize(std::span(calls).first(1)));
    calls[0] = {15, {}, 1, FileVerdict::Exact};
    CHECK(!summarize(calls));
    calls[0] = {15, 16, 1, FileVerdict::Exact};
    CHECK(!summarize(calls));
    calls[0] = {0, {}, 0};
    CHECK(!summarize(calls));
    calls[0] = {std::numeric_limits<double>::quiet_NaN(), {}, 0};
    CHECK(!summarize(calls));
}

ULTRA_TEST(ofdmCeilingsUseTheOccupiedBandAndPrefix) {
    // At 0 dB the signal equals the noise in 3000 Hz. Rung 4 conveys
    // half an information bit per carrier per symbol at its raw ceiling.
    const auto w = ceilings(phy::kWideOfdm, RungCode{4}, 0.0);
    const auto n = ceilings(phy::kNarrowOfdm, RungCode{4}, 0.0);
    CHECK(w && n);
    if (!w || !n) return;
    CHECK(w->occupied_hz == 2765.625 && n->occupied_hz == 492.1875);
    CHECK_NEAR(w->shannon_bps, 2765.625 * std::log2(1 + 3000 / 2765.625), 1e-9);
    CHECK_NEAR(n->shannon_bps, 492.1875 * std::log2(1 + 3000 / 492.1875), 1e-9);
    CHECK_NEAR(w->raw_bps, 59.0 * 0.5 * 48000 / 1152, 1e-9);
    CHECK_NEAR(n->raw_bps, 21.0 * 0.5 * 48000 / 2240, 1e-9);
    CHECK(!ceilings(phy::kWideOfdm, kNoRung, 0));
    CHECK(!ceilings(phy::kWideOfdm, RungCode{1}, 0));
    CHECK(!ceilings(phy::kWideOfdm, RungCode{4}, std::numeric_limits<double>::infinity()));
}

}  // namespace ultra::sweep
