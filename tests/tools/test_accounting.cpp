#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

ULTRA_TEST(recutAcrossHolesCountsEachFileByteOnce) {
    FileCoverage ack(rawStream(16));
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
    FileCoverage ack(rawStream(7));
    constexpr auto kMax = std::numeric_limits<std::size_t>::max();
    CHECK(!ack.acknowledge(kMax, 1));
    CHECK(!ack.acknowledge(1, kMax));
    CHECK(!ack.acknowledge(link::kFileHeaderBytes, 8));
    CHECK(!ack.acknowledge(0, 0));
    CHECK(!FileCoverage(rawStream(link::kMaxFileBytes + 1)).acknowledge(0, 1));
    CHECK(ack.covered() == 0);
    FileCoverage largest(rawStream(link::kMaxFileBytes));
    CHECK(largest.acknowledge(wire::kStreamLimit - 1, 1).has_value());
    CHECK(largest.covered() == 1);
}

ULTRA_TEST(theRawStreamExtendsPastTheAdvertisedSizeLimit) {
    // A seeded, incompressible 64 KiB file needs all its offsets past the 16-bit size hint.
    const auto file = callFile(65536, 1001, 0);
    const auto stream = encodedLayout(file, DataSetup::Full);
    CHECK(stream.header_bytes == link::kFileHeaderBytes);
    CHECK(stream.bytes() == file.size() + stream.header_bytes);
    FileCoverage ack(stream);
    CHECK(ack.acknowledge(stream.bytes() - 1, 1).has_value());
    CHECK(ack.holds(stream.bytes() - 1, 1));
    CHECK(!ack.acknowledge(stream.bytes(), 1));
}

ULTRA_TEST(aCompressedHeaderIsHeldButOnlyBodyBytesAreServed) {
    const std::vector<std::uint8_t> file(1024, 'A');
    const auto stream = encodedLayout(file, DataSetup::Full);
    CHECK(stream.header_bytes == link::kFileHeaderBytes + sizeof(std::uint32_t));
    CHECK(stream.bytes() < file.size());
    FileCoverage ack(stream);
    const auto header = stream.header_bytes;
    CHECK(ack.acknowledge(0, header - 1) == std::vector<FileRange>{});
    CHECK(!ack.holds(0, header));
    CHECK((ack.acknowledge(header - 1, 3) == std::vector<FileRange>{{0, 2}}));
    CHECK(ack.holds(0, header));
    CHECK((ack.acknowledge(0, stream.bytes()) ==
           std::vector<FileRange>{{2, stream.bytes() - header}}));
    CHECK(ack.holds(0, stream.bytes()) && ack.covered() == stream.bytes() - header);
    CHECK(!ack.acknowledge(stream.bytes() - 1, 2));
}

ULTRA_TEST(aShortCallsRangeIncludesItsCallsignButCreditsOnlyTheEncodedBody) {
    const std::vector<std::uint8_t> file(1024, 'x');
    const auto sent = encodedLayout(file, DataSetup::Short);
    const auto full = encodedLayout(file, DataSetup::Full);
    const auto lost = encodedLayout(file, DataSetup::Failed);
    CHECK(sent.item_bytes == full.item_bytes && full.item_bytes == lost.item_bytes);
    CHECK(sent.header_bytes == full.header_bytes && sent.header_bytes > link::kFileHeaderBytes);
    CHECK(lost.bytes() == 0 && full.bytes() == full.item_bytes);
    CHECK(!FileCoverage(lost).acknowledge(0, 1));
    CHECK(sent.bytes() == full.bytes() + link::kCallsignItemBytes);
    CHECK(sent.callsignBytes() == 18);
    FileCoverage held(sent);
    const auto body = sent.callsignBytes() + sent.header_bytes;
    CHECK(held.acknowledge(0, 12) == std::vector<FileRange>{});
    CHECK(!held.holds(0, sent.callsignBytes()));
    CHECK((held.acknowledge(9, body + 2 - 9) == std::vector<FileRange>{{0, 2}}));
    CHECK(held.holds(0, body) && held.covered() == 2);
    CHECK(held.acknowledge(0, sent.bytes()).has_value());
    CHECK(held.covered() == sent.item_bytes - sent.header_bytes);
    CHECK(!held.acknowledge(sent.bytes() - 1, 2));
}

ULTRA_TEST(theShortStreamMustFitItsCallsignEvenWhenSetupSizeSaturates) {
    const auto largest = link::kMaxFileBytes - link::kCallsignItemBytes;
    const auto fits = rawStream(largest, DataSetup::Short);
    CHECK(fits.valid() && fits.bytes() == wire::kStreamLimit);
    CHECK(!rawStream(largest + 1, DataSetup::Short).valid());
    CHECK(rawStream(largest + 1, DataSetup::Full).valid());
}

ULTRA_TEST(failureCostsItsEntireCallEvenWithNoConnect) {
    // Three 100-byte successes in 10 s each (transfers of 8, 5 and 3 s) and two failures in 20 s
    // and 50 s.
    const CallSample calls[]{
        {10, 2, 100, 8}, {10, 3, 100, 5}, {10, 4, 100, 3}, {20, 7, 0, {}}, {50, {}, 0, {}}};
    const auto s = summarize(calls);
    CHECK(s.has_value());
    if (!s) return;
    CHECK(s->failures == 2 && s->failed_s == 70);
    CHECK(s->mean_connect_s == 4);
    CHECK(s->transfer_bps == 150);  // 2400 bits over 16 s
    CHECK(s->per_seed.bps == 48);
    CHECK(s->per_airtime.bps == 24);
    // A draw with at most one success has probability .4^5 + 5 * .6 * .4^4.
    CHECK(s->per_seed.lower_bps == 16);
    CHECK(s->per_seed.upper_bps == 80);
    CHECK(s->per_airtime.lower_bps < s->per_seed.lower_bps);
    CHECK(s->per_airtime.upper_bps == 80);
}

ULTRA_TEST(noDeliveriesStillHaveAirtime) {
    std::array<CallSample, 5> calls;
    calls.fill({15, {}, 0, {}});
    const auto s = summarize(calls);
    CHECK(s.has_value());
    if (!s) return;
    CHECK(!s->mean_connect_s && !s->transfer_bps && s->failed_s == 75 &&
          s->failures == calls.size());
    CHECK(s->per_seed.bps == 0 && s->per_airtime.bps == 0);
    CHECK(s->per_seed.upper_bps == 0 && s->per_airtime.upper_bps == 0);
    CHECK(!summarize({}));
    CHECK(!summarize(std::span(calls).first(1)));
    calls[0] = {15, 2, 1, 5};  // the control: each case below breaks one thing of it
    const auto control = summarize(calls);
    CHECK(control && control->transfer_bps == 1.6);
    calls[0] = {15, {}, 1, 5};  // a delivery without a connection
    CHECK(!summarize(calls));
    calls[0] = {15, 16, 1, 5};  // connected after the call ended
    CHECK(!summarize(calls));
    calls[0] = {15, 10, 1, 5};  // its transfer ends exactly at the call's end
    CHECK(summarize(calls).has_value());
    calls[0] = {15, 11, 1, 5};  // its transfer ends after the call did
    CHECK(!summarize(calls));
    calls[0] = {15, 2, 1, {}};  // a delivery without its transfer span
    CHECK(!summarize(calls));
    calls[0] = {15, 2, 0, 5};  // a transfer span without a delivery
    CHECK(!summarize(calls));
    calls[0] = {15, 2, 1, 0};
    CHECK(!summarize(calls));
    calls[0] = {15, 2, 1, 16};  // longer than the call
    CHECK(!summarize(calls));
    calls[0] = {0, {}, 0, {}};
    CHECK(!summarize(calls));
    calls[0] = {std::numeric_limits<double>::quiet_NaN(), {}, 0, {}};
    CHECK(!summarize(calls));
}

ULTRA_TEST(aFixedRobustStartUsesTheActualFrameTimeAndTheWideChannel) {
    const auto channel = ceilings(Band::Wide, kNoRung, 0.0);
    CHECK(channel.has_value());
    if (!channel) return;
    // One 480-bit block. The two spread slots include pilots. The eight DQPSK
    // carriers send 1920 coded bits in 120 symbols, preceded by one reference.
    const auto check = [&](RungCode rung, double seconds) {
        const auto limits = ceilings(Band::Wide, rung, 0.0);
        CHECK(limits && limits->raw_bps);
        if (!limits || !limits->raw_bps) return;
        CHECK(limits->occupied_hz == channel->occupied_hz);
        CHECK(limits->shannon_bps == channel->shannon_bps);
        CHECK_NEAR(*limits->raw_bps, 480.0 / seconds, 1e-9);
    };
    check(RungCode{1}, 10.24);
    check(RungCode{2}, 5.12);
    check(RungCode{3}, 121.0 * 1024 / 48000);
}

// At 500 Hz the spread rungs start calls too, slower than wideband's; there is no DQPSK rung.
ULTRA_TEST(aNarrowRobustStartHasItsBandsCeilings) {
    const auto picked = ceilings(Band::Narrow, kNoRung, 0.0);
    CHECK(picked && !ceilings(Band::Narrow, RungCode{3}, 0.0));
    for (const RungCode rung : {RungCode{1}, RungCode{2}}) {
        const auto narrow = ceilings(Band::Narrow, rung, 0.0);
        const auto wide = ceilings(Band::Wide, rung, 0.0);
        CHECK(narrow && wide && narrow->raw_bps && wide->raw_bps);
        if (!narrow || !wide || !narrow->raw_bps || !wide->raw_bps || !picked) continue;
        CHECK(*narrow->raw_bps < *wide->raw_bps && *narrow->raw_bps < narrow->shannon_bps);
        CHECK(narrow->occupied_hz == picked->occupied_hz);
    }
}

ULTRA_TEST(ofdmCeilingsUseTheOccupiedBandAndPrefix) {
    // At 0 dB the signal equals the noise in 3000 Hz. Rung 4 conveys
    // half an information bit per carrier per symbol at its raw ceiling.
    CHECK(!ceilings(Band::Wide, RungCode{kMaxRungCode}, 0));
    CHECK(!ceilings(Band::Wide, RungCode{4}, std::numeric_limits<double>::infinity()));
    const auto w = ceilings(Band::Wide, RungCode{4}, 0.0);
    const auto n = ceilings(Band::Narrow, RungCode{4}, 0.0);
    const auto picked = ceilings(Band::Wide, kNoRung, 0.0);
    CHECK(w && n && picked);
    if (!w || !n || !picked) return;
    CHECK(w->occupied_hz == 2765.625 && n->occupied_hz == 492.1875);
    CHECK_NEAR(w->shannon_bps, 2765.625 * std::log2(1 + 3000 / 2765.625), 1e-9);
    CHECK_NEAR(n->shannon_bps, 492.1875 * std::log2(1 + 3000 / 492.1875), 1e-9);
    // The answerer's pick (--rung auto): the band's ceilings, no first rung's raw rate.
    CHECK(!picked->raw_bps && picked->shannon_bps == w->shannon_bps &&
          picked->occupied_hz == w->occupied_hz);
    const std::optional<double> w_raw = w->raw_bps;
    const std::optional<double> n_raw = n->raw_bps;
    CHECK(w_raw && n_raw);
    if (!w_raw || !n_raw) return;
    CHECK_NEAR(*w_raw, 59.0 * 0.5 * 48000 / 1152, 1e-9);
    CHECK_NEAR(*n_raw, 21.0 * 0.5 * 48000 / 2240, 1e-9);
}

}  // namespace ultra::sweep
