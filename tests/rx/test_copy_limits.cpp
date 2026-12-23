// When a held OFDM copy may not be used: its frame was re-cut on a robust rung. And the
// slowest station's one decode of a burst's last slot reads it (docs/design/rx.md, An OFDM member's
// copies).
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/prior_pool.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr std::size_t kMembers = 3;
constexpr double kDialHz = 7.3;
constexpr double kUnderDb = 4.0;  // rung 5 on AWGN, below its decode threshold
constexpr RobustShape kRobustData = robustDataShape(*rungOfCode(RungCode{2}));
constexpr std::array kWithData{test::kShortControl, kRobustData};

// The slowest station's OFDM costs (engine's kSlowestStationDecodeCosts).
constexpr ReadBudget kSlowest{
    .decode_bound = 18'144, .ofdm = {.read = 18'144, .reread = 19'152}, .robust = {}};

void append(std::vector<float>& audio, const test::Heard& heard) {
    audio.insert(audio.end(), heard.audio.begin(), heard.audio.end());
    audio.resize(audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
}

// The members of a burst that fails, then of its resend with the descriptor lost; `robust`, a
// robust DATA burst decoded between them. The decodes of the resend.
std::size_t decodedOnReturn(bool robust, std::uint64_t seed) {
    auto sent = render(phy::kWideOfdm, kOrder, kMembers);
    test::Transmission between;
    test::appendMarkedBurst(between, kRobustData, 1.0,
                            {test::randomInfo(kRobustData.code.info_bits / 8, seed)}, kOrder);
    std::vector<float> audio;
    append(audio, test::overTheAir(sent.audio,
                                   {.snr_db = kUnderDb, .dial_offset_hz = kDialHz, .seed = seed}));
    if (robust)
        append(audio, test::overTheAir(between.audio,
                                       {.snr_db = 10.0, .dial_offset_hz = kDialHz, .seed = seed}));
    std::ranges::fill(
        std::span(sent.audio).subspan(sent.descriptor, sent.boundaries.front() - sent.descriptor),
        0.0F);
    append(audio,
           test::overTheAir(sent.audio,
                            {.snr_db = kUnderDb, .dial_offset_hz = kDialHz, .seed = seed + 100}));

    auto expected = expect(phy::kWideOfdm, kOrder, kMembers);
    expected.accepts = test::sentBlocks(between.infos);
    expected.other_bursts.push_back({.member = kRobustData, .members = 1});
    RobustReceiver receiver(sync::kWideChirp, kWithData, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(audio, events);
    receiver.finish(events);
    std::size_t decoded = 0;
    std::size_t robust_decoded = 0;
    for (const RxEvent& event : events) {
        if (event.kind != RxEventKind::FrameDecoded) continue;
        const bool data = event.modulation == kRobustData.modulation;
        robust_decoded += data ? 1 : 0;
        decoded += data ? 0 : 1;
        if (!data) CHECK(event.copies == 2);
    }
    CHECK(robust_decoded == (robust ? 1 : 0));
    return decoded;
}

// A tail of one frame sent twice, under the frame's threshold alone: what its second slot did.
struct Tail {
    bool joined = false;
    std::size_t attempts = 0;
};

Tail hearTail(std::optional<ReadBudget> budget, std::uint64_t seed) {
    const auto& g = phy::kWideOfdm;
    const auto sent = render(g, kOrder, 2, {.distinct = 1});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = kUnderDb, .dial_offset_hz = kDialHz, .seed = seed});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const auto pool = std::make_shared<PriorPool>(PriorPath{{1}, {2}, g.carriers});
    const auto decoder =
        prepareOfdmBurst(expect(g, kOrder, 2).ofdm_burst, sync::ofdmChirp(g), pool, budget);
    CHECK(decoder != nullptr);
    if (!decoder) return {};
    const sync::ChirpDetection chirp{.start = static_cast<SampleTime>(sent.anchor + heard.delay),
                                     .start_fraction = 0.0,
                                     .cfo_hz = kDialHz,
                                     .strength = 1.0,
                                     .order = kOrder};
    OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp}, {}, filter.delaySamples());
    Tail tail;
    while (auto event = reader.next(analytic, 0, true))
        tail = {.joined = event->copies == 2, .attempts = reader.lastAttempts()};
    return tail;
}

}  // namespace

// DATA heard on a robust rung re-cut every frame: the OFDM frames that come back are new ones, and
// with their descriptor lost no epoch says so. Without it the resend is the same frames.
ULTRA_TEST(aRobustDataFrameEndsTheOfdmCopies) {
    CHECK(decodedOnReturn(false, 52021) == kMembers);
    CHECK(decodedOnReturn(true, 52021) == 0);
}

// The slowest station answers a read after the burst's last sample, so a tail's last slot has time
// for one decode: it takes the frame's copies together, where a faster station tries it alone
// first.
ULTRA_TEST(theSlowestStationsOneDecodeJoinsATail) {
    for (std::uint64_t seed = 52021; seed <= 52023; ++seed) {
        CHECK(hearTail(std::nullopt, seed).joined);
        const Tail slow = hearTail(kSlowest, seed);
        CHECK(slow.joined);
        CHECK(slow.attempts == 1);
    }
}

}  // namespace ultra::rx::burst_test
