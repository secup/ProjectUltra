// An anchored burst's place against its reader's window (docs/design/sync.md, The burst's place).
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/card.hpp"

namespace ultra::rx {

// A burst found `late` samples after its place keeps the chirp's while the window it is read with
// absorbs that, and starts at its first arrival past it: the nominal stride's 24 samples, a
// tracked clock's 16.
ULTRA_TEST(aBurstMovesOnlyPastTheAdvanceItIsReadWith) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = burst_test::render(g, order, 2);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 30.0, .dial_offset_hz = 7.3, .seed = 52011});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const auto decoder =
        prepareOfdmBurst(burst_test::expect(g, order, 2).ofdm_burst, sync::ofdmChirp(g));
    CHECK(decoder != nullptr);
    if (!decoder) return;
    const auto truth = static_cast<SampleTime>(sent.anchor) + static_cast<SampleTime>(heard.delay);
    const auto start_of = [&](SampleTime late, bool significant) {
        const sync::ChirpDetection chirp{.start = truth + late,
                                         .start_fraction = 0.0,
                                         .cfo_hz = 7.3,
                                         .strength = 1.0,
                                         .order = order};
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp},
                               {.ratio = 1.0, .significant = significant}, filter.delaySamples());
        const auto event = reader.next(analytic, 0, true);
        CHECK(event && event->kind == RxEventKind::DescriptorDecoded);
        return event ? event->evidence.start - truth : late;
    };
    for (const bool significant : {false, true}) {
        const auto advance = static_cast<SampleTime>(significant ? phy::centredAdvance(g)
                                                                 : phy::defaultOfdmAdvance(g));
        for (const SampleTime late : {SampleTime{0}, advance - 1, advance})
            CHECK(start_of(late, significant) == late);
        for (const SampleTime late : {advance + 1, SampleTime{48}, SampleTime{96}})
            CHECK(start_of(late, significant) == 0);
    }
}

// A full window through cards 100 ppm apart, the call's clock unmeasured: every member decodes,
// where the nominal places put the last 80 samples off. Its events keep the nominal clock.
ULTRA_TEST(anUnmeasuredClocksBurstIsReadWhereItsFramesLie) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    constexpr std::size_t kMembers = 13;
    const auto sent = burst_test::render(g, order, kMembers);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52012});
    const auto decoder =
        prepareOfdmBurst(burst_test::expect(g, order, kMembers).ofdm_burst, sync::ofdmChirp(g));
    CHECK(decoder != nullptr);
    if (!decoder) return;
    for (const double ratio : {1.0 - 100e-6, 1.0 + 100e-6}) {
        std::vector<float> card;
        dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard.audio, card);
        std::vector<dsp::Complex> analytic(card.size());
        dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
        filter.process(card, analytic);
        const double start = static_cast<double>(sent.anchor + heard.delay) * ratio;
        const sync::ChirpDetection chirp{.start = static_cast<SampleTime>(std::lround(start)),
                                         .start_fraction = 0.0,
                                         .cfo_hz = 7.3,
                                         .strength = 1.0,
                                         .order = order};
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp}, {}, filter.delaySamples());
        std::size_t decoded = 0;
        while (const auto event = reader.next(analytic, 0, true)) {
            decoded += event->kind == RxEventKind::FrameDecoded ? 1U : 0U;
            CHECK(event->evidence.clock_ratio == 1.0);
            CHECK(event->evidence.start == chirp.start);
        }
        CHECK(decoded == kMembers);
    }
}

namespace {

constexpr std::size_t kWindow = 13;

// A burst of `members` whose last one fails at the chirp's CFO and at its LTS's own, three eighths
// of a turn per symbol away: another call's DATA, so both reads are wanted. The receiver's card
// runs at `ratio` of the sender's.
struct LastRefused {
    std::vector<float> audio;
    sync::ChirpDetection chirp;
};

LastRefused lastRefused(std::size_t members, bool descriptor, double ratio) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    auto sent = burst_test::render(g, order, members);
    if (!descriptor)
        std::fill(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.descriptor),
                  sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.boundaries.front()), 0.0F);
    auto path = test::Air{.snr_db = 30.0, .dial_offset_hz = 7.3, .seed = 52013};
    auto heard = test::overTheAir(sent.audio, path);
    path.dial_offset_hz += 3.0 * kSampleRateHz / (8.0 * static_cast<double>(phy::symbolSamples(g)));
    const auto other = burst_test::render(g, order, members,
                                          {.data_key = burst_test::keyFor(burst_test::kCall + 1)});
    const auto shifted = test::overTheAir(other.audio, path);
    const auto last = static_cast<std::ptrdiff_t>(sent.boundaries[members - 1] + heard.delay);
    std::copy(shifted.audio.begin() + last, shifted.audio.end(), heard.audio.begin() + last);
    LastRefused out;
    dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard.audio, out.audio);
    const double start = static_cast<double>(sent.anchor + heard.delay) * ratio;
    out.chirp = {.start = static_cast<SampleTime>(std::lround(start)),
                 .start_fraction = 0.0,
                 .cfo_hz = 7.3,
                 .strength = 1.0,
                 .order = order};
    return out;
}

// The last member's reads, each 1000 samples of a budget of `bound`, the audio streamed. The soft
// re-read never fits the budget, though a member's reads do fit its airtime (prepareOfdmBurst).
std::size_t lastMembersReads(const LastRefused& burst, SampleTime bound) {
    const auto& g = phy::kWideOfdm;
    std::vector<dsp::Complex> analytic(burst.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(burst.audio, analytic);
    const auto expected = burst_test::expect(g, burst.chirp.order, kWindow).ofdm_burst;
    const ReadBudget budget{.decode_bound = bound, .ofdm = {.read = 1000, .reread = 50'000}};
    const auto decoder = prepareOfdmBurst(expected, sync::ofdmChirp(g), nullptr, budget);
    CHECK(decoder != nullptr);
    if (!decoder) return 0;
    OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = burst.chirp}, {}, filter.delaySamples(),
                           std::make_shared<ReadLedger>());
    for (std::size_t end = 0; end < analytic.size() && !reader.done();) {
        end = std::min<std::size_t>(end + RobustReceiver::kStepSamples, analytic.size());
        while (reader.next(std::span(analytic).first(end), 0, false)) {
        }
    }
    CHECK(reader.done());
    return reader.lastAttempts();
}

}  // namespace

// The answer's time is fixed by the burst's nominal end. A slow sender's last member arrives after
// it, 40-90 samples here, and its reads have that much less; a fast sender's have no more.
ULTRA_TEST(aLateLastMemberLeavesItsReadsLessTime) {
    struct Case {
        std::size_t members;
        bool descriptor;
    };
    for (const Case c : {Case{kWindow, true}, Case{8, true}, Case{kWindow, false}}) {
        const auto slow = lastRefused(c.members, c.descriptor, 1.0 + 100e-6);
        CHECK(lastMembersReads(slow, 2030) == 1);
        CHECK(lastMembersReads(slow, 2120) == 2);
        for (const double ratio : {1.0 - 100e-6, 1.0}) {
            const auto prompt = lastRefused(c.members, c.descriptor, ratio);
            CHECK(lastMembersReads(prompt, 2030) == 2);
            CHECK(lastMembersReads(prompt, 1999) == 1);
        }
    }
}

}  // namespace ultra::rx
