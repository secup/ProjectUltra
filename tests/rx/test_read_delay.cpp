// RxEvent::read_delay (rx.md, When the reads end, on the event): an event waits for every read run
// before it on its candidate, not for its own shape's alone, and the record limits no read.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr SampleTime kRead = 13'838;      // a spread read
constexpr SampleTime kOfdmRead = 18'144;  // an OFDM read, and the decode bound
constexpr SampleTime kOfdmReread = 19'152;

ReadBudget budget(OfdmReadCosts ofdm) {
    return {.decode_bound = kOfdmRead,
            .ofdm = ofdm,
            .robust = sameForEveryModem({.read = kRead, .pass = 785})};
}

test::Transmission shortControl() {
    test::Transmission sent;
    test::appendFrame(sent, test::kShortControl.modulation, test::kShortControl.code, 1.0, 90);
    sent.audio.resize(sent.audio.size() + 96'000, 0.0F);
    return sent;
}

// Frames 3 and 4 of the short call, at the two codes a station lists.
constexpr std::array<RobustShape, 2> kSetupFrames{
    {{.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 224}},
     {.modulation = Modulation::Spread, .code = {.info_bits = 160, .air_bits = 336}}}};

std::vector<fec::CodeSpec> ordinaryControls() {
    return {test::kShortControl.code, test::kLongControl.code};
}

struct Reception {
    std::vector<RxEvent> events;
    std::size_t reads = 0;
};

constexpr std::size_t kPeriod = 480;  // one 10 ms card period

// The frame through receiver pushes of `push` samples.
Reception receive(const std::vector<float>& sent, std::span<const RobustShape> shapes,
                  const Expectation& expected, std::size_t push = kPeriod) {
    const test::Heard heard = test::overTheAir(sent, test::Air{.snr_db = 15.0, .seed = 91});
    RobustReceiver receiver(sync::kWideChirp, shapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    Reception out;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size(); at += push) {
        receiver.push(audio.subspan(at, std::min(push, audio.size() - at)), out.events);
        out.reads += receiver.work().reads;
    }
    return out;
}

}  // namespace

ULTRA_TEST(aFrameOfTheSecondOfTwoShapesWaitsForBothReads) {
    constexpr RobustShape kOther{.modulation = Modulation::Spread,
                                 .code = {.info_bits = 320, .air_bits = 672}};
    CHECK(frameSamples(kOther) == frameSamples(test::kShortControl));
    const test::Transmission sent = shortControl();
    const std::vector<RobustShape> alone{test::kShortControl};
    const std::vector<RobustShape> second{kOther, test::kShortControl};
    for (const auto* shapes : {&alone, &second}) {
        const Expectation expected{
            .accepts = test::sentBlocks(sent.infos), .known = {}, .read_budget = budget({})};
        const Reception got = receive(sent.audio, *shapes, expected);
        CHECK(got.events.size() == 1);
        if (got.events.size() != 1) return;
        CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
        CHECK(got.events[0].read_delay == static_cast<SampleTime>(shapes->size()) * kRead);
        // The whole transmission in one push queues the same reads.
        const Reception whole = receive(sent.audio, *shapes, expected, sent.audio.size() * 2);
        CHECK(whole.events.size() == 1);
        if (whole.events.size() != 1) return;
        CHECK(whole.events[0].read_delay == got.events[0].read_delay);
        // No frame decodes: the event says when the last shape's read ends, not the best one's.
        Expectation refusing = expected;
        refusing.accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
            return false;
        };
        const Reception refused = receive(sent.audio, *shapes, refusing);
        CHECK(refused.events.size() == 1 && refused.reads == shapes->size());
        if (refused.events.size() != 1) return;
        CHECK(refused.events[0].kind == RxEventKind::FrameFailed);
        CHECK(refused.events[0].read_delay == static_cast<SampleTime>(shapes->size()) * kRead);
    }
}

// The burst reader takes the control frame's own samples for the burst's descriptor and members,
// and the control's read starts only once those reads have ended. Their further reads leave it the
// time to end within the decode bound.
ULTRA_TEST(aControlUnderAnOfdmAnchorWaitsForTheOfdmReadsBeforeIt) {
    const test::Transmission sent = shortControl();
    // The station's list: the short call's frames too, which no exchange here awaits.
    std::vector<RobustShape> shapes(kSetupFrames.begin(), kSetupFrames.end());
    std::ranges::copy(test::kControlShapes, std::back_inserter(shapes));
    std::vector<SampleTime> delays;
    for (const OfdmReadCosts ofdm :
         {OfdmReadCosts{}, OfdmReadCosts{.read = kOfdmRead, .reread = kOfdmReread}}) {
        Expectation expected = burst_test::expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
        expected.accepts = test::sentBlocks(sent.infos);
        expected.read_budget = budget(ofdm);
        expected.controls = ordinaryControls();
        const Reception got = receive(sent.audio, shapes, expected);
        CHECK(got.events.size() == 1 && got.reads == 1);
        if (got.events.size() != 1) return;
        CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
        delays.push_back(got.events[0].read_delay);
    }
    std::printf("read delay: OFDM reads free %lld, the slowest station's %lld\n",
                static_cast<long long>(delays[0]), static_cast<long long>(delays[1]));
    CHECK(delays[0] == kRead);
    // Two primaries end before it: it waits for the second's, and still ends within the bound.
    CHECK(delays[1] > kRead && delays[1] <= kOfdmRead);
}

// A lost descriptor opens the chirp to the robust DATA frames too: the passes of one that ends
// before the control give way to it as the members' further reads do.
ULTRA_TEST(aControlUnderAnOfdmAnchorDoesNotWaitForARobustFramesPasses) {
    const test::Transmission sent = shortControl();
    std::vector<RobustShape> shapes(test::kControlShapes.begin(), test::kControlShapes.end());
    Expectation expected = burst_test::expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
    expected.accepts = test::sentBlocks(sent.infos);
    expected.controls = ordinaryControls();
    for (const RungCode rung : kRobustRungCodes) {
        shapes.push_back(robustDataShape(*rungOfCode(rung)));
        expected.other_bursts.push_back({.member = shapes.back(), .members = 4});
    }
    // The slowest station's rows: the differential modem's read, then the spread modem's.
    expected.read_budget =
        ReadBudget{.decode_bound = kOfdmRead,
                   .ofdm = {.read = kOfdmRead, .reread = kOfdmReread},
                   .robust = {{{.read = 2'816, .pass = 963}, {.read = kRead, .pass = 785}}}};
    const Reception got = receive(sent.audio, shapes, expected);
    CHECK(got.events.size() == 1);
    if (got.events.size() != 1) return;
    CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
    std::printf("read delay with the robust DATA frames read: %lld\n",
                static_cast<long long>(got.events[0].read_delay));
    CHECK(got.reads > 1);
    CHECK(got.events[0].read_delay <= kOfdmRead);
}

// A setup frame is read where the expectation lists its code, and only there: at the first of its
// two codes the other is not tried.
ULTRA_TEST(aSetupFrameIsReadOnlyWhereItsCodeIsListed) {
    const RobustShape& awaited = kSetupFrames.front();
    test::Transmission sent;
    test::appendFrame(sent, awaited.modulation, awaited.code, 1.0, 90);
    sent.audio.resize(sent.audio.size() + 96'000, 0.0F);
    Expectation expected{
        .accepts = test::sentBlocks(sent.infos), .known = {}, .read_budget = budget({})};
    expected.controls = ordinaryControls();
    CHECK(receive(sent.audio, kSetupFrames, expected).reads == 0);
    expected.controls->push_back(awaited.code);
    const Reception got = receive(sent.audio, kSetupFrames, expected);
    CHECK(got.reads == 1 && got.events.size() == 1);
    if (got.events.size() == 1) CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
}

// The reservation ends with the robust hypothesis: once the descriptor has decoded, members cut
// after a few symbols get every re-read they get at a receiver with no control frame to expect.
ULTRA_TEST(aDecodedDescriptorsMembersKeepTheirRereads) {
    constexpr std::size_t kMembers = 4;
    auto sent = burst_test::render(phy::kWideOfdm, sync::ChirpOrder::UpDown, kMembers);
    for (std::size_t k = 0; k < kMembers; ++k)
        std::fill(
            sent.audio.begin() + static_cast<std::ptrdiff_t>(
                                     sent.boundaries[k] + 6 * phy::symbolSamples(phy::kWideOfdm)),
            sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.boundaries[k + 1]), 0.0F);
    sent.audio.resize(sent.audio.size() + 96'000, 0.0F);
    Expectation expected = burst_test::expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, kMembers);
    expected.read_budget = budget({.read = kOfdmRead, .reread = kOfdmReread});
    const std::vector<RobustShape> control{test::kShortControl};
    const std::vector<RobustShape> data_only{robustDataShape(*rungOfCode(RungCode{2}))};
    const Reception with = receive(sent.audio, control, expected);
    const Reception without = receive(sent.audio, data_only, expected);
    const auto rereads = [](const Reception& heard) {
        return std::ranges::count_if(
            heard.events, [](const RxEvent& event) { return event.evidence.reread_attempted; });
    };
    CHECK(with.events.size() == kMembers + 1 && without.events.size() == kMembers + 1);
    if (with.events.empty()) return;
    CHECK(with.events.front().kind == RxEventKind::DescriptorDecoded);
    std::printf("re-reads: %td with a control expected, %td without\n", rereads(with),
                rereads(without));
    // The chirp is reported late, so the first member's gives way to the members' own first reads.
    CHECK(rereads(with) == 3 && rereads(without) == 3);
    CHECK(with.reads == without.reads);
}

// Reads that cost nothing delay nothing: the reservation then refuses none.
ULTRA_TEST(aControlUnderAnOfdmAnchorChangesNoFreeRead) {
    const test::Transmission sent = shortControl();
    const std::vector<RobustShape> shapes{test::kShortControl};
    Expectation expected = burst_test::expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
    expected.accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; };
    const Reception unbounded = receive(sent.audio, shapes, expected);
    expected.read_budget = {.decode_bound = kOfdmRead};
    const Reception free = receive(sent.audio, shapes, expected);
    CHECK(!free.events.empty() && free.events.size() == unbounded.events.size());
    if (free.events.size() != unbounded.events.size()) return;
    for (std::size_t k = 0; k < free.events.size(); ++k) {
        CHECK(free.events[k].kind == unbounded.events[k].kind);
        CHECK(free.events[k].evidence.reread_attempted ==
              unbounded.events[k].evidence.reread_attempted);
    }
}

// The same record without a budget does not exist: the event says nothing.
ULTRA_TEST(aStationWithoutCostsStatesNoDelay) {
    const test::Transmission sent = shortControl();
    const std::vector<RobustShape> shapes{test::kShortControl};
    const Reception got =
        receive(sent.audio, shapes, {.accepts = test::sentBlocks(sent.infos), .known = {}});
    CHECK(got.events.size() == 1);
    for (const RxEvent& event : got.events)
        CHECK(event.kind == RxEventKind::FrameDecoded && event.read_delay == 0);
}

}  // namespace ultra::rx
