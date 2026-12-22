// RxEvent::read_delay (rx.md, When the reads end, on the event): an event waits for every read run
// before it on its candidate, not for its own shape's alone, and the record limits no read.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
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

struct Reception {
    std::vector<RxEvent> events;
    std::size_t reads = 0;
};

constexpr std::size_t kPeriod = 480;  // one 10 ms card period

// The frame through receiver pushes of `push` samples.
Reception receive(const test::Transmission& sent, std::span<const RobustShape> shapes,
                  const Expectation& expected, std::size_t push = kPeriod) {
    const test::Heard heard = test::overTheAir(sent.audio, test::Air{.snr_db = 15.0, .seed = 91});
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
        const Reception got = receive(sent, *shapes, expected);
        CHECK(got.events.size() == 1);
        if (got.events.size() != 1) return;
        CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
        CHECK(got.events[0].read_delay == static_cast<SampleTime>(shapes->size()) * kRead);
        // The whole transmission in one push queues the same reads.
        const Reception whole = receive(sent, *shapes, expected, sent.audio.size() * 2);
        CHECK(whole.events.size() == 1);
        if (whole.events.size() != 1) return;
        CHECK(whole.events[0].read_delay == got.events[0].read_delay);
        // No frame decodes: the event says when the last shape's read ends, not the best one's.
        Expectation refusing = expected;
        refusing.accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
            return false;
        };
        const Reception refused = receive(sent, *shapes, refusing);
        CHECK(refused.events.size() == 1 && refused.reads == shapes->size());
        if (refused.events.size() != 1) return;
        CHECK(refused.events[0].kind == RxEventKind::FrameFailed);
        CHECK(refused.events[0].read_delay == static_cast<SampleTime>(shapes->size()) * kRead);
    }
}

// The burst reader takes the control frame's own samples for the burst's descriptor and members,
// and the control's read starts only once those reads have ended.
ULTRA_TEST(aControlUnderAnOfdmAnchorWaitsForTheOfdmReadsBeforeIt) {
    const test::Transmission sent = shortControl();
    const std::vector<RobustShape> shapes{test::kShortControl};
    std::vector<SampleTime> delays;
    for (const OfdmReadCosts ofdm :
         {OfdmReadCosts{}, OfdmReadCosts{.read = kOfdmRead, .reread = kOfdmReread}}) {
        Expectation expected = burst_test::expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
        expected.accepts = test::sentBlocks(sent.infos);
        expected.read_budget = budget(ofdm);
        const Reception got = receive(sent, shapes, expected);
        CHECK(got.events.size() == 1);
        if (got.events.size() != 1) return;
        CHECK(got.events[0].kind == RxEventKind::FrameDecoded);
        delays.push_back(got.events[0].read_delay);
    }
    std::printf("read delay: OFDM reads free %lld, the slowest station's %lld\n",
                static_cast<long long>(delays[0]), static_cast<long long>(delays[1]));
    CHECK(delays[0] == kRead);
    CHECK(delays[1] > kOfdmRead + kRead);  // several of them
}

// The same record without a budget does not exist: the event says nothing.
ULTRA_TEST(aStationWithoutCostsStatesNoDelay) {
    const test::Transmission sent = shortControl();
    const std::vector<RobustShape> shapes{test::kShortControl};
    const Reception got =
        receive(sent, shapes, {.accepts = test::sentBlocks(sent.infos), .known = {}});
    CHECK(got.events.size() == 1);
    for (const RxEvent& event : got.events)
        CHECK(event.kind == RxEventKind::FrameDecoded && event.read_delay == 0);
}

}  // namespace ultra::rx
