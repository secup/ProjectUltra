// The receiver holds its detector to the report bound only where a frame may come that ends before
// every rival is known: a short call's signature at 500 Hz, no frame of a call
// (docs/design/sync.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "fec/rs16.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

namespace {

constexpr SampleTime kPush = 1024;  // whole receiver steps

// How far decidedThrough stays behind the samples pushed under each expectation in turn; it never
// decreases.
std::vector<SampleTime> lagsUnder(RobustReceiver& receiver,
                                  const std::vector<Expectation>& expected) {
    std::vector<SampleTime> lags;
    const std::vector<float> quiet(static_cast<std::size_t>(kPush));
    std::vector<RxEvent> events;
    SampleTime heard = 0;
    SampleTime through = receiver.decidedThrough();
    for (const Expectation& next : expected) {
        receiver.setExpectation(next, heard);
        const SampleTime until = heard + 2 * receiver.longestReportLag();
        while (heard < until) {
            receiver.push(quiet, events);
            heard += kPush;
            CHECK(receiver.decidedThrough() >= through);
            through = receiver.decidedThrough();
        }
        lags.push_back(heard - through);
    }
    CHECK(events.empty());
    return lags;
}

}  // namespace

ULTRA_TEST(onlyAFrameThatEndsTooSoonHoldsTheReportBound) {
    constexpr RobustShape kCall{.modulation = Modulation::Spread, .code = fec::kCallSignatureCode};
    const std::vector<RobustShape> shapes{kCall, test::kShortControl, test::kHalfSlot};
    constexpr SampleTime kBound = 165'933;
    const Acceptance none = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
        return false;
    };
    const Expectation in_call{.accepts = none,
                              .known = {},
                              .controls = std::vector<fec::CodeSpec>{test::kShortControl.code}};
    Expectation called = in_call;
    called.known.push_back(
        {.code = kCall.code, .values = {0x12, 0x34, 0x56, 0x00}, .mask = {0xFF, 0xFF, 0xFF, 0x00}});
    RobustReceiver narrow(Band::Narrow, shapes, none, kBound);
    const std::vector<SampleTime> lags = lagsUnder(narrow, {called, in_call, called});
    CHECK(lags[0] == lags[2]);
    CHECK(lags[1] - lags[0] == narrow.longestReportLag() - kBound);
    CHECK(lags[1] > lags[0] + 40'000);
    // Frames 3 and 4 hold it at either code: a callee waits out a caller that missed frame 4, and
    // counts on the caller's verdict within the bound.
    for (const std::size_t air_bits : {std::size_t{224}, std::size_t{336}}) {
        const RobustShape reply{.modulation = Modulation::Spread,
                                .code = {.info_bits = 160, .air_bits = air_bits}};
        Expectation awaiting = in_call;
        awaiting.controls->push_back(reply.code);
        RobustReceiver caller(Band::Narrow, std::vector<RobustShape>{test::kShortControl, reply},
                              none, kBound);
        CHECK(lagsUnder(caller, {awaiting}).front() == lags[0]);
    }
    // The wide chirp's every rival is known within its call's bound.
    RobustReceiver wide(Band::Wide, shapes, none, 100'557);
    const std::vector<SampleTime> same = lagsUnder(wide, {called, in_call});
    CHECK(same[0] == same[1]);
}

}  // namespace ultra::rx
