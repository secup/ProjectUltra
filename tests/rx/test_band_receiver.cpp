// A receiver on two bands (docs/design/rx.md, Two bands): each caller is read on its own band, a
// band followed is the only one heard, and the stream's places hold across it.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/band_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_lag.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

// Rung 2's frame, which both bands carry in their own symbols.
RobustShape frameShape() {
    return robustDataShape(*rungOfCode(RungCode{2}));
}

std::vector<BandListening> bothBands() {
    return {{.band = Band::Wide, .shapes = {frameShape()}},
            {.band = Band::Narrow, .shapes = {frameShape()}}};
}

// One frame on each of `bands` in turn, two seconds before each and after the last.
test::Transmission framesOn(std::span<const Band> bands) {
    test::Transmission sent;
    for (std::size_t k = 0; k < bands.size(); ++k)
        test::appendMarkedBurst(sent, frameShape(), 2.0,
                                {test::randomInfo(frameShape().code.info_bits / 8,
                                                  300 + static_cast<std::uint64_t>(k))},
                                tx::RobustAnchor{.band = bands[k]});
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

// Pushed in pieces of 1000 samples: every event, decidedThrough checked never to go back.
void hear(BandReceiver& receiver, std::span<const float> audio, std::vector<RxEvent>& events) {
    SampleTime decided = receiver.decidedThrough();
    for (std::size_t at = 0; at < audio.size(); at += 1000) {
        receiver.push(audio.subspan(at, std::min<std::size_t>(1000, audio.size() - at)), events);
        CHECK(receiver.decidedThrough() >= decided);
        decided = receiver.decidedThrough();
    }
}

// Whether `event` is frame k decoded on `band`, at its place in what was heard.
struct Frames {
    const test::Transmission& sent;
    std::size_t delay;

    bool holds(const RxEvent& event, std::size_t k, Band band) const {
        const auto start = static_cast<double>(sent.frame_starts[k] + delay);
        return event.kind == RxEventKind::FrameDecoded && event.info == sent.infos[k] &&
               event.evidence.band == band &&
               std::abs(static_cast<double>(event.evidence.start) - start) < 100.0;
    }
};

}  // namespace

// With no band followed, a caller on either is read, once, on its own band and at its own place.
ULTRA_TEST(aCallerIsReadOnItsOwnBand) {
    const std::array bands{Band::Narrow, Band::Wide, Band::Narrow};
    const test::Transmission sent = framesOn(bands);
    const test::Heard heard = test::overTheAir(sent.audio, {.snr_db = 0.0, .seed = 5});
    const Frames frames{.sent = sent, .delay = heard.delay};
    BandReceiver receiver(bothBands(), test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    hear(receiver, heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == bands.size());
    for (std::size_t k = 0; k < std::min(events.size(), bands.size()); ++k)
        CHECK(frames.holds(events[k], k, bands[k]));
}

// Following a band, the other's frames give no event, one under way when the call is made included;
// followed no more, both are read again, at their places in the stream.
ULTRA_TEST(aBandFollowedIsTheOnlyOneHeard) {
    const std::array bands{Band::Wide, Band::Narrow, Band::Wide, Band::Wide, Band::Narrow};
    const test::Transmission sent = framesOn(bands);
    const test::Heard heard = test::overTheAir(sent.audio, {.snr_db = 0.0, .seed = 6});
    const Frames frames{.sent = sent, .delay = heard.delay};
    BandReceiver receiver(bothBands(), test::sentBlocks(sent.infos));
    const std::span<const float> audio(heard.audio);
    // The call is made half through the first frame, and over before the fourth.
    const std::size_t made = (sent.frame_starts[0] + sent.frame_starts[1]) / 2;
    const std::size_t over = sent.frame_starts[3] - 24'000;
    std::vector<RxEvent> events;
    hear(receiver, audio.first(made), events);
    receiver.follow(Band::Narrow);
    hear(receiver, audio.subspan(made, over - made), events);
    CHECK(events.size() == 1 && frames.holds(events[0], 1, Band::Narrow));
    receiver.follow(std::nullopt);
    events.clear();
    hear(receiver, audio.subspan(over), events);
    receiver.finish(events);
    CHECK(events.size() == 2 && frames.holds(events[0], 3, Band::Wide) &&
          frames.holds(events[1], 4, Band::Narrow));
}

// A band left out for a moment, a frame of its own under way, does not give that frame when it is
// heard again: no event starts before what was already said to be decided. The next frame is read.
ULTRA_TEST(aFrameUnderWayWhenItsBandIsLeftIsGone) {
    const std::array bands{Band::Narrow, Band::Narrow};
    const test::Transmission sent = framesOn(bands);
    const test::Heard heard = test::overTheAir(sent.audio, {.snr_db = 20.0, .seed = 8});
    const Frames frames{.sent = sent, .delay = heard.delay};
    const std::span<const float> audio(heard.audio);
    const std::size_t left = sent.frame_starts[0] + 7 * static_cast<std::size_t>(kSampleRateHz);
    for (const std::size_t away : {std::size_t{1}, std::size_t{4800}}) {
        BandReceiver receiver(bothBands(), test::sentBlocks(sent.infos));
        std::vector<RxEvent> events;
        CHECK(!receiver.frameUnderWay());
        hear(receiver, audio.first(left), events);
        CHECK(receiver.frameUnderWay());
        receiver.follow(Band::Wide);
        CHECK(!receiver.frameUnderWay());
        hear(receiver, audio.subspan(left, away), events);
        receiver.follow(std::nullopt);
        CHECK(events.empty() && !receiver.frameUnderWay());
        const std::size_t back = left + away + 480;
        hear(receiver, audio.subspan(left + away, 480), events);
        CHECK(events.empty() && !receiver.frameUnderWay());
        const SampleTime decided = receiver.decidedThrough();
        hear(receiver, audio.subspan(back), events);
        receiver.finish(events);
        CHECK(events.size() == 1 && frames.holds(events[0], 1, Band::Narrow));
        CHECK(!receiver.frameUnderWay());
        for (const RxEvent& event : events)
            CHECK(event.evidence.start >= decided);
    }
}

// A receiver of one band is a RobustReceiver: the same events, and always that band's call.
ULTRA_TEST(aReceiverOfOneBandFollowsIt) {
    const std::array bands{Band::Wide, Band::Wide};
    const test::Transmission sent = framesOn(bands);
    const test::Heard heard = test::overTheAir(sent.audio, {.snr_db = -8.0, .seed = 7});
    const std::vector<RobustShape> shapes{frameShape()};
    RobustReceiver plain(Band::Wide, shapes, test::sentBlocks(sent.infos), std::nullopt,
                         sync::kWideShortChirp);
    std::vector<RxEvent> expected;
    plain.push(heard.audio, expected);
    plain.finish(expected);
    const std::vector<BandListening> one{{.band = Band::Wide, .shapes = shapes}};
    BandReceiver receiver(one, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    hear(receiver, heard.audio, events);
    CHECK(receiver.clockRatio() == plain.clockRatio());
    receiver.finish(events);
    CHECK(events.size() == 2 &&
          std::ranges::equal(events, expected, [](const RxEvent& a, const RxEvent& b) {
              return a.kind == b.kind && a.info == b.info && a.evidence.start == b.evidence.start &&
                     a.evidence.carrier_snr_db == b.evidence.carrier_snr_db;
          }));
    CHECK(receiver.decisionLag() == plain.decisionLag());
    CHECK(receiver.longestReportLag() == plain.longestReportLag());
}

// A frame is under way from its chirp to its event, with no moment between: the detector's wait for
// rivals, the step that takes the chirp and the decode all count. It starts long before the
// detector would report the chirp.
ULTRA_TEST(aFrameIsUnderWayFromItsChirpToItsEvent) {
    const std::array bands{Band::Wide, Band::Narrow};
    const test::Transmission sent = framesOn(bands);
    const test::Heard heard = test::overTheAir(sent.audio, {.snr_db = 0.0, .seed = 7});
    const std::span<const float> audio(heard.audio);
    std::size_t at = 0;
    for (std::size_t k = 0; k < bands.size(); ++k) {
        BandReceiver receiver(bothBands(), test::sentBlocks(sent.infos));
        receiver.follow(bands[k]);
        const std::size_t from = at;
        const auto start = static_cast<SampleTime>(sent.frame_starts[k] + heard.delay - from);
        std::vector<RxEvent> events;
        std::optional<SampleTime> rose;
        for (; events.empty() && at + 100 <= audio.size(); at += 100) {
            receiver.push(audio.subspan(at, 100), events);
            const bool under_way = receiver.frameUnderWay();
            CHECK(!rose || under_way || !events.empty());
            if (under_way && !rose) rose = static_cast<SampleTime>(at - from);
        }
        CHECK(rose && events.size() == 1 && !receiver.frameUnderWay());
        if (!rose) return;
        CHECK(*rose > start && *rose < start + receiver.longestReportLag() - 24'000);
        CHECK(*rose <= start + chirpShownAfter(bands[k]));
    }
}

}  // namespace ultra::rx
