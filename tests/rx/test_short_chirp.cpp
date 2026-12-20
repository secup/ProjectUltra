#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::rx {

namespace {

using sync::ChirpLength;
using test::Air;
using test::Heard;
using test::Transmission;

// A robust DATA rung's frame (DQPSK R1/4): read behind either chirp length.
constexpr RobustShape kShape = robustDataShape(*rungOfCode(RungCode{3}));
constexpr double kDialHz = 37.0;  // Air's default dial offset

// `count` frames of kShape after `gap_s` each, each a burst of `members` under an UpDown chirp of
// `length` (tx::robustBurst, as tx sends a frame of either length).
void appendFrames(Transmission& sent, ChirpLength length, std::size_t members, std::uint64_t seed) {
    const fec::Codec codec(kShape.code);
    std::vector<std::vector<std::uint8_t>> airs;
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const std::size_t start = sent.audio.size();
    for (std::size_t k = 0; k < members; ++k) {
        sent.infos.push_back(test::randomInfo(kDataInfoBits / 8, seed + k));
        sent.shapes.push_back(kShape);
        sent.frame_starts.push_back(start);
        airs.emplace_back(fec::airBytes(kShape.code));
        codec.encode(sent.infos.back(), airs.back());
    }
    const std::vector<float> burst =
        tx::robustBurst(kShape.modulation, airs, kShape.code.air_bits, test::kPeak,
                        {Band::Wide, sync::ChirpOrder::UpDown, length});
    sent.audio.insert(sent.audio.end(), burst.begin(), burst.end());
}

// Short, Full, Short lone frames, then quiet for every detector to report.
Transmission threeFrames() {
    Transmission sent;
    appendFrames(sent, ChirpLength::Short, 1, 10);
    appendFrames(sent, ChirpLength::Full, 1, 20);
    appendFrames(sent, ChirpLength::Short, 1, 30);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

// The heard audio through a receiver with the short chirp, under one expectation: kShape's burst
// of `members`, naming Short at `prior` when given.
std::vector<RxEvent> receive(const Heard& heard, const Transmission& sent,
                             std::optional<sync::CfoPrior> prior, std::size_t members = 1) {
    const std::vector<RobustShape> shapes{kShape};
    const Acceptance accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts, std::nullopt, sync::kWideShortChirp);
    Expectation expected{.accepts = accepts, .known = {}};
    if (members > 1) expected.burst = BurstExpectation{.member = kShape, .members = members};
    expected.short_chirp = prior;
    receiver.setExpectation(std::move(expected), 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return events;
}

bool decoded(const RxEvent& event, const Transmission& sent, std::size_t frame) {
    return event.kind == RxEventKind::FrameDecoded && event.info == sent.infos[frame];
}

// The events before and after a receiver's expectation changes from `first` to `then` (both from
// sample 0), the heard audio pushed in 1024-sample pieces with the change at the piece holding
// sample `at`.
struct Split {
    std::vector<RxEvent> before;
    std::vector<RxEvent> after;
};
Split receiveChanging(const Heard& heard, const Transmission& sent,
                      std::optional<sync::CfoPrior> first, std::optional<sync::CfoPrior> then,
                      std::size_t at) {
    constexpr std::size_t kPiece = 1024;
    const std::vector<RobustShape> shapes{kShape};
    const Acceptance accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts, std::nullopt, sync::kWideShortChirp);
    const auto expectation = [&accepts](std::optional<sync::CfoPrior> prior) {
        Expectation expected{.accepts = accepts, .known = {}};
        expected.short_chirp = prior;
        return expected;
    };
    receiver.setExpectation(expectation(first), 0);
    Split split;
    bool changed = false;
    for (std::size_t n = 0; n < heard.audio.size(); n += kPiece) {
        if (!changed && n + kPiece > at) {
            receiver.setExpectation(expectation(then), 0);
            changed = true;
        }
        const std::size_t size = std::min(kPiece, heard.audio.size() - n);
        receiver.push(std::span(heard.audio).subspan(n, size),
                      changed ? split.after : split.before);
    }
    receiver.finish(split.after);
    return split;
}

}  // namespace

// A short chirp heads a frame only under an expectation that names it: named, all three frames
// decode, the short ones read over the prior's bound; not named, the full one alone has an event
// (the short chirps are dropped as they are found), read over the full chirp's phantom bound.
ULTRA_TEST(aShortChirpHeadsAFrameOnlyWhereItsStationNamedIt) {
    const Transmission sent = threeFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 3});
    const sync::CfoPrior prior{.hz = kDialHz + 0.4, .bound_hz = 1.0, .certified = true};
    const std::vector<RxEvent> named = receive(heard, sent, prior);
    CHECK(named.size() == 3);
    if (named.size() == 3) {
        for (std::size_t k = 0; k < 3; ++k)
            CHECK(decoded(named[k], sent, k));
        CHECK(named[0].evidence.cfo_span_hz == 1.0 && named[2].evidence.cfo_span_hz == 1.0);
        CHECK(named[1].evidence.cfo_span_hz == sync::phantomBoundHz(sync::kWideChirp));
        CHECK(named[0].evidence.chirp_length == ChirpLength::Short &&
              named[1].evidence.chirp_length == ChirpLength::Full &&
              named[2].evidence.chirp_length == ChirpLength::Short);
        for (const RxEvent& event : named)
            CHECK(std::abs(event.evidence.cfo_hz - kDialHz) < 1.0);
    }
    const std::vector<RxEvent> unnamed = receive(heard, sent, std::nullopt);
    CHECK(unnamed.size() == 1);
    if (unnamed.size() == 1) CHECK(decoded(unnamed[0], sent, 1));
}

// The prior is what a short chirp's frame is read at: one wider than the short chirp's own
// phantom bound gives way to the chirp's reading and that bound.
ULTRA_TEST(aShortChirpIsReadAtTheTighterOfItsPriorAndItsOwnReading) {
    const Transmission sent = threeFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 4});
    const double own = sync::phantomBoundHz(sync::kWideShortChirp);
    const sync::CfoPrior loose{.hz = kDialHz + 25.0, .bound_hz = own + 10.0, .certified = false};
    const std::vector<RxEvent> events = receive(heard, sent, loose);
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(decoded(events[0], sent, 0) && decoded(events[2], sent, 2));
    CHECK(events[0].evidence.cfo_span_hz == own && events[2].evidence.cfo_span_hz == own);
    CHECK(std::abs(events[0].evidence.cfo_hz - kDialHz) < 1.0);
}

// A burst under a short chirp: its members lie at the short chirp's end, not the full one's, and
// all decode at their places.
ULTRA_TEST(aShortChirpsBurstMembersFollowItsEnd) {
    Transmission sent;
    appendFrames(sent, ChirpLength::Short, 3, 40);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 5});
    const sync::CfoPrior prior{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    const std::vector<RxEvent> events = receive(heard, sent, prior, 3);
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    for (std::size_t k = 0; k < 3; ++k)
        CHECK(decoded(events[k], sent, k) && events[k].member == k);
    CHECK(events[2].last);
}

// A new expectation re-reads a short chirp found but not yet read: withdrawn, the chirp heads no
// frame; at a new prior, its frame is read at that prior. Swept across the frame, so the change
// lands before its chirp is found, between that and its read, and after.
ULTRA_TEST(aNewExpectationRereadsOrDropsAPendingShortChirp) {
    Transmission sent;
    appendFrames(sent, ChirpLength::Short, 1, 50);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 6});
    const sync::CfoPrior tight{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    const sync::CfoPrior wider{.hz = kDialHz, .bound_hz = 2.0, .certified = true};
    const auto first = static_cast<std::size_t>(kSampleRateHz);  // the frame's chirp
    const std::size_t step = first / 10;
    for (std::size_t at = first; at <= first + 40 * step; at += step) {
        const Split withdrawn = receiveChanging(heard, sent, tight, std::nullopt, at);
        CHECK(withdrawn.after.empty());
        const Split moved = receiveChanging(heard, sent, tight, wider, at);
        CHECK(moved.before.size() + moved.after.size() == 1);
        for (const RxEvent& event : moved.before)
            CHECK(event.evidence.cfo_span_hz == 1.0);
        for (const RxEvent& event : moved.after)
            CHECK(decoded(event, sent, 0) && event.evidence.cfo_span_hz == 2.0);
    }
}

}  // namespace ultra::rx
