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

// `count` frames of `shape` after `gap_s` each, each a burst of `members` under an UpDown chirp of
// `length` (tx::robustBurst, as tx sends a frame of either length).
void appendFrames(Transmission& sent, ChirpLength length, std::size_t members, std::uint64_t seed,
                  const RobustShape& shape = kShape) {
    const fec::Codec codec(shape.code);
    std::vector<std::vector<std::uint8_t>> airs;
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const std::size_t start = sent.audio.size();
    for (std::size_t k = 0; k < members; ++k) {
        sent.infos.push_back(test::randomInfo(kDataInfoBits / 8, seed + k));
        sent.shapes.push_back(shape);
        sent.frame_starts.push_back(start);
        airs.emplace_back(fec::airBytes(shape.code));
        codec.encode(sent.infos.back(), airs.back());
    }
    const std::vector<float> burst =
        tx::robustBurst(shape.modulation, airs, shape.code.air_bits, test::kPeak,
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

// The heard audio through a receiver with the short chirp, under one expectation: `shape`'s burst
// of `members`, naming Short at `prior` when given.
std::vector<RxEvent> receive(const Heard& heard, const Transmission& sent,
                             std::optional<sync::CfoPrior> prior, std::size_t members = 1,
                             const RobustShape& shape = kShape) {
    const std::vector<RobustShape> shapes{shape};
    const Acceptance accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts, std::nullopt, sync::kWideShortChirp);
    Expectation expected{.accepts = accepts, .known = {}};
    if (members > 1) expected.burst = BurstExpectation{.member = shape, .members = members};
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

// At sample 0: the short chirp named anew at `then` (naming), or a new expectation naming it there.
void changeShort(RobustReceiver& receiver, const Acceptance& accepts,
                 std::optional<sync::CfoPrior> then, bool naming) {
    if (naming) {
        receiver.nameShortChirp(then, 0);
        return;
    }
    Expectation expected{.accepts = accepts, .known = {}};
    expected.short_chirp = then;
    receiver.setExpectation(std::move(expected), 0);
}

// The events before and after a receiver's expectation changes from `first` to `change.then`
// (both from sample 0; `naming`: only the short chirp's prior, by nameShortChirp), the heard audio
// pushed in 1024-sample pieces with the change at the piece holding sample `change.at`.
struct Split {
    std::vector<RxEvent> before;
    std::vector<RxEvent> after;
};
struct Change {
    std::optional<sync::CfoPrior> then;
    std::size_t at;
    bool naming;
};
Split receiveChanging(const Heard& heard, const Transmission& sent,
                      std::optional<sync::CfoPrior> first, const Change& change) {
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
        if (!changed && n + kPiece > change.at) {
            changeShort(receiver, accepts, change.then, change.naming);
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
// decode, each reporting a CFO bound of its own, within its prior's or its chirp's phantom; not
// named, the full one alone has an event (the short chirps are dropped as they are found).
ULTRA_TEST(aShortChirpHeadsAFrameOnlyWhereItsStationNamedIt) {
    const Transmission sent = threeFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 3});
    const sync::CfoPrior prior{.hz = kDialHz + 0.4, .bound_hz = 1.0, .certified = true};
    const std::vector<RxEvent> named = receive(heard, sent, prior);
    CHECK(named.size() == 3);
    if (named.size() == 3) {
        for (std::size_t k = 0; k < 3; ++k)
            CHECK(decoded(named[k], sent, k));
        CHECK(named[0].evidence.cfo_span_hz <= 1.0 && named[2].evidence.cfo_span_hz <= 1.0);
        CHECK(named[1].evidence.cfo_span_hz <= sync::phantomBoundHz(sync::kWideChirp));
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
    CHECK(events[0].evidence.cfo_span_hz <= own && events[2].evidence.cfo_span_hz <= own);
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
// frame; at a new prior, its frame is read at that prior (the first is 40 Hz off, so the frame
// decodes only at the new one). Swept across the frame, so the change
// lands before its chirp is found, between that and its read, and after. Naming the chirp anew
// (nameShortChirp) does the same.
ULTRA_TEST(aNewExpectationRereadsOrDropsAPendingShortChirp) {
    Transmission sent;
    appendFrames(sent, ChirpLength::Short, 1, 50);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 6});
    const sync::CfoPrior off{.hz = kDialHz + 40.0, .bound_hz = 1.0, .certified = true};
    const sync::CfoPrior right{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    const auto first = static_cast<std::size_t>(kSampleRateHz);  // the frame's chirp
    const std::size_t step = first / 10;
    for (const bool naming : {false, true})
        for (std::size_t at = first; at <= first + 40 * step; at += step) {
            const Split withdrawn = receiveChanging(heard, sent, off, {std::nullopt, at, naming});
            CHECK(withdrawn.after.empty());
            const Split moved = receiveChanging(heard, sent, off, {right, at, naming});
            CHECK(moved.before.size() + moved.after.size() == 1);
            for (const RxEvent& event : moved.before)
                CHECK(!decoded(event, sent, 0));
            for (const RxEvent& event : moved.after)
                CHECK(decoded(event, sent, 0));
        }
}

// A naming holds from its sample until the next acceptance scheduled: named from the full
// frame's start, the short frame before it is dropped and the one after read at the prior; named
// from the start with a new acceptance scheduled before the last frame, the first is read and the
// last, under the later acceptance, is not; named from the full frame with that acceptance
// scheduled, neither short frame is.
ULTRA_TEST(aNamingHoldsFromItsSampleToTheNextAcceptance) {
    const Transmission sent = threeFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 7});
    const sync::CfoPrior prior{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    const std::vector<RobustShape> shapes{kShape};
    const Acceptance accepts = test::sentBlocks(sent.infos);
    const auto heard_at = [&](std::size_t frame) {
        return static_cast<SampleTime>(sent.frame_starts[frame]) +
               static_cast<SampleTime>(heard.delay);
    };
    const auto events = [&](SampleTime named_from, std::optional<SampleTime> later) {
        RobustReceiver receiver(sync::kWideChirp, shapes, accepts, std::nullopt,
                                sync::kWideShortChirp);
        receiver.setExpectation(Expectation{.accepts = accepts, .known = {}}, 0);
        if (later) receiver.setExpectation(Expectation{.accepts = accepts, .known = {}}, *later);
        receiver.nameShortChirp(prior, named_from);
        std::vector<RxEvent> out;
        receiver.push(heard.audio, out);
        receiver.finish(out);
        return out;
    };
    const std::vector<RxEvent> from_full = events(heard_at(1), std::nullopt);
    CHECK(from_full.size() == 2);
    if (from_full.size() == 2)
        CHECK(decoded(from_full[0], sent, 1) && decoded(from_full[1], sent, 2));
    const SampleTime later = heard_at(2) - static_cast<SampleTime>(kSampleRateHz / 2);
    const std::vector<RxEvent> until_later = events(0, later);
    CHECK(until_later.size() == 2);
    if (until_later.size() == 2)
        CHECK(decoded(until_later[0], sent, 0) && decoded(until_later[1], sent, 1));
    // Between two acceptances: only the full frame has an event.
    const std::vector<RxEvent> between = events(heard_at(1), later);
    CHECK(between.size() == 1);
    if (between.size() == 1) CHECK(decoded(between[0], sent, 1));
}

// A naming whose span has passed changes nothing: once the acceptance in force from 0 is dropped
// (no chirp can start under it any more), a late withdrawal from 0 leaves the later acceptance's
// prior, and the short frame decodes at it (Codex on 67fd7b66). A naming at the retained
// acceptance's own sample still replaces its prior (here by one 40 Hz off: nothing decodes).
ULTRA_TEST(aNamingWhoseSpanHasPassedChangesNothing) {
    Transmission sent;
    sent.audio.resize(5 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    appendFrames(sent, ChirpLength::Short, 1, 60);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 8});
    const std::vector<RobustShape> shapes{kShape};
    const Acceptance accepts = test::sentBlocks(sent.infos);
    constexpr SampleTime kLater = 4096;
    const sync::CfoPrior later{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    const sync::CfoPrior replaced{.hz = kDialHz + 40.0, .bound_hz = 1.0, .certified = true};
    // Whether the frame decoded, after a naming at `late_from` once 4 s have been heard.
    const auto decodes = [&](std::optional<sync::CfoPrior> late, SampleTime late_from) {
        RobustReceiver receiver(sync::kWideChirp, shapes, accepts, std::nullopt,
                                sync::kWideShortChirp);
        receiver.setExpectation(Expectation{.accepts = accepts, .known = {}}, 0);
        Expectation named{.accepts = accepts, .known = {}};
        named.short_chirp = later;
        receiver.setExpectation(std::move(named), kLater);
        const std::size_t quiet = 4 * static_cast<std::size_t>(kSampleRateHz);
        std::vector<RxEvent> events;
        receiver.push(std::span(heard.audio).first(quiet), events);
        receiver.nameShortChirp(late, late_from);
        receiver.push(std::span(heard.audio).subspan(quiet), events);
        receiver.finish(events);
        return std::ranges::any_of(
            events, [&sent](const RxEvent& event) { return decoded(event, sent, 0); });
    };
    CHECK(decodes(std::nullopt, 0));
    CHECK(!decodes(replaced, kLater));
}

// A frame read at a wide prior measures the sender anew, whichever robust modulation: the CFO it
// reports holds the dial within a bound far under the prior's, so a run of short chirps, each
// frame's prior the one before it, never widens past what a short chirp is read at. Joined to a
// refused frame it would report none (test_burst_joins).
ULTRA_TEST(aFrameReadAtAWidePriorReportsItsOwnBound) {
    for (const RungCode code : {RungCode{1}, RungCode{2}, RungCode{3}}) {
        const RobustShape shape = robustDataShape(*rungOfCode(code));
        Transmission sent;
        appendFrames(sent, ChirpLength::Short, 1, 70, shape);
        sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 9});
        const sync::CfoPrior wide{.hz = kDialHz + 3.0, .bound_hz = 18.0, .certified = false};
        const std::vector<RxEvent> events = receive(heard, sent, wide, 1, shape);
        CHECK(events.size() == 1);
        for (const RxEvent& event : events) {
            CHECK(decoded(event, sent, 0));
            CHECK(event.evidence.cfo_span_hz < 4.0);
            CHECK(std::abs(event.evidence.cfo_hz - kDialHz) <= event.evidence.cfo_span_hz);
        }
    }
}

}  // namespace ultra::rx
