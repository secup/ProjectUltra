// The monitor's gate: whole calls between simulated stations, heard by a further one on paths of
// its own. It reads every DATA frame a receiver given the calls' keys reads of the same audio, and
// gives the content back byte for byte.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <variant>
#include <vector>

#include "check.hpp"
#include "monitor/listened_air.hpp"
#include "sim/path.hpp"
#include "wire/control_frame.hpp"

namespace ultra::monitor {

namespace {

using namespace test_air;

const CallRecord* recordOf(const Listened& listened, const CallId& id) {
    const auto found = std::ranges::find_if(listened.calls, [&](const CallRecord& c) {
        return c.caller == id.caller && c.callee == id.callee && c.seq == id.seq;
    });
    return found != listened.calls.end() ? &*found : nullptr;
}

// Nothing readable is lost, every file sent is given back, each call is known by its two ends and
// its seq and heard to its end, and no call is made up.
void checkReadWhole(const Scene& scene) {
    const Air air = play(scene);
    const std::set<Frame> readable = readWithKeys(air, scene.band);
    const Listened listened = listen(air.heard);
    std::printf("%zu frames readable, %zu read, %zu lost, %zu calls\n", readable.size(),
                listened.frames.size(), lostOf(readable, listened), listened.calls.size());
    CHECK(!readable.empty());
    CHECK(lostOf(readable, listened) == 0);
    CHECK(listened.calls.size() == air.calls.size());
    for (const SentCall& call : air.calls) {
        CHECK(call.delivered());
        for (const std::vector<std::uint8_t>& file : call.files)
            CHECK(std::ranges::find(listened.items, file) != listened.items.end());
        const CallRecord* record = recordOf(listened, call.id);
        CHECK(record != nullptr);
        if (record == nullptr) continue;
        CHECK(record->end == CallEnd::Disconnected);
        CHECK(record->caller_sign || record->callee_sign);
    }
    CHECK(listened.items.size() == air.calls.size());
}

bool heardBody(const Listened& listened, auto matches) {
    return std::ranges::any_of(listened.heard, [&](const Heard& heard) {
        const auto* control = std::get_if<ControlHeard>(&heard.what);
        return control != nullptr && matches(control->frame.body);
    });
}

}  // namespace

ULTRA_TEST(aFirstBurstIsReadWhole) {
    checkReadWhole({.dials = {{.from = 0, .to = 1, .bytes = 60}},
                    .snr_db = 15.0,
                    .listener_snr_db = 15.0,
                    .seed = 1});
}

ULTRA_TEST(aShortCallOnGoodIsReadWhole) {
    checkReadWhole({.dials = {{.from = 0, .to = 1, .bytes = 1500}},
                    .snr_db = 15.0,
                    .listener_snr_db = 15.0,
                    .fading = sim::kItuGood,
                    .seed = 3});
}

ULTRA_TEST(aFullCallOnGoodIsReadWhole) {
    const Scene scene{.dials = {{.from = 0, .to = 1, .bytes = 3000}},
                      .short_attempts = 0,
                      .snr_db = 15.0,
                      .listener_snr_db = 15.0,
                      .fading = sim::kItuGood,
                      .seed = 4};
    checkReadWhole(scene);
}

// A robust call: ShortConnect and its answer in place of a first burst, and its tone ACKs.
ULTRA_TEST(aRobustShortCallIsReadWhole) {
    const Scene scene{.dials = {{.from = 0, .to = 1, .bytes = 400}},
                      .rung = RungCode{2},
                      .snr_db = -4.0,
                      .listener_snr_db = -4.0,
                      .seed = 6};
    checkReadWhole(scene);
    const Listened listened = listen(play(scene).heard);
    CHECK(heardBody(listened, [](const wire::FrameBody& body) {
        return std::holds_alternative<wire::ShortConnect>(body);
    }));
    CHECK(std::ranges::any_of(listened.calls, [](const CallRecord& c) { return c.acks > 0; }));
}

ULTRA_TEST(aShortCallAt500HzIsReadWhole) {
    checkReadWhole({.band = Band::Narrow,
                    .dials = {{.from = 0, .to = 1, .bytes = 600}},
                    .snr_db = 15.0,
                    .listener_snr_db = 15.0,
                    .fading = sim::kItuGood,
                    .seed = 7});
}

ULTRA_TEST(aFullCallAt500HzIsReadWhole) {
    checkReadWhole({.band = Band::Narrow,
                    .dials = {{.from = 0, .to = 1, .bytes = 600}},
                    .short_attempts = 0,
                    .snr_db = 15.0,
                    .listener_snr_db = 15.0,
                    .fading = sim::kItuGood,
                    .seed = 8});
}

// One after the other on the frequency, between the same two stations and others.
ULTRA_TEST(callsInSuccessionAreKeptApart) {
    checkReadWhole({.dials = {{.from = 0, .to = 1, .at_s = 1.0, .bytes = 300},
                              {.from = 2, .to = 1, .at_s = 40.0, .bytes = 400},
                              {.from = 0, .to = 1, .at_s = 80.0, .bytes = 500}},
                    .seed = 9});
}

// A call between two others while the first pair is still at it, neither hearing that the frequency
// is in use: their frames collide, and each call's are still told apart.
ULTRA_TEST(aCallAmidAnotherIsKeptApart) {
    checkReadWhole({.dials = {{.from = 0, .to = 1, .at_s = 1.0, .bytes = 20'000},
                              {.from = 2, .to = 3, .at_s = 20.0, .bytes = 200}},
                    .short_attempts = 0,
                    .seed = 14});
}

// Both ends call each other at once: the one call that comes of it is read, and no other is told.
ULTRA_TEST(callsThatCrossMakeOneCall) {
    const Air air = play({.dials = {{.from = 0, .to = 1, .at_s = 1.0, .bytes = 300},
                                    {.from = 1, .to = 0, .at_s = 1.5, .bytes = 300}},
                          .short_attempts = 0,
                          .seed = 12});
    const std::set<Frame> readable = readWithKeys(air, Band::Wide);
    const Listened listened = listen(air.heard);
    CHECK(!readable.empty() && lostOf(readable, listened) == 0);
    CHECK(listened.calls.size() == 1 && listened.items.size() == 1);
    for (const SentCall& call : air.calls) {
        if (!call.delivered()) continue;
        CHECK(!listened.items.empty() && listened.items.front() == call.files.front());
        CHECK(recordOf(listened, call.id) != nullptr);
    }
    CHECK(air.calls[0].delivered() != air.calls[1].delivered());
}

// Near the limit the listener may lose what the missing key costs it: a call whose request it reads
// wrongly or not at all where a station would have read it. At worst 2.2 calls in 100 (monitor.md:
// 66.2 % read with the key, 64.0 % without), so one in these twelve at the most, and no frame of
// any other call; what its Disconnect still opens of it is read. Nothing it reads is made up.
ULTRA_TEST(nearTheLimitOnlyALostRequestCosts) {
    // Four of the twelve can be read at all; the short run takes one of those and one other.
    constexpr bool kAll = ultra::test::kMeasuringBuild;
    const std::uint64_t first = kAll ? 0 : 8;
    const std::uint64_t end = kAll ? 12 : 10;
    const std::size_t least_with_frames = kAll ? 3 : 1;
    std::size_t with_frames = 0;
    std::size_t lost_calls = 0;
    for (std::uint64_t i = first; i < end; ++i) {
        const Air air = play({.dials = {{.from = 0, .to = 1, .bytes = 200}},
                              .snr_db = 5.0,
                              .listener_snr_db = 0.0,
                              .fading = sim::kItuGood,
                              .seed = 1000 + 10 * i});
        const std::set<Frame> readable = readWithKeys(air, Band::Wide);
        const Listened listened = listen(air.heard);
        const std::size_t lost = lostOf(readable, listened);
        with_frames += readable.empty() ? 0 : 1;
        lost_calls += lost == 0 ? 0 : 1;
        CHECK(listened.frames.size() == readable.size() - lost);
    }
    std::printf("%zu calls with frames, %zu lost\n", with_frames, lost_calls);
    CHECK(lost_calls <= 1);
    CHECK(with_frames >= least_with_frames);
}

// What the monitor tells does not depend on how the audio is cut.
ULTRA_TEST(theAudiosPiecesDoNotMatter) {
    const Air air = play({.dials = {{.from = 0, .to = 1, .bytes = 300}}, .seed = 10});
    const Listened small = listen(air.heard, 333);
    const Listened whole = listen(air.heard, air.heard.size());
    CHECK(small.heard.size() == whole.heard.size());
    for (std::size_t i = 0; i < std::min(small.heard.size(), whole.heard.size()); ++i) {
        CHECK(small.heard[i].at == whole.heard[i].at);
        CHECK(small.heard[i].what.index() == whole.heard[i].what.index());
        CHECK(small.heard[i].call == whole.heard[i].call);
    }
    CHECK(small.items == whole.items && whole.items.size() == 1);
}

}  // namespace ultra::monitor
