// What a new caller's burst leaves for the call it makes (rx.md, A burst from a new caller): the
// pool its descriptor opened, named by the event and taken once.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "first_burst_scene.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/prior_pool.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::rx::burst_test {

namespace {

// `members` from station `from`.
Burst burstFrom(std::uint32_t from, std::size_t members) {
    auto head = announce(members, RungCode{4});
    head.from = {from};
    return render(phy::kWideOfdm, kOrder, members, {.rung = RungCode{4}, .descriptor = head});
}

std::vector<FirstBurstId> named(const std::vector<RxEvent>& events) {
    std::vector<FirstBurstId> ids;
    for (const RxEvent& event : events)
        if (event.first_burst != kNoFirstBurst) ids.push_back(event.first_burst);
    return ids;
}

// `heard`, a burst of one member then one of two, is pushed whole: each call finds the evidence of
// its own frames, the header's and the members', the second burst's call first when `swapped`.
void checkTwoCalls(const test::Heard& heard, bool swapped) {
    int opened = 0;
    const auto expected = expectAnyone(0, &opened);
    RobustReceiver receiver(sync::ofdmChirpBand(phy::kWideOfdm), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    const auto ids = named(events);
    CHECK(events.size() == 5 && ids.size() == 2);
    if (ids.size() != 2) return;
    CHECK(ids[0] != ids[1]);
    for (const std::size_t call : swapped ? std::array{1U, 0U} : std::array{0U, 1U}) {
        receiver.newSession(0, ids[call]);
        CHECK(receiver.channelEvidenceFrames() == (call == 0 ? 2 : 3));
    }
}

}  // namespace

// Two bursts decode in one push, before the station handles either: one caller's two, then two
// callers'. Each has its own name.
ULTRA_TEST(twoBurstsInOnePushAreTwoCalls) {
    for (const std::uint32_t second : {1U, 3U}) {
        auto both = burstFrom(1, 1);
        const auto next = burstFrom(second, 2);
        both.audio.insert(both.audio.end(), next.audio.begin(), next.audio.end());
        const auto heard = hear(both);
        for (const bool swapped : {false, true})
            checkTwoCalls(heard, swapped);
    }
}

// The station answers a burst it is still reading: the call starts at the header, and the session's
// own expectation takes over. The members keep their reader, and their evidence is the call's. A
// call that names no burst reads them too and takes nothing.
ULTRA_TEST(aBurstStillReadWhenItsCallStartsFillsTheCallsPool) {
    const auto sent = burstFrom(1, 3);
    const auto heard = hear(sent);
    const std::span<const float> audio(heard.audio);
    for (const bool takes : {true, false}) {
        int opened = 0;
        const auto expected = expectAnyone(0, &opened);
        RobustReceiver receiver(sync::ofdmChirpBand(phy::kWideOfdm), kShapes, expected.accepts);
        receiver.setExpectation(expected, 0);
        std::vector<RxEvent> events;
        std::size_t at = 0;
        for (; at < audio.size() && events.empty(); at += 480)
            receiver.push(audio.subspan(at, std::min<std::size_t>(480, audio.size() - at)), events);
        CHECK(events.size() == 1 && events[0].first_burst != kNoFirstBurst);
        if (events.size() != 1 || at >= audio.size()) return;
        const SampleTime end = events[0].burst_end.value_or(-1);
        CHECK(end > 0);
        receiver.newSession(events[0].evidence.start,
                            takes ? events[0].first_burst : kNoFirstBurst);
        CHECK(receiver.channelEvidenceFrames() == (takes ? 1 : 0));
        receiver.setExpectation(expect(phy::kWideOfdm, kOrder, 1), end);
        receiver.push(audio.subspan(at), events);
        receiver.finish(events);
        CHECK(events.size() == 4 && events.back().last);
        for (std::size_t k = 1; k < events.size(); ++k)
            CHECK(events[k].kind == RxEventKind::FrameDecoded &&
                  events[k].info == sent.blocks[k - 1]);
        CHECK(receiver.channelEvidenceFrames() == (takes ? 4 : 0));
    }
}

// Five wait: the oldest made room for the fifth, and each of the other four still finds its own.
ULTRA_TEST(theFourLatestBurstsWaitForTheirCalls) {
    PathPools pools;
    std::vector<std::shared_ptr<PriorPool>> waiting;
    std::vector<FirstBurstId> ids;
    for (std::uint32_t from = 1; from <= 5; ++from) {
        waiting.push_back(std::make_shared<PriorPool>(
            PriorPath{.from = {from}, .to = {2}, .carriers = phy::kWideOfdm.carriers}));
        ids.push_back(pools.open(waiting.back()));
        CHECK(ids.back() != kNoFirstBurst && std::ranges::count(ids, ids.back()) == 1);
    }
    for (const std::size_t k : {3U, 0U, 1U, 4U, 2U}) {
        pools.newCall(ids[k]);
        CHECK(pools.find(waiting[k]->path()) == (k == 0 ? nullptr : waiting[k].get()));
    }
}

// Only a new caller's decoded header names a burst: not its members, and nothing in a call's own
// burst, whose members are also read behind a lost header.
ULTRA_TEST(onlyANewCallersHeaderNamesABurst) {
    auto sent = burstFrom(1, 2);
    int opened = 0;
    const auto fresh = receive(hear(sent).audio, expectAnyone(0, &opened), 4800);
    CHECK(fresh.size() == 3 && named(fresh).size() == 1);
    CHECK(!fresh.empty() && fresh.front().first_burst != kNoFirstBurst);
    auto call = expect(phy::kWideOfdm, kOrder, 2);
    if (!call.ofdm_burst) return;
    call.ofdm_burst->settled_rung = RungCode{4};
    for (const bool erased : {false, true}) {
        if (erased)
            std::fill(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.descriptor),
                      sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.boundaries.front()),
                      0.0F);
        const auto events = receive(hear(sent).audio, call, 4800);
        CHECK(events.size() == 3 && named(events).empty());
        CHECK(!events.empty() && events.front().kind == (erased ? RxEventKind::DescriptorLost
                                                                : RxEventKind::DescriptorDecoded));
        CHECK(std::ranges::count(events, RxEventKind::FrameDecoded, &RxEvent::kind) == 2);
    }
}

}  // namespace ultra::rx::burst_test
