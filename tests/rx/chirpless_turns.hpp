#pragma once

// S7's rx tests: a call's two turns, an anchored burst and then the next one, received as the
// engine would (the next expectation, with its reply window, once the first burst's last event is
// out). A call's first burst is anchored: its chirp gives the path its CFO, at which the next
// turn's window is searched.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/decode_work.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx::burst_test {

inline constexpr auto kOrder = sync::ChirpOrder::UpDown;
inline constexpr std::size_t kMembers = 2;
inline constexpr double kDialHz = 7.3;

// The call's two turns: an anchored burst, then the next one a second after it.
struct Turns {
    std::vector<float> audio;
    Burst first;
    Burst second;  // its places in `audio`
};

// The second turn `gap` samples after the first's audio ends.
inline Turns turns(const phy::OfdmGeometry& g, const Contents& second, std::size_t gap = 0) {
    Turns out{.audio = {},
              .first = render(g, kOrder, kMembers),
              .second = render(g, kOrder, kMembers, second)};
    out.audio = out.first.audio;
    out.audio.resize(out.audio.size() + gap, 0.0F);
    const std::size_t shift = out.audio.size();
    out.audio.insert(out.audio.end(), out.second.audio.begin(), out.second.audio.end());
    out.second.anchor += shift;
    out.second.descriptor += shift;
    for (std::size_t& boundary : out.second.boundaries)
        boundary += shift;
    return out;
}

// Sent samples [from, to) never reach the air.
inline void silence(std::vector<float>& audio, std::size_t from, std::size_t to) {
    std::fill(audio.begin() + static_cast<std::ptrdiff_t>(from),
              audio.begin() + static_cast<std::ptrdiff_t>(to), 0.0F);
}

// A sent sample as the receiver's input has it.
inline SampleTime heardAt(std::size_t sent, const test::Heard& heard) {
    return static_cast<SampleTime>(sent) + static_cast<SampleTime>(heard.delay);
}

// The 1.5 s window, its descriptor start 0.4 s in, as the engine would set it.
inline ReplyWindow windowAround(std::size_t descriptor, const test::Heard& heard) {
    const SampleTime at = heardAt(descriptor, heard);
    return {.from = at - 19200, .to = at - 19200 + 72000};
}

struct Received {
    std::vector<RxEvent> events;
    SampleTime decided = 0;  // decidedThrough before finish
    DecodeWork work{};       // every push's and finish's
};

// How the audio arrives: pushes of `piece` samples; `cut`, if any, is made by the engine once the
// reply window is set, after the first push that ends at or after `cut_at` (a new call, a new key),
// given that push's end.
struct Schedule {
    std::size_t piece = 1024;
    SampleTime cut_at = 0;
    std::function<void(RobustReceiver&, SampleTime)> cut{};
    // The second turn's expectation, its reply window then set (none: the first turn's).
    std::function<Expectation()> second{};
};

// The engine's part: once the first burst has its last event, the next expectation goes with
// the reply window (none: no window), from that burst's end.
inline Received receiveTurns(std::span<const float> audio, const phy::OfdmGeometry& g,
                             std::optional<ReplyWindow> window, const Schedule& schedule) {
    const Expectation expected = expect(g, kOrder, kMembers);
    RobustReceiver receiver(sync::ofdmChirpBand(g), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    Received out;
    bool answered = false;
    bool cut = !schedule.cut;
    SampleTime pushed = 0;
    while (!audio.empty()) {
        const auto take = std::min(schedule.piece, audio.size());
        receiver.push(audio.first(take), out.events);
        out.work += receiver.work();
        audio = audio.subspan(take);
        pushed += static_cast<SampleTime>(take);
        if (answered && !cut && pushed >= schedule.cut_at) {
            schedule.cut(receiver, pushed);
            cut = true;
        }
        const auto last = std::ranges::find(out.events, true, &RxEvent::last);
        if (answered || last == out.events.end()) continue;
        answered = true;
        Expectation next = schedule.second ? schedule.second() : expected;
        if (next.ofdm_burst) next.ofdm_burst->reply_window = window;
        receiver.setExpectation(next, last->evidence.end);
    }
    out.decided = receiver.decidedThrough();
    receiver.finish(out.events);
    out.work += receiver.work();
    return out;
}

// A view into `received`: never of a temporary.
std::span<const RxEvent> secondTurn(const Received&& received) = delete;
inline std::span<const RxEvent> secondTurn(const Received& received) {
    const auto last = std::ranges::find(received.events, true, &RxEvent::last);
    if (last == received.events.end()) return {};
    return std::span(received.events)
        .subspan(static_cast<std::size_t>(last - received.events.begin()) + 1);
}

// The second turn as kMembers + 1 events of one burst found by its structure, its members
// decoded, the descriptor's verdict first.
inline void checkStructureBurst(std::span<const RxEvent> events, const Turns& sent,
                                const test::Heard& heard, RxEventKind descriptor) {
    CHECK(events.size() == kMembers + 1);
    if (events.size() != kMembers + 1) return;
    CHECK(events.front().kind == descriptor);
    const auto delay = static_cast<SampleTime>(heard.delay);
    const SampleTime start = static_cast<SampleTime>(sent.second.descriptor) + delay;
    for (std::size_t k = 0; k < events.size(); ++k) {
        const RxEvent& e = events[k];
        CHECK(e.evidence.acquired == Acquired::Structure);
        CHECK(e.last == (k == kMembers));
        CHECK(e.evidence.start == events.front().evidence.start);
        CHECK(std::isnan(e.evidence.chirp_strength));
        CHECK(std::isnan(e.evidence.channel_snr_db));
        CHECK(e.evidence.chirp_order == kOrder);
        if (k == 0) continue;
        CHECK(e.member == k - 1);
        CHECK(e.kind == RxEventKind::FrameDecoded);
        CHECK(e.info == sent.second.blocks[k - 1]);
        CHECK(std::abs(e.evidence.cfo_hz - kDialHz) < 1.0);
    }
    CHECK(std::abs(events.front().evidence.start - start) <= 3);
    const SampleTime end = static_cast<SampleTime>(sent.second.boundaries.back()) + delay;
    CHECK(events.front().burst_end.has_value());
    CHECK(std::abs(events.front().burst_end.value_or(0) - end) <= 3);
}

}  // namespace ultra::rx::burst_test
