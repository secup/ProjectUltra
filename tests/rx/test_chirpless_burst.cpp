// S7: a warm burst without its anchor, found by its descriptor's LTS pair inside the reply window
// (docs/design/rx.md, OFDM bursts without the anchor). A call's first burst is anchored: its chirp
// gives the path its CFO, at which the next turn's window is searched.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr std::size_t kMembers = 2;
constexpr double kDialHz = 7.3;

// The call's two turns: an anchored burst, then the next one a second after it.
struct Turns {
    std::vector<float> audio;
    Burst first;
    Burst second;  // its places in `audio`
};

Turns turns(const phy::OfdmGeometry& g, const Contents& second) {
    Turns out{.audio = {},
              .first = render(g, kOrder, kMembers),
              .second = render(g, kOrder, kMembers, second)};
    out.audio = out.first.audio;
    const std::size_t shift = out.audio.size();
    out.audio.insert(out.audio.end(), out.second.audio.begin(), out.second.audio.end());
    out.second.anchor += shift;
    out.second.descriptor += shift;
    for (std::size_t& boundary : out.second.boundaries)
        boundary += shift;
    return out;
}

// Sent samples [from, to) never reach the air.
void silence(std::vector<float>& audio, std::size_t from, std::size_t to) {
    std::fill(audio.begin() + static_cast<std::ptrdiff_t>(from),
              audio.begin() + static_cast<std::ptrdiff_t>(to), 0.0F);
}

// The 1.5 s window, its descriptor start 0.4 s in, as the engine would set it.
ReplyWindow windowAround(std::size_t descriptor, const test::Heard& heard) {
    const SampleTime at =
        static_cast<SampleTime>(descriptor) + static_cast<SampleTime>(heard.delay);
    return {.from = at - 19200, .to = at - 19200 + 72000};
}

struct Received {
    std::vector<RxEvent> events;
    SampleTime decided = 0;  // decidedThrough before finish
};

// The engine's part: once the first burst has its last event, the next expectation goes with
// the reply window (none: no window), from that burst's end.
Received receiveTurns(std::span<const float> audio, const phy::OfdmGeometry& g,
                      std::optional<ReplyWindow> window, std::size_t piece) {
    const Expectation expected = expect(g, kOrder, kMembers);
    RobustReceiver receiver(sync::ofdmChirp(g), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    Received out;
    bool answered = false;
    while (!audio.empty()) {
        const auto take = std::min(piece, audio.size());
        receiver.push(audio.first(take), out.events);
        audio = audio.subspan(take);
        const auto last = std::ranges::find(out.events, true, &RxEvent::last);
        if (answered || last == out.events.end()) continue;
        answered = true;
        Expectation next = expected;
        if (next.ofdm_burst) next.ofdm_burst->reply_window = window;
        receiver.setExpectation(next, last->evidence.end);
    }
    out.decided = receiver.decidedThrough();
    receiver.finish(out.events);
    return out;
}

// A view into `received`: never of a temporary.
std::span<const RxEvent> secondTurn(const Received&& received) = delete;
std::span<const RxEvent> secondTurn(const Received& received) {
    const auto last = std::ranges::find(received.events, true, &RxEvent::last);
    if (last == received.events.end()) return {};
    return std::span(received.events)
        .subspan(static_cast<std::size_t>(last - received.events.begin()) + 1);
}

// The second turn as kMembers + 1 events of one burst found by its structure, its members
// decoded, the descriptor's verdict first.
void checkStructureBurst(std::span<const RxEvent> events, const Turns& sent,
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

}  // namespace

ULTRA_TEST(aChirplessBurstInTheReplyWindowIsReadByItsStructure) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57901});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const Received whole = receiveTurns(heard.audio, g, window, heard.audio.size());
    const Received split = receiveTurns(heard.audio, g, window, 777);
    CHECK(whole.events.size() == 2 * (kMembers + 1));
    checkStructureBurst(secondTurn(whole), sent, heard, RxEventKind::DescriptorDecoded);
    checkStructureBurst(secondTurn(split), sent, heard, RxEventKind::DescriptorDecoded);
    for (std::size_t k = 0; k < std::min(whole.events.size(), split.events.size()); ++k) {
        CHECK(whole.events[k].evidence.end == split.events[k].evidence.end);
        CHECK(whole.events[k].evidence.bit_information == split.events[k].evidence.bit_information);
    }
}

ULTRA_TEST(withNoChirpOnThePathThereIsNoSearch) {
    // A call's first burst always carries its anchor: before any chirp the path has no CFO.
    const auto& g = phy::kWideOfdm;
    const Burst sent = render(g, kOrder, kMembers, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57902});
    Expectation expected = expect(g, kOrder, kMembers);
    CHECK(expected.ofdm_burst.has_value());
    if (expected.ofdm_burst)
        expected.ofdm_burst->reply_window = windowAround(sent.descriptor, heard);
    CHECK(receive(heard.audio, expected, 1024).empty());
}

ULTRA_TEST(aLostDescriptorIsReadFromItsLts) {
    const auto& g = phy::kWideOfdm;
    Turns sent = turns(g, {.chirpless = true});
    // Its LTS pair reaches the air, its data symbols do not.
    const auto lts = phy::kLtsSymbols * phy::symbolSamples(g);
    silence(sent.audio, sent.second.descriptor + lts, sent.second.boundaries.front());
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57903});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, 1024);
    checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorLost);
}

ULTRA_TEST(aDescriptorLostWithItsLtsIsReadFromMemberZero) {
    // The earliest candidate is member 0's LTS pair: the second hypothesis decodes it, and the
    // descriptor's event names the burst one descriptor before it.
    const auto& g = phy::kWideOfdm;
    Turns sent = turns(g, {.chirpless = true});
    silence(sent.audio, sent.second.descriptor, sent.second.boundaries.front());
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57904});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, 1024);
    checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorLost);
}

ULTRA_TEST(anAnchoredBurstInTheWindowIsReadOnceByItsChirp) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57905});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, 1024);
    const auto second = secondTurn(received);
    CHECK(second.size() == kMembers + 1);
    for (const RxEvent& e : second)
        CHECK(e.evidence.acquired == Acquired::Chirp);
    CHECK(!second.empty() && second.front().kind == RxEventKind::DescriptorDecoded);
}

ULTRA_TEST(anAnchoredBurstAfterTheWindowIsStillRead) {
    // The sender missed the ACK and anchored its next burst at its own retry time, after the
    // window: the chirp detector finds it. The empty window ends with no event, and the receiver's
    // verdicts move past it.
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57906});
    const SampleTime first_end = static_cast<SampleTime>(sent.first.boundaries.back()) +
                                 static_cast<SampleTime>(heard.delay);
    const ReplyWindow window{.from = first_end + 2400, .to = first_end + 2400 + 24000};
    const Received received = receiveTurns(heard.audio, g, window, 1024);
    const auto second = secondTurn(received);
    CHECK(second.size() == kMembers + 1);
    for (const RxEvent& e : second) {
        CHECK(e.evidence.acquired == Acquired::Chirp);
        CHECK(e.kind != RxEventKind::FrameFailed);
    }
    CHECK(received.decided > window.to);
}

}  // namespace ultra::rx::burst_test
