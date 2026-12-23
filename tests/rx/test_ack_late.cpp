// A window with a late interval (AckWindow::late): a short transfer's tail is answered after its
// own last member, or at the full window's end by a receiver that lost its descriptor (link.md).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "ack_air.hpp"
#include "air.hpp"
#include "base/band.hpp"
#include "check.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"

namespace ultra::rx {

namespace {

using test::ackOf;
using test::Air;
using test::Heard;
using test::kAckCode;
using test::kAckLead;
using test::kAckWindow;
using test::SentAck;

constexpr std::size_t kMember = 61'056;     // one wideband member
constexpr std::size_t kTail = 3 * kMember;  // three wideband members: the intervals do not meet
constexpr std::size_t kMeet = kMember;      // one member: the late interval starts inside the first

std::vector<std::uint8_t> infoOf(std::uint64_t seed) {
    return test::randomInfo(kAckCode.info_bits / 8, seed);
}

SentAck ackAt(std::size_t offset, std::uint64_t seed, std::size_t tail) {
    return ackOf(infoOf(seed), offset, kAckCode, tail + kAckWindow);
}

AckWindow tailWindow(const Heard& heard, Acceptance accepts, std::size_t tail) {
    const SampleTime open =
        static_cast<SampleTime>(kAckLead) + static_cast<SampleTime>(heard.delay);
    const auto late = open + static_cast<SampleTime>(tail);
    return {.from = open,
            .to = open + static_cast<SampleTime>(kAckWindow),
            .cfo_hz = Air{}.dial_offset_hz,
            .accepts = std::move(accepts),
            .code = kAckCode,
            .late = AckStarts{.from = late, .to = late + static_cast<SampleTime>(kAckWindow)}};
}

// The window's events, the audio pushed `chunk` samples at a time (0: at once).
std::vector<AckEvent> receiveIn(const AckWindow& window, std::span<const float> audio,
                                std::size_t chunk) {
    AckReceiver receiver{Band::Wide};
    receiver.expect(window);
    std::vector<AckEvent> events;
    for (std::size_t at = 0; at < audio.size();) {
        const std::size_t take =
            chunk == 0 ? audio.size() - at : std::min(chunk, audio.size() - at);
        receiver.push(audio.subspan(at, take), events);
        at += take;
    }
    return events;
}

bool sameEvent(const AckEvent& a, const AckEvent& b) {
    return a.decoded == b.decoded && a.info == b.info && a.start == b.start && a.sync == b.sync &&
           a.late == b.late && a.attempts == b.attempts;
}

}  // namespace

// At either interval's first and last start, an ACK decodes in the window's one event, the same
// whatever the pushes; one in the late interval only after the first interval's decision failed.
ULTRA_TEST(anAckAtEitherIntervalsEdgesDecodesOnce) {
    std::uint64_t seed = 61;
    for (const std::size_t offset : {std::size_t{0}, kAckWindow, kTail, kTail + kAckWindow}) {
        const SentAck sent = ackAt(offset, seed, kTail);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = seed++});
        const AckWindow window = tailWindow(heard, test::sentBlocks(sent.infos), kTail);
        const std::vector<AckEvent> events = receiveIn(window, heard.audio, 0);
        const std::vector<AckEvent> pieces = receiveIn(window, heard.audio, 480);
        CHECK(events.size() == 1 && pieces.size() == 1);
        if (events.size() != 1 || pieces.size() != 1) continue;
        const AckEvent& event = events[0];
        CHECK(event.decoded && event.info == sent.infos[0]);
        CHECK(event.late == (offset >= kTail));
        CHECK(!event.late || event.attempts >= 2);
        const auto truth = static_cast<double>(sent.start + heard.delay);
        CHECK(std::abs(static_cast<double>(event.start) - truth) <= 16.0);
        CHECK(sameEvent(event, pieces[0]));
    }
}

// Intervals whose starts meet are the one window from the first's `from` to the late one's `to`:
// the same event, at the same timing, with the same decodes; `late` only past the first's starts.
ULTRA_TEST(meetingIntervalsAreSearchedAsOne) {
    std::uint64_t seed = 71;
    for (const std::size_t offset : {std::size_t{30'000}, kMeet + 5'000, kMeet + kAckWindow}) {
        const SentAck sent = ackAt(offset, seed, kMeet);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = seed++});
        const AckWindow two = tailWindow(heard, test::sentBlocks(sent.infos), kMeet);
        AckWindow one = tailWindow(heard, test::sentBlocks(sent.infos), kMeet);
        one.to =
            one.from + static_cast<SampleTime>(kMeet + kAckWindow);  // the late interval's `to`
        one.late.reset();
        const std::vector<AckEvent> events = receiveIn(two, heard.audio, 480);
        const std::vector<AckEvent> whole = receiveIn(one, heard.audio, 480);
        CHECK(events.size() == 1 && whole.size() == 1);
        if (events.size() != 1 || whole.size() != 1) continue;
        CHECK(events[0].decoded && events[0].info == sent.infos[0]);
        CHECK(events[0].late == (offset > kAckWindow));
        AckEvent unflagged = events[0];
        unflagged.late = false;
        CHECK(sameEvent(unflagged, whole[0]));
    }
}

// The missed short ACK: the first interval holds an ACK the check refuses (another call's), the
// late one the call's own. The window's one event is the late ACK. With both accepted, the first
// interval's decides the window and the late one is never searched.
ULTRA_TEST(aRefusedFirstAckLeavesTheLateOneItsTurn) {
    const SentAck first = ackAt(10'000, 81, kTail);
    const SentAck late = ackAt(kTail + 20'000, 82, kTail);
    std::vector<float> both = first.audio;
    for (std::size_t n = 0; n < both.size(); ++n)
        both[n] += late.audio[n];
    const Heard heard = test::overTheAir(both, Air{.snr_db = 3.0, .seed = 83});
    const std::vector<AckEvent> events =
        receiveIn(tailWindow(heard, test::sentBlocks(late.infos), kTail), heard.audio, 480);
    CHECK(events.size() == 1);
    if (events.size() == 1) {
        CHECK(events[0].decoded && events[0].info == late.infos[0] && events[0].late);
        CHECK(events[0].attempts >= 2);
    }
    const std::vector<std::vector<std::uint8_t>> infos{first.infos[0], late.infos[0]};
    const std::vector<AckEvent> one =
        receiveIn(tailWindow(heard, test::sentBlocks(infos), kTail), heard.audio, 480);
    CHECK(one.size() == 1);
    if (one.size() == 1) CHECK(one[0].decoded && one[0].info == first.infos[0] && !one[0].late);
}

// Noise in both intervals: one failed event, in the push that reaches the late interval's latest
// ACK's end plus decisionLag(), after both intervals' decisions.
ULTRA_TEST(noiseInBothIntervalsGivesOneEventAtTheLateEnd) {
    SentAck sent = ackAt(0, 91, kTail);
    std::ranges::fill(sent.audio, 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 91});
    const AckWindow window = tailWindow(heard, test::sentBlocks(sent.infos), kTail);
    AckReceiver receiver{Band::Wide};
    receiver.expect(window);
    const SampleTime due = window.from + static_cast<SampleTime>(kTail + kAckWindow) +
                           static_cast<SampleTime>(phy::ackSamples(kAckCode.air_bits, Band::Wide)) +
                           receiver.decisionLag();
    std::vector<AckEvent> events;
    SampleTime pushed = 0;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size(); at += 480) {
        const auto take = std::min<std::size_t>(480, audio.size() - at);
        receiver.push(audio.subspan(at, take), events);
        pushed += static_cast<SampleTime>(take);
        if (events.empty()) CHECK(pushed < due);
    }
    CHECK(events.size() == 1);
    if (events.size() == 1) CHECK(!events[0].decoded && events[0].late && events[0].attempts >= 2);
}

// A window set when the stream has passed its `from` by kIdleHistory is searched whole, its late
// interval with it (one expect arms both: the late one is never set from history too old to hold
// it): the same events as when set before the stream began.
ULTRA_TEST(aTailWindowOpenedAtTheLookbackIsSearchedWhole) {
    std::uint64_t seed = 101;
    for (const std::size_t offset : {std::size_t{0}, kTail}) {
        const SentAck sent = ackAt(offset, seed, kTail);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -3.0, .seed = seed++});
        const AckWindow window = tailWindow(heard, test::sentBlocks(sent.infos), kTail);
        const auto idle = static_cast<std::size_t>(window.from + AckReceiver::kIdleHistory);
        const std::span<const float> audio(heard.audio);
        AckReceiver set_late{Band::Wide};
        std::vector<AckEvent> late;
        set_late.push(audio.first(idle), late);
        set_late.expect(window);
        set_late.push(audio.subspan(idle), late);
        const std::vector<AckEvent> early = receiveIn(window, audio, 0);
        CHECK(early.size() == 1 && late.size() == 1);
        if (early.size() != 1 || late.size() != 1) continue;
        CHECK(early[0].decoded && early[0].info == sent.infos[0]);
        CHECK(sameEvent(early[0], late[0]));
    }
}

}  // namespace ultra::rx
