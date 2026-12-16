#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using sync::ChirpOrder;
using test::Air;
using test::Heard;
using test::Transmission;

// Two geometries a call may hold while a rung change is outstanding (link.md): DQPSK R1/4 under
// UpDown chirps, three members; spread R3/7 (rung 2) under DownUp chirps, two.
constexpr RobustShape kUpDownMember = robustDataShape(*rungOfCode(RungCode{3}));
constexpr RobustShape kDownUpMember = robustDataShape(*rungOfCode(RungCode{2}));

std::vector<std::vector<std::uint8_t>> blocks(std::size_t count, std::uint64_t seed) {
    std::vector<std::vector<std::uint8_t>> out;
    out.reserve(count);
    for (std::size_t k = 0; k < count; ++k)
        out.push_back(test::randomInfo(kDataInfoBits / 8, seed + k));
    return out;
}

// An UpDown burst of three DQPSK members, then a DownUp burst of two spread members.
Transmission bothMarks() {
    Transmission sent;
    test::appendMarkedBurst(sent, kUpDownMember, 1.0, blocks(3, 10), ChirpOrder::UpDown);
    test::appendMarkedBurst(sent, kDownUpMember, 1.0, blocks(2, 20), ChirpOrder::DownUp);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

// `accepts_nothing`: the acceptance takes no block, so every frame fails.
std::vector<RxEvent> receive(const Heard& heard, const Transmission& sent, bool down_up,
                             bool accepts_nothing = false) {
    const std::vector<RobustShape> shapes{kUpDownMember, kDownUpMember};
    const std::vector<std::vector<std::uint8_t>> none;  // outlives the receiver, as sent's does
    const Acceptance accepts = test::sentBlocks(accepts_nothing ? none : sent.infos);
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts);
    Expectation expected{.accepts = accepts,
                         .known = {},
                         .burst = BurstExpectation{.member = kUpDownMember, .members = 3}};
    if (down_up) expected.down_up_burst = BurstExpectation{.member = kDownUpMember, .members = 2};
    receiver.setExpectation(std::move(expected), 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return events;
}

bool decodedAs(const RxEvent& event, const Transmission& sent, std::size_t frame,
               const RobustShape& shape, ChirpOrder order) {
    return event.kind == RxEventKind::FrameDecoded && event.info == sent.infos[frame] &&
           event.modulation == shape.modulation && event.code.air_bits == shape.code.air_bits &&
           event.evidence.chirp_order == order;
}

}  // namespace

// Each chirp's order picks its burst's geometry: the UpDown burst's three DQPSK members, then the
// DownUp burst's two spread members, each with its chirp's order; both chirps read the channel's
// SNR alike (each sweep projected on its own waveform), within 1 dB of the truth at 10 dB.
ULTRA_TEST(aChirpsOrderPicksItsBurstsGeometry) {
    const Transmission sent = bothMarks();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 5});
    const std::vector<RxEvent> events = receive(heard, sent, true);
    CHECK(events.size() == 5);
    if (events.size() != 5) return;
    for (std::size_t k = 0; k < 3; ++k)
        CHECK(decodedAs(events[k], sent, k, kUpDownMember, ChirpOrder::UpDown) &&
              events[k].member == k);
    for (std::size_t k = 0; k < 2; ++k)
        CHECK(decodedAs(events[3 + k], sent, 3 + k, kDownUpMember, ChirpOrder::DownUp) &&
              events[3 + k].member == k);
    CHECK(events[2].last && events[4].last);
    for (const RxEvent& event : events)
        CHECK(std::abs(event.evidence.channel_snr_db - 10.0) < 1.0);
}

// With no DownUp expectation a DownUp chirp heads a lone frame: its first member decodes as
// itself, no member after it is read, and its order is reported for link to judge.
ULTRA_TEST(aDownUpChirpWithoutItsExpectationIsALoneFrame) {
    const Transmission sent = bothMarks();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 6});
    const std::vector<RxEvent> events = receive(heard, sent, false);
    CHECK(events.size() == 4);
    if (events.size() != 4) return;
    CHECK(decodedAs(events[3], sent, 3, kDownUpMember, ChirpOrder::DownUp));
    CHECK(events[3].member == 0 && events[3].last);
}

// The events under the chirp that heads frame `first` (its first-sweep start, within a sample).
std::vector<RxEvent> underChirpOf(const std::vector<RxEvent>& events, const Transmission& sent,
                                  const Heard& heard, std::size_t first) {
    const SampleTime start =
        static_cast<SampleTime>(sent.frame_starts[first]) + static_cast<SampleTime>(heard.delay);
    std::vector<RxEvent> under;
    std::ranges::copy_if(events, std::back_inserter(under), [&](const RxEvent& event) {
        return std::abs(event.evidence.start - start) <= 1;
    });
    return under;
}

// The DownUp burst's members under its chirp: two, with its order, members 0 and 1, only the
// second marked last (Codex on #130).
void checkTheDownUpBurst(const std::vector<RxEvent>& under) {
    CHECK(under.size() == 2);
    if (under.size() != 2) return;
    for (std::size_t k = 0; k < 2; ++k) {
        CHECK(under[k].evidence.chirp_order == ChirpOrder::DownUp);
        CHECK(under[k].member == k);
        CHECK(under[k].last == (k == 1));
    }
}

// A DownUp burst whose members all fail (nothing accepted) still answers under its chirp: one
// failed event per member, the chirp's start and order on each, one last; the UpDown burst's three
// fail under theirs. Not checked: other events. A refused frame's payload can raise a chirp of its
// own making (docs/design/sync.md, Open: about 1 in 5 16-FSK R1/2 frames at 10 dB, when they were
// rung 2's), which a decoded frame would drop as its payload.
ULTRA_TEST(aRefusedDownUpBurstFailsEachMemberUnderItsChirp) {
    const Transmission sent = bothMarks();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 7});
    const std::vector<RxEvent> events = receive(heard, sent, true, true);
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameFailed);
    const std::vector<RxEvent> up_down = underChirpOf(events, sent, heard, 0);
    CHECK(up_down.size() == 3);
    if (!up_down.empty()) CHECK(up_down.back().last);
    checkTheDownUpBurst(underChirpOf(events, sent, heard, 3));
}

// The DownUp burst with only its first member lost: that member fails, the second decodes, both
// under the chirp.
ULTRA_TEST(aDownUpBurstsLostFirstMemberStaysUnderItsChirp) {
    Transmission sent = bothMarks();
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    std::fill_n(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.frame_starts[3] + chirp),
                static_cast<std::size_t>(frameSamples(kDownUpMember)), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 8});
    const std::vector<RxEvent> events = receive(heard, sent, true);
    CHECK(events.size() == 5);
    if (events.size() != 5) return;
    CHECK(events[3].kind == RxEventKind::FrameFailed);
    CHECK(decodedAs(events[4], sent, 4, kDownUpMember, ChirpOrder::DownUp));
    checkTheDownUpBurst(underChirpOf(events, sent, heard, 3));
}

}  // namespace ultra::rx
