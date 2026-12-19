// S7: a chirp armed as an OFDM burst and the reply window's structure search may claim one span,
// and neither settles it before a reading is proven (docs/design/rx.md, OFDM bursts without the
// anchor; Codex on #360: dropped at the chirp's detection, the warm burst behind a chirp later
// decoded as a control was lost). A chirp whose burst a frame proves keeps its span
// (anAnchoredBurstInTheWindowIsReadOnceByItsChirp).

#include <cstddef>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "chirpless_turns.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx::burst_test {

namespace {

// The warm burst's events after whatever came between: its descriptor and `members` DATA, each
// found by its structure and decoded, the last marked.
void checkWarmBurst(std::span<const RxEvent> events, std::size_t members) {
    CHECK(events.size() == members + 1);
    if (events.size() != members + 1) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    for (std::size_t k = 0; k < events.size(); ++k) {
        CHECK(events[k].evidence.acquired == Acquired::Structure);
        CHECK(k == 0 || events[k].kind == RxEventKind::FrameDecoded);
        CHECK(events[k].last == (k == members));
    }
}

}  // namespace

// Codex's case: a control frame (its chirp in the OFDM order, armed as the expected burst's
// anchor) inside the reply window, then the warm 13-member burst after it. The control's CRC
// cancels the anchor, and with it the span: the window reads the burst.
ULTRA_TEST(aControlInTheWindowLeavesTheWarmBurstBehindIt) {
    const auto& g = phy::kWideOfdm;
    constexpr std::size_t kWarm = 13;
    std::vector<float> audio = render(g, kOrder, kMembers).audio;
    test::Transmission control;
    test::appendFrame(control, kShapes.front().modulation, kShapes.front().code, 1.0, 52008);
    audio.insert(audio.end(), control.audio.begin(), control.audio.end());
    const std::size_t warm_at = audio.size();
    const Burst warm = render(g, kOrder, kWarm, {.chirpless = true});
    audio.insert(audio.end(), warm.audio.begin(), warm.audio.end());
    const auto heard =
        test::overTheAir(audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57901});
    const Acceptance accepts = test::sentBlocks(control.infos);
    const Received got =
        receiveTurns(heard.audio, g, windowAround(warm_at + warm.descriptor, heard),
                     {.piece = 1024, .second = [&] {
                          Expectation next = expect(g, kOrder, kWarm);
                          next.accepts = accepts;
                          return next;
                      }});
    const auto second = secondTurn(got);
    CHECK(!second.empty());
    if (second.empty()) return;
    CHECK(second.front().kind == RxEventKind::FrameDecoded);
    CHECK(second.front().info == control.infos.front());
    checkWarmBurst(second.subspan(1), kWarm);
}

// A chirp whose burst never decodes (here an anchor alone; a false chirp or one in a payload
// alike) over the warm burst, half a member off its places (none of its places lands on a frame,
// which its CRC would prove): read to its end with nothing decoded, the span is the window's,
// which reads the burst. The anchor's lost frames are not reported: no frame is reported twice.
ULTRA_TEST(aChirpWhoseBurstNeverDecodesLeavesTheSpanToTheWindow) {
    const auto& g = phy::kWideOfdm;
    std::vector<float> audio = render(g, kOrder, kMembers).audio;
    audio.resize(audio.size() + 48000, 0.0F);
    const Burst decoy = render(g, kOrder, kMembers);
    const auto anchor = static_cast<std::ptrdiff_t>(decoy.anchor);
    const auto descriptor = static_cast<std::ptrdiff_t>(decoy.descriptor);
    audio.insert(audio.end(), decoy.audio.begin() + anchor, decoy.audio.begin() + descriptor);
    const Burst warm = render(g, kOrder, kMembers, {.chirpless = true});
    audio.resize(audio.size() + (warm.boundaries[2] - warm.boundaries[1]) / 2, 0.0F);
    const std::size_t warm_at = audio.size();
    audio.insert(audio.end(), warm.audio.begin(), warm.audio.end());
    audio.resize(audio.size() + 48000, 0.0F);
    const auto heard =
        test::overTheAir(audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57915});
    const Received got = receiveTurns(
        heard.audio, g, windowAround(warm_at + warm.descriptor, heard), {.piece = 1024});
    checkWarmBurst(secondTurn(got), kMembers);
}

}  // namespace ultra::rx::burst_test
