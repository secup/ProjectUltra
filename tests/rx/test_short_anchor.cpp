// An OFDM burst behind the short chirp (docs/design/sync.md, Short chirps): tx's short anchor, its
// descriptor and members at the short anchor's places, read only where the receiver named it.
#include <cstddef>
#include <optional>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr auto kGeometry = phy::kWideOfdm;
constexpr double kDialHz = 7.3;
constexpr std::size_t kMembers = 2;
constexpr std::size_t kPiece = 1024;

// The heard burst behind a chirp of `anchor`, read by a station's receiver (both lengths) whose
// expectation names the short chirp at `prior`, when given.
std::vector<RxEvent> heardBurst(sync::ChirpLength anchor, std::optional<sync::CfoPrior> prior,
                                Burst& sent) {
    sent = render(kGeometry, kOrder, kMembers, {.anchor = anchor});
    sent.audio.resize(sent.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz));
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 7});
    Expectation expected = expect(kGeometry, kOrder, kMembers);
    expected.short_chirp = prior;
    return receive(heard.audio, expected, kPiece, kShapes, true);
}

}  // namespace

// Named, the short anchor's descriptor and every member decode, read at the prior's span, each
// event saying the short chirp headed it; unnamed, the short chirp heads nothing. A full anchor
// under the same named expectation reads as before (its own phantom bound).
ULTRA_TEST(anOfdmBurstBehindAShortChirpReadsAtItsPlacesWhereNamed) {
    const sync::CfoPrior prior{.hz = kDialHz, .bound_hz = 1.0, .certified = true};
    Burst sent;
    const std::vector<RxEvent> named = heardBurst(sync::ChirpLength::Short, prior, sent);
    CHECK(named.size() == kMembers + 1);
    if (named.size() == kMembers + 1) {
        CHECK(named.front().kind == RxEventKind::DescriptorDecoded);
        for (std::size_t k = 0; k < kMembers; ++k) {
            const RxEvent& member = named[k + 1];
            CHECK(member.kind == RxEventKind::FrameDecoded && member.info == sent.blocks[k]);
            CHECK(member.evidence.chirp_length == sync::ChirpLength::Short);
            CHECK(member.evidence.cfo_span_hz == 1.0);
        }
    }
    CHECK(heardBurst(sync::ChirpLength::Short, std::nullopt, sent).empty());
    const std::vector<RxEvent> full = heardBurst(sync::ChirpLength::Full, prior, sent);
    CHECK(full.size() == kMembers + 1);
    if (full.size() == kMembers + 1) {
        CHECK(full[1].kind == RxEventKind::FrameDecoded && full[1].info == sent.blocks[0]);
        CHECK(full[1].evidence.chirp_length == sync::ChirpLength::Full);
        CHECK(full[1].evidence.cfo_span_hz == sync::phantomBoundHz(sync::ofdmChirp(kGeometry)));
    }
}

}  // namespace ultra::rx::burst_test
