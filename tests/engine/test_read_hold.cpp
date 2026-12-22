// Inline's hold (engine.md, the threadings): a control frame reaches control its own declared reads
// after its last sample, not an OFDM member's, and the answer leaves that much sooner.

#include <cstdint>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "phy/robust_family.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

struct Answer {
    SampleTime decided = -1;  // B's event for A's Connect
    SampleTime keyed = -1;    // the first audible sample of B's answer
};

// A calls B, whose receiver declares `costs`.
Answer answerAt(const DecodeCosts& costs) {
    Station a(settingsFor("VE2ABC", 1));
    StationSettings settings = settingsFor("W1AW", 2);
    settings.decode_bound = kSlowestStationDecodeCosts.ofdm.read;
    settings.decode_costs = costs;
    Station b(settings);
    Air air{0, 11, 22};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 40.0, [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
    Answer answer;
    CHECK(!b.frames_heard.empty() && b.decoded > 0);
    if (!b.frames_heard.empty()) answer.decided = b.frames_heard.front().at;
    const auto keyed = transmissions(b);
    CHECK(!keyed.empty());
    if (!keyed.empty()) answer.keyed = keyed.front().first;
    return answer;
}

}  // namespace

ULTRA_TEST(aControlFrameWaitsForItsOwnReads) {
    const Answer undeclared = answerAt({});
    const Answer slowest = answerAt(kSlowestStationDecodeCosts);
    const auto spread = rx::robustCosts(kSlowestStationDecodeCosts.robust, Modulation::Spread);
    CHECK(spread.has_value());
    if (!spread) return;
    // One clean read: the bound less that read, to the sample.
    const SampleTime sooner = kSlowestStationDecodeCosts.ofdm.read - spread->read;
    CHECK(undeclared.decided - slowest.decided == sooner);
    // The answer keys at a callback, so it gains whole periods.
    const SampleTime gained = undeclared.keyed - slowest.keyed;
    const auto period = static_cast<SampleTime>(kPeriod);
    CHECK(gained > sooner - period && gained < sooner + period);
}

}  // namespace ultra::engine
