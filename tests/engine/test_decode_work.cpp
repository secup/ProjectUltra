// The receiver's decode work reaches the operator as one DecodeWork event per push that did any
// (engine.md, Events): a study counts the decoder's reads per transmission there.

#include <algorithm>
#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// Two quiet seconds bring no work: the receiver read nothing. Then A calls B: B's receiver reads
// A's Connect, so B reports work before it reports the call, each event a different push (at
// most one a period) and none empty. A push may find a chirp and read nothing; the Connect's
// reads are in the events' sum.
ULTRA_TEST(aCallHeardIsReadWorkAndSilenceIsNone) {
    Station a{settingsFor("VE2ABC", 1)};
    Station b{settingsFor("W1AW", 2)};
    Air air{0, 11, 22, kQuiet};
    constexpr SampleTime kSecond = samplesFromMs(1000);
    while (air.at < 2 * kSecond)
        step(a, b, air, air.level);
    CHECK(a.work.empty() && b.work.empty());
    CHECK(a.core.call(callsignOf("W1AW")));
    while (!b.saw(StationEventKind::Connected) && air.at < 60 * kSecond)
        step(a, b, air, air.level);
    CHECK(b.saw(StationEventKind::Connected));
    CHECK(!b.work.empty());
    const SampleTime connected = b.timeOf(StationEventKind::Connected);
    CHECK(!b.work.empty() && b.work.front().at <= connected);
    std::size_t reads = 0;
    for (std::size_t i = 0; i < b.work.size(); ++i) {
        CHECK(b.work[i].work != rx::DecodeWork{});
        reads += b.work[i].work.reads;
        if (i > 0) CHECK(b.work[i].at > b.work[i - 1].at);
    }
    CHECK(reads > 0);
}

}  // namespace ultra::engine
