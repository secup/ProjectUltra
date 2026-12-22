#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "link/file_stream.hpp"
#include "link/turns.hpp"
#include "station_pair.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;
using Kind = StationEventKind;
using Bytes = std::vector<std::uint8_t>;

void checkDelivery(Station& a, Station& b, Air& air, const Bytes& expected, int count) {
    CHECK(runUntil(a, b, air, 180.0, [&] {
              return a.count(Kind::FileSent) == count && b.count(Kind::Disconnected) == count;
          }) > 0.0);
    Bytes received;
    CHECK(b.core.takeFile(received) && received == expected);
    CHECK(!b.core.takeFile(received));
    CHECK(a.failed_why.empty() && b.failed_why.empty());
}

struct Transmission {
    RungCode first;
    std::vector<std::uint32_t> bursts;
};

// Count actual DATA slots and key-downs, including copies. The stations have the same
// window and no forced rung. Keep the noise and both stations' seeds fixed.
Transmission sendAutomatically(const Bytes& content, int attempts) {
    auto caller = settingsFor("VE2ABC", 7);
    auto peer = settingsFor("W1AW", 8);
    caller.data_rung = peer.data_rung = kNoRung;
    caller.short_attempts = peer.short_attempts = attempts;
    Station a(caller);
    Station b(peer);
    Air air{0, 71, 72, 0.014};
    CHECK(a.core.sendFile(content));
    CHECK(a.core.call(peer.callsign));
    checkDelivery(a, b, air, content, 1);
    CHECK(a.connected.size() == 1 && b.connected.size() == 1);
    if (a.connected.empty() || b.connected.empty()) return {};
    const auto first = a.connected.front().data_rung;
    CHECK(first == b.connected.front().data_rung && isOfdm(first));
    CHECK(a.connected.front().short_call == (attempts > 0));
    Transmission result{first, {}};
    for (std::size_t i = 0; i < a.data_frames_sent.size(); ++i) {
        const auto slots = a.data_frames_sent[i];
        if (slots == 0) continue;
        if (result.bursts.empty()) CHECK(a.rungs_sent[i] == first);
        CHECK(bandCarries(caller.band, a.rungs_sent[i]) &&
              slots <= dataWindow(caller.band, a.rungs_sent[i]));
        std::printf("DATA rung %u slots %u\n", static_cast<unsigned>(a.rungs_sent[i].value),
                    static_cast<unsigned>(slots));
        result.bursts.push_back(slots);
    }
    return result;
}

}  // namespace

ULTRA_TEST(theSameByteCountCanNeedOneOrSeveralBurstsOnAnAutomaticCall) {
    // The raw body alone fills the largest window. Its header forces another burst.
    constexpr auto kTop = kOfdmRungCodes.back();
    const auto bytes = dataWindow(Band::Wide, kTop) * senderRungs(Band::Wide, kTop).capacity(kTop);
    for (const int attempts : {0, 1}) {
        // One frame: a short call's goes behind the Short chirp, the long call's behind the Full.
        const std::size_t alone = attempts > 0 ? 1 : kWideOfdmLastFrameFloor;
        const auto small = sendAutomatically(Bytes(bytes, 'A'), attempts);
        const auto large = sendAutomatically(fileOf(bytes, 5), attempts);
        CHECK(small.bursts.size() == 1 && small.bursts.front() == alone);
        // The long one opens with a full window, or with two slots where a faster rung is expected
        // (link.md, The opening) and a full window after.
        CHECK(large.bursts.size() >= 2 && isOfdm(large.first));
        if (large.bursts.size() < 2 || !isOfdm(large.first)) continue;
        const auto full = std::ranges::find(large.bursts, dataWindow(Band::Wide, large.first));
        CHECK(full == large.bursts.begin() ||
              (full == large.bursts.begin() + 1 && large.bursts.front() == link::kOpeningSlots));
        CHECK(small.first != large.first);
    }
}

// Both queue commands reach the same control step. The second file cannot replace the
// stream already promised to the peer, even if the operator tries another dial while busy.
ULTRA_TEST(aShortDialFreezesItsCompressedMessageBeforeTheNextQueueCommand) {
    auto caller = ofdmSettingsFor("VE2ABC", 1);
    auto peer = ofdmSettingsFor("W1AW", 2);
    caller.short_attempts = 1;
    peer.short_attempts = 1;
    Station a(caller);
    Station b(peer);
    Air air{0, 11, 22};
    const Bytes first(4096, 'A');
    const Bytes second = fileOf(300, 5);
    const auto encoded = link::encodeFile(first);
    CHECK(encoded && encoded->bytes.size() < 100);
    CHECK(a.core.sendFile(first));
    CHECK(a.core.call(peer.callsign));
    CHECK(a.core.sendFile(second));
    CHECK(a.core.call(callsignOf("W2ABC")));
    checkDelivery(a, b, air, first, 1);
    CHECK(a.connected.size() == 1 && a.connected.front().short_call);
    CHECK(a.answered == 1);
    CHECK(a.core.call(peer.callsign));
    checkDelivery(a, b, air, second, 2);
}

// A full Connect after a rejected short exchange still owns the same stream.
ULTRA_TEST(aShortAttemptCarriesTheSamePreparedFileThroughLongFallback) {
    auto caller = ofdmSettingsFor("VE2ABC", 3);
    caller.short_attempts = 1;
    Station a(caller);
    Station b(ofdmSettingsFor("W1AW", 4));
    Air air{0, 31, 32};
    const Bytes first(2048, 'B');
    CHECK(a.core.sendFile(first));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(a.core.sendFile(fileOf(500, 9)));
    checkDelivery(a, b, air, first, 1);
    CHECK(a.connected.size() == 1 && !a.connected.front().short_call);
    CHECK(a.answered == 1);
}

// The dial is withdrawn before its first job reaches the radio. A call to a different
// station with an empty queue must not carry any bytes from the abandoned one.
ULTRA_TEST(aCancelledDialCannotHandItsFileToAnotherPeer) {
    Station a(ofdmSettingsFor("VE2ABC", 1));
    Station b(ofdmSettingsFor("W1AW", 2));
    Air air{0, 11, 22};
    CHECK(a.core.sendFile(fileOf(16, 5)));
    CHECK(a.core.call(callsignOf("W2ABC")));
    CHECK(a.core.hangUp());
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 90.0,
                   [&] { return a.saw(Kind::Connected) && b.saw(Kind::Connected); }) > 0.0);
    CHECK(a.answered == 0 && !a.saw(Kind::FileSent));
    CHECK(!b.saw(Kind::FileReceived));
    Bytes received;
    CHECK(!b.core.takeFile(received));
}

}  // namespace ultra::engine
