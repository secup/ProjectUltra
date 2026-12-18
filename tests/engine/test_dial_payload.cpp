#include <cstdint>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "link/file_stream.hpp"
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

}  // namespace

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
