// Frame 3 after one unanswered first burst (session.md): a callee that read the burst keys its ACK
// again, one that did not answers with frame 4 and the same items go anew, and silence brings the
// full Connect. Whatever was lost, each item arrives once and nothing is reported failed.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/item_metadata.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Job = session::ControlJob;
using Files = std::vector<std::vector<std::uint8_t>>;

StationSettings autoSettings(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    return settings;
}

std::vector<Job> controlsOf(const Station& station) {
    std::vector<Job> kinds;
    kinds.reserve(station.controls_sent.size());
    for (const StationEvent& sent : station.controls_sent)
        kinds.push_back(sent.control);
    return kinds;
}

std::ptrdiff_t dataSent(const Station& station) {
    return std::ranges::count_if(station.data_frames_sent, [](auto n) { return n > 0; });
}

link::ItemMetadata named() {
    return {.type = link::ContentType::File, .name = "a"};
}

struct Pair {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    Air air{0, 11, 22, kQuiet};

    template <typename Done>
    void until(double seconds, Done done) {
        CHECK(runUntil(a, b, air, seconds, done) >= 0);
    }

    // To the caller's first burst whole on the air, its files queued; `lost` hides it from B.
    void open(const Files& files, bool lost) {
        for (const auto& file : files)
            CHECK(a.core.queueItem(callsignOf("W1AW"), named(), file));
        CHECK(a.core.call(callsignOf("W1AW")));
        until(60, [&] { return !b.controls_sent.empty() && !b.core.transmitting(); });
        b.deaf_to_peer = lost;
        until(60, [&] { return dataSent(a) == 1; });
    }

    void untilSent(Job kind) {
        until(60, [&] { return controlsOf(a).back() == kind; });
    }

    // Every file once and in order, one Connected at each end, no failure, no key-down over the
    // peer's.
    void delivered(const Files& files) {
        const auto count = static_cast<std::ptrdiff_t>(files.size());
        until(200, [&] { return a.count(StationEventKind::FileSent) == count; });
        ReceivedItem got;
        for (const auto& file : files)
            CHECK(b.core.takeItem(got) && got.content.bytes == file);
        CHECK(!b.core.takeItem(got));
        CHECK(a.count(StationEventKind::Connected) == 1);
        CHECK(b.count(StationEventKind::Connected) == 1);
        CHECK(a.failed_why.empty() && b.failed_why.empty());
        std::size_t both = 0;
        for (std::size_t i = 0; i < std::min(a.air.size(), b.air.size()); ++i)
            both += a.air[i] != 0.0F && b.air[i] != 0.0F;
        CHECK(both == 0);
    }
};

}  // namespace

// One slot, and a stream of several: the ACK again, no DATA twice, no frame 4.
ULTRA_TEST(aLostAnswerToAFirstBurstIsKeyedAgainForFrame3) {
    for (const std::size_t bytes : {std::size_t{60}, std::size_t{4000}}) {
        Pair pair;
        const Files files{fileOf(bytes, 7)};
        pair.open(files, false);
        pair.a.deaf_to_peer = true;
        pair.untilSent(Job::ShortConnect);
        const std::ptrdiff_t bursts = dataSent(pair.a);
        CHECK(bursts == 1);
        pair.a.deaf_to_peer = false;
        pair.delivered(files);
        CHECK((controlsOf(pair.a) ==
               std::vector{Job::CallSignature, Job::ShortConnect, Job::Disconnect}));
        CHECK((controlsOf(pair.b) == std::vector{Job::AnswerSignature, Job::Ident}));
        if (bytes == 60) CHECK(dataSent(pair.a) == 1);
    }
}

// The callee never read the burst: frame 4, and the dial's batch goes in the call it makes, all
// of it; an item queued meanwhile waits for the next dial. A call that is up with nothing to send
// would look healthy.
ULTRA_TEST(aFirstBurstNeverReadGoesAnewBehindFrame4) {
    Pair pair;
    const Files files{fileOf(60, 7), fileOf(45, 8)};
    pair.open(files, true);
    pair.b.deaf_to_peer = false;
    const auto later = fileOf(50, 9);
    CHECK(pair.a.core.queueItem(callsignOf("W1AW"), named(), later));
    pair.delivered(files);
    const auto sent = controlsOf(pair.a);
    CHECK(sent.size() >= 2 && sent[1] == Job::ShortConnect);
    CHECK(std::ranges::count(sent, Job::Connect) == 0);
    CHECK((controlsOf(pair.b) ==
           std::vector{Job::AnswerSignature, Job::ShortConnectAck, Job::Ident}));
    CHECK(pair.a.core.call(callsignOf("W1AW")));
    pair.until(200, [&] { return pair.a.count(StationEventKind::FileSent) == 3; });
    ReceivedItem got;
    CHECK(pair.b.core.takeItem(got) && got.content.bytes == later);
}

// Frame 3 unanswered too, whichever side was deaf: the full Connect, and each item still once.
ULTRA_TEST(aFirstBurstAndFrame3UnansweredGiveWayToAConnect) {
    for (const bool read : {true, false}) {
        Pair pair;
        const Files files{fileOf(60, 7)};
        pair.open(files, !read);
        pair.a.deaf_to_peer = true;
        pair.untilSent(Job::ShortConnect);
        pair.b.deaf_to_peer = false;
        pair.untilSent(Job::Connect);
        pair.a.deaf_to_peer = false;
        pair.delivered(files);
        CHECK((controlsOf(pair.a) ==
               std::vector{Job::CallSignature, Job::ShortConnect, Job::Connect, Job::Disconnect}));
    }
}

// Frame 4 itself lost: the callee is in the call it named, and the full Connect at the same seq
// still delivers once.
ULTRA_TEST(aLostFrame4AfterAFirstBurstGivesWayToAConnect) {
    Pair pair;
    const Files files{fileOf(60, 7)};
    pair.open(files, true);
    pair.b.deaf_to_peer = false;
    pair.a.deaf_to_peer = true;
    pair.untilSent(Job::Connect);
    pair.a.deaf_to_peer = false;
    pair.delivered(files);
}

// Hung up while frame 3 asks: the peer may be in the call, so a Disconnect tells it, and the items
// are reported once.
ULTRA_TEST(aHangUpWhileFrame3AsksDisconnectsThePeer) {
    Pair pair;
    const Files files{fileOf(60, 7)};
    pair.open(files, false);
    pair.a.deaf_to_peer = true;
    pair.untilSent(Job::ShortConnect);
    CHECK(pair.a.core.hangUp());
    pair.until(90, [&] { return pair.b.saw(StationEventKind::Disconnected); });
    CHECK(controlsOf(pair.a).back() == Job::Disconnect);
    CHECK((pair.a.failed_why == std::vector{TransferEnd::LinkLost}));
    CHECK(pair.b.count(StationEventKind::FileReceived) == 1);
}

}  // namespace ultra::engine
