// A transfer that broke off goes on in the next call where it stopped (docs/design/link.md,
// Resume): two stations, the path cut in mid stream, and the same content queued again.
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <span>
#include <vector>

#include "check.hpp"
#include "engine/continuing.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "wire/continued_stream.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;
using Kind = StationEventKind;
using Bytes = std::vector<std::uint8_t>;
using Items = std::vector<Bytes>;

wire::Callsign calledStation() {
    return callsignOf("W1AW");
}

StationSettings radio(const char* callsign, std::uint64_t seed) {
    StationSettings settings = ofdmSettingsFor(callsign, seed);
    settings.short_attempts = 1;  // the first call may be short: only a continued one must be long
    return settings;
}

struct Pair {
    Station a{radio("VE2ABC", 7)};
    Station b{radio("W1AW", 8)};
    Air air{0, 71, 72};
    std::uint32_t calls = 0;

    void queue(const Bytes& content) { CHECK(a.core.queueItem(calledStation(), {}, content)); }
    void call() { CHECK(a.core.call(calledStation(), ++calls)); }
    // Plays until A had `answers` more of its bursts answered.
    void untilAnswered(int answers) {
        const int before = a.answered;
        const SampleTime limit = air.at + kLinkLost;
        while (a.answered < before + answers && air.at < limit)
            step(a, b, air, air.level);
        CHECK(a.answered == before + answers);
    }
    // A stops at once; the other end hears no more of it.
    void breakOff() {
        CHECK(a.core.abort());
        for (int period = 0; period < 300; ++period)
            step(a, b, air, air.level);
        CHECK(a.count(Kind::TransferFailed) == 1);
    }
    // The next call, whole; how many DATA frames A sent in it.
    std::uint32_t callAgain() {
        const std::size_t before = a.data_frames_sent.size();
        const auto ended = a.count(Kind::Disconnected);
        call();
        CHECK(runUntil(a, b, air, 400.0, [&] { return a.count(Kind::Disconnected) == ended + 1; }) >
              0.0);
        return std::accumulate(a.data_frames_sent.begin() + static_cast<std::ptrdiff_t>(before),
                               a.data_frames_sent.end(), std::uint32_t{0});
    }
    Items received() {
        Items all;
        for (ReceivedItem got; b.core.takeItem(got);)
            all.push_back(got.content.bytes);
        return all;
    }
};

// The DATA frames a call that nothing breaks takes for `items`.
std::uint32_t framesFor(const Items& items) {
    Pair whole;
    for (const Bytes& item : items)
        whole.queue(item);
    const std::uint32_t frames = whole.callAgain();
    CHECK(whole.received() == items);
    return frames;
}

}  // namespace

ULTRA_TEST(aFileGoesOnWhereTheLostCallStopped) {
    const Bytes file = fileOf(12000, 3);
    Pair p;
    p.queue(file);
    p.call();
    p.untilAnswered(2);
    p.breakOff();
    CHECK(p.received().empty());
    p.queue(file);
    // B still holds the first call: the redial replaces it.
    const std::uint32_t rest = p.callAgain();
    CHECK(rest > 0 && rest < framesFor({file}) * 3 / 4);
    CHECK(p.received() == Items{file});
    CHECK(p.a.count(Kind::FileSent) == 1 && p.a.count(Kind::TransferFailed) == 1);
}

// Everything arrived but the last answer: the next call learns so, and nothing goes twice.
ULTRA_TEST(aStreamThatArrivedWholeIsToldSentAndNotDeliveredTwice) {
    const Bytes file = fileOf(6000, 4);
    Pair p;
    p.queue(file);
    p.call();
    p.untilAnswered(1);
    while (!p.b.saw(Kind::FileReceived) && p.air.at < kLinkLost)
        step(p.a, p.b, p.air, p.air.level);
    p.a.deaf_to_peer = true;
    for (int period = 0; period < 100; ++period)
        step(p.a, p.b, p.air, p.air.level);
    p.breakOff();
    p.a.deaf_to_peer = false;
    CHECK(p.received() == Items{file} && !p.a.saw(Kind::FileSent));
    p.queue(file);
    CHECK(p.callAgain() == 0);
    CHECK(p.a.saw(Kind::FileSent) && p.received().empty());
}

// Other content for the same station starts as any does, and is not taken for the rest.
ULTRA_TEST(otherContentStartsAnew) {
    Pair p;
    p.queue(fileOf(6000, 3));
    p.call();
    p.untilAnswered(2);
    p.breakOff();
    const Bytes other = fileOf(1500, 5);
    p.queue(other);
    CHECK(p.callAgain() > 0);
    CHECK(p.received() == Items{other} && p.a.count(Kind::FileSent) == 1);
}

// The first item has its receipt: it stays sent once, the second goes on, the third follows.
ULTRA_TEST(aBatchGoesOnFromItsFirstItemWithoutAReceipt) {
    const Bytes first = fileOf(200, 6);
    const Bytes second = fileOf(12000, 7);
    const Bytes third = fileOf(300, 8);
    Pair p;
    p.queue(first);
    p.queue(second);
    p.call();
    p.untilAnswered(2);
    CHECK(p.a.count(Kind::FileSent) == 1);
    p.breakOff();
    CHECK(p.received() == Items{first});
    p.queue(second);
    p.queue(third);
    const std::uint32_t rest = p.callAgain();
    CHECK(rest > 0 && rest < framesFor({second, third}) * 3 / 4);
    CHECK(p.received() == (Items{second, third}) && p.a.count(Kind::FileSent) == 3);
}

// An item with its receipt, sent again on purpose, is a new one: it arrives again.
ULTRA_TEST(aRepeatedMessageIsNoContinuation) {
    const Bytes message = fileOf(200, 6);
    Pair p;
    p.queue(message);
    p.queue(fileOf(12000, 7));
    p.call();
    p.untilAnswered(2);
    p.breakOff();
    CHECK(p.received() == Items{message});
    p.queue(message);
    CHECK(p.callAgain() > 0);
    CHECK(p.received() == Items{message});
}

// A second break: the third call goes on from where the second stopped.
ULTRA_TEST(aFileGoesOnThroughTwoLostCalls) {
    const Bytes file = fileOf(12000, 9);
    Pair p;
    p.queue(file);
    p.call();
    p.untilAnswered(2);
    CHECK(p.a.core.abort());
    for (int period = 0; period < 300; ++period)
        step(p.a, p.b, p.air, p.air.level);
    p.queue(file);
    p.call();
    p.untilAnswered(2);
    CHECK(p.a.core.abort());
    for (int period = 0; period < 300; ++period)
        step(p.a, p.b, p.air, p.air.level);
    CHECK(p.a.count(Kind::TransferFailed) == 2);
    p.queue(file);
    const std::uint32_t rest = p.callAgain();
    CHECK(rest > 0 && rest < framesFor({file}) / 2);
    CHECK(p.received() == Items{file});
}

// A station with nothing of the stream, or with another under the same callsign, starts it anew.
ULTRA_TEST(aStreamIsOnlyGoneOnWithWhereItsAcknowledgedBytesMatch) {
    const Bytes bytes = fileOf(500, 1);
    Continuing kept;
    const auto caller = wire::hashCallsign(callsignOf("VE2ABC"));
    wire::Connect connect{};
    connect.payload_bytes = 400;
    connect.continued = wire::ContinuedStream{
        .start = 200, .held = 300, .crc = wire::crc32c(std::span(bytes).first(300))};
    CHECK(kept.heldFor(caller, connect) == 0);
    kept.keep(caller, link::KeptStream{.bytes = bytes, .delivered = 200});
    CHECK(kept.heldFor(caller, connect) == 500);
    CHECK(kept.heldFor(wire::hashCallsign(calledStation()), connect) == 0);
    connect.payload_bytes = 250;  // it ends before what is held
    CHECK(kept.heldFor(caller, connect) == 450);
    ++connect.continued->crc;
    CHECK(kept.heldFor(caller, connect) == 0);
    --connect.continued->crc;
    kept.forget(caller);
    CHECK(kept.heldFor(caller, connect) == 0);
}

}  // namespace ultra::engine
