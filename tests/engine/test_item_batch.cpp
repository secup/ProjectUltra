#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "check.hpp"
#include "engine/receiver_gate.hpp"
#include "engine/station_core.hpp"
#include "link/callsign_item.hpp"
#include "link/item_metadata.hpp"
#include "link/queued_content.hpp"
#include "station_pair.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;
using Kind = StationEventKind;
using Type = link::ContentType;
using Bytes = std::vector<std::uint8_t>;

struct Message {
    link::ItemMetadata meta;
    Bytes body;
};

std::uint32_t sizeOf(const Message& message) {
    const auto record = link::encodeItem(message.meta, message.body);
    CHECK(record.has_value());
    return record ? static_cast<std::uint32_t>(record->bytes.size()) : 0;
}

void verifyGroup(Station& a, Station& b, const std::vector<Message>& group, bool short_call) {
    CHECK(a.connected.size() == 1 && b.connected.size() == 1);
    CHECK(a.failed_why.empty() && b.failed_why.empty());
    CHECK(a.taken == std::vector{static_cast<std::uint32_t>(group.size())} && b.taken.empty());
    CHECK(a.items.size() == group.size() && b.items.size() == group.size());
    if (a.connected.empty() || a.items.size() != group.size() || b.items.size() != group.size())
        return;
    CHECK(a.connected.front().short_call == short_call);
    CHECK(a.connected.front().dial == 1 && b.connected.front().dial == 0);
    const auto seq = a.connected.front().seq;
    std::uint32_t end = short_call ? link::kCallsignItemBytes : 0;
    ReceivedItem got;
    for (std::size_t i = 0; i < group.size(); ++i) {
        const auto& message = group[i];
        end += sizeOf(message);
        CHECK(a.items[i].kind == Kind::FileSent && a.items[i].seq == seq);
        CHECK(b.items[i].kind == Kind::FileReceived && b.items[i].seq == seq);
        CHECK(a.items[i].item_end == end && b.items[i].item_end == end);
        CHECK(a.items[i].peer == wire::hashCallsign(callsignOf("W1AW")));
        CHECK(b.items[i].peer == wire::hashCallsign(callsignOf("VE2ABC")));
        CHECK(b.core.takeItem(got) && got.seq == seq && got.peer == b.items[i].peer);
        CHECK(got.from == callsignOf("VE2ABC"));
        CHECK(got.content.end == end && got.content.bytes == message.body);
        CHECK(got.content.metadata.name == message.meta.name);
        CHECK(got.content.metadata.type == message.meta.type);
    }
    CHECK(!b.core.takeItem(got));
}

void deliverGroup(const std::vector<Message>& group, bool short_call, RungCode rung) {
    auto caller = settingsFor("VE2ABC", 7);
    auto peer = settingsFor("W1AW", 8);
    caller.short_attempts = peer.short_attempts = short_call ? 1 : 0;
    caller.data_rung = peer.data_rung = rung;
    Station a(caller);
    Station b(peer);
    Air air{0, 71, 72};
    for (const auto& msg : group)
        CHECK(a.core.queueItem(peer.callsign, msg.meta, msg.body));
    CHECK(a.core.call(peer.callsign));
    CHECK(runUntil(a, b, air, 240.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    verifyGroup(a, b, group, short_call);
    if (a.items.size() != group.size()) return;
    if (isOfdm(rung)) {
        CHECK(a.answered == 1);
        CHECK(a.items.front().at == a.items.back().at);
    } else {
        CHECK(a.answered > 1);
        CHECK(a.items.front().at < a.items.back().at);
    }
}

}  // namespace

ULTRA_TEST(aFileAndTwoMessagesShareOneCallAndHaveSeparateReceipts) {
    const std::vector<Message> group{
        {{}, {'K', '?'}}, {{Type::File, "forecast.txt"}, Bytes(4096, 'A')}, {{}, {}}};
    deliverGroup(group, true, RungCode{5});
    deliverGroup(group, false, RungCode{5});
}

// What a stopped station still had to tell comes when the frontend looks again, whole.
ULTRA_TEST(aStoppedStationStillTellsWhatHappened) {
    auto settings = ofdmSettingsFor("W1AW", 8);
    settings.threading = Threading::Threads;
    StationCore core(settings);
    core.start();
    core.stop();
    constexpr std::uint32_t kMany = 10'000;  // past the event queue
    for (std::uint32_t i = 0; i < kMany; ++i) {
        StationEvent event{};
        event.kind = Kind::FileReceived;
        event.item_end = i;
        ReceiverGate::emit(core, std::move(event));
    }
    std::array<StationEvent, 64> got{};
    std::uint32_t next = 0;
    for (std::size_t n = core.poll(got); n != 0; n = core.poll(got))
        for (const StationEvent& event : std::span(got).first(n))
            CHECK(event.item_end == next++);
    CHECK(next == kMany);
}

ULTRA_TEST(aFirstReceiptCanArriveBeforeTheRestOfTheBatchOnRobust) {
    const std::vector<Message> group{{{}, {'Q'}}, {{Type::Opaque, ""}, fileOf(210, 9)}};
    deliverGroup(group, true, RungCode{2});
}

// Addressing the sender's queue by the hash would leak the twin's message into W1AW's call.
ULTRA_TEST(queuedContentStaysWithItsFullCallsignThroughAHashCollisionAndABusyDial) {
    const auto caller = ofdmSettingsFor("VE2ABC", 7);
    const auto peer = ofdmSettingsFor("W1AW", 8);
    const auto twin = callsignOf("N15TJZU");
    CHECK(wire::hashCallsign(peer.callsign) == wire::hashCallsign(twin));
    Station a(caller);
    Station b(peer);
    Air air{0, 71, 72};
    CHECK(!a.core.queueItem(caller.callsign, {}, Bytes{0}));
    CHECK(!a.core.queueItem(peer.callsign, {Type::File, "../bad"}, Bytes{1}));
    CHECK(a.core.queueItem(twin, {}, Bytes{2}));
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{3}));
    CHECK(a.core.call(peer.callsign));
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{4}));
    CHECK(a.core.call(twin));
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    verifyGroup(a, b, {{{}, {3}}}, false);
    CHECK(a.core.call(peer.callsign));
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.count(Kind::Disconnected) == 2; }) > 0.0);
    CHECK(a.items.size() == 2 && b.items.size() == 2);
    Bytes bytes;
    CHECK(b.core.takeFile(bytes) && bytes == Bytes{4});
    CHECK(!b.core.takeFile(bytes));
}

// A dial abandoned in the same control step as the next one: the batch it took belongs to its own
// callsign, never to the next dial's peer.
ULTRA_TEST(aBatchTakenByAnAbandonedDialNeverReachesTheNextPeer) {
    const auto caller = ofdmSettingsFor("VE2ABC", 7);
    const auto peer = ofdmSettingsFor("W1AW", 8);
    Station a(caller);
    Station b(peer);
    Air air{0, 71, 72};
    CHECK(a.core.queueItem(callsignOf("K1ABC"), {}, Bytes{9}));
    CHECK(a.core.call(callsignOf("K1ABC")));
    CHECK(a.core.hangUp());
    CHECK(a.core.call(peer.callsign));
    // The call carries nothing: within a minute B connects and receives no item.
    CHECK(runUntil(a, b, air, 60.0, [&] { return !b.items.empty(); }) < 0.0);
    CHECK(a.connected.size() == 1 && b.connected.size() == 1);
    CHECK(a.items.empty() && b.items.empty() && a.taken.empty());
    ReceivedItem none;
    CHECK(!b.core.takeItem(none));
}

// Crossed dials: the station that answers was calling too. Its batch never reached the air, so it
// stays queued, ahead of what it queued later, for that callsign's next call: nothing is lost and
// nothing is sent twice.
ULTRA_TEST(aCrossedCallKeepsTheAnswerersBatchQueuedInOrder) {
    const auto ve = ofdmSettingsFor("VE2ABC", 7);
    const auto w = ofdmSettingsFor("W1AW", 8);
    Station a(ve);
    Station b(w);
    Air air{0, 71, 72};
    CHECK(a.core.queueItem(w.callsign, {}, Bytes{'a'}) &&
          b.core.queueItem(ve.callsign, {}, Bytes{'b'}));
    CHECK(a.core.call(w.callsign) && b.core.call(ve.callsign));
    CHECK(a.core.queueItem(w.callsign, {}, Bytes{'A'}) &&
          b.core.queueItem(ve.callsign, {}, Bytes{'B'}));
    const auto received = [](const Station& s) {
        return std::ranges::count(s.items, Kind::FileReceived, &StationEvent::kind);
    };
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return received(a) + received(b) == 1 && a.saw(Kind::Disconnected) &&
                     b.saw(Kind::Disconnected);
          }) > 0.0);
    // The caller's batch was its first item; the answerer received it and sent nothing.
    Station& answerer = received(a) == 1 ? a : b;
    Station& caller = received(a) == 1 ? b : a;
    const Bytes answerer_first = &answerer == &a ? Bytes{'a'} : Bytes{'b'};
    const Bytes answerer_later = &answerer == &a ? Bytes{'A'} : Bytes{'B'};
    CHECK(caller.taken == std::vector<std::uint32_t>{1} && answerer.taken.empty());
    CHECK(caller.connected.back().dial == 1 && answerer.connected.back().dial == 0);
    ReceivedItem got;
    CHECK(answerer.core.takeItem(got) &&
          got.content.bytes == (&answerer == &a ? Bytes{'b'} : Bytes{'a'}));
    CHECK(!answerer.core.takeItem(got) && !caller.core.takeItem(got));

    CHECK(answerer.core.call(&answerer == &a ? w.callsign : ve.callsign));
    CHECK(runUntil(a, b, air, 300.0, [&] { return received(caller) == 2; }) > 0.0);
    CHECK(caller.core.takeItem(got) && got.content.bytes == answerer_first);
    CHECK(caller.core.takeItem(got) && got.content.bytes == answerer_later);
    CHECK(!caller.core.takeItem(got));
}

// What is dropped while a dial is under way is only what that dial has not announced.
ULTRA_TEST(aDropLeavesTheAnnouncedBatchAndOtherCallsignsAlone) {
    const auto peer = ofdmSettingsFor("W1AW", 8);
    const auto twin = callsignOf("N15TJZU");  // the peer's address
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(peer);
    Air air{0, 71, 72};
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{1}) && a.core.call(peer.callsign));
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{2}) && a.core.dropItems(twin));
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{3}) && a.core.dropItems(peer.callsign));
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    verifyGroup(a, b, {{{}, {1}}}, false);
    // Nothing is left for the next call but what is queued after the drop.
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{4}) && a.core.call(peer.callsign));
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.count(Kind::Disconnected) == 2; }) > 0.0);
    Bytes bytes;
    CHECK(b.core.takeFile(bytes) && bytes == Bytes{4} && !b.core.takeFile(bytes));
}

// A dial given up in the same control step holds nothing back from the drop, nor counts what is
// queued after it as its own.
ULTRA_TEST(aDropBehindAHangUpTakesTheWholeQueue) {
    const auto peer = ofdmSettingsFor("W1AW", 8);
    Station a(ofdmSettingsFor("VE2ABC", 7));
    Station b(peer);
    Air air{0, 71, 72};
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{1}) && a.core.call(peer.callsign));
    CHECK(a.core.hangUp() && a.core.dropItems(peer.callsign));
    CHECK(a.core.queueItem(peer.callsign, {}, Bytes{2}) && a.core.call(peer.callsign));
    CHECK(runUntil(a, b, air, 150.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    verifyGroup(a, b, {{{}, {2}}}, false);
}

ULTRA_TEST(aSlowFrontendDrainsAnAcceptedBatchInOrderWithoutASecondTransmission) {
    const auto peer = ofdmSettingsFor("W1AW", 2);
    Station a(ofdmSettingsFor("VE2ABC", 1));
    Station b(peer);
    Air air{0, 11, 22};
    constexpr std::uint8_t kCount = 7;
    for (std::uint8_t i = 0; i < kCount; ++i)
        CHECK(a.core.queueItem(peer.callsign, {}, Bytes{i}));
    CHECK(a.core.call(peer.callsign));
    CHECK(runUntil(a, b, air, 180.0, [&] { return b.saw(Kind::Disconnected); }) > 0.0);
    CHECK(a.items.size() == kCount && a.answered == 1);
    // Every one is told ahead of the call's end, with none taken yet: the sender holds its receipt.
    CHECK(b.items.size() == kCount && b.events.back() == Kind::Disconnected);
    for (std::uint8_t i = 0; i < kCount; ++i) {
        ReceivedItem item;
        CHECK(b.core.takeItem(item) && item.content.bytes == Bytes{i});
        step(a, b, air, air.level);
    }
    CHECK(b.items.size() == kCount);
    ReceivedItem none;
    CHECK(!b.core.takeItem(none));
}

}  // namespace ultra::engine
