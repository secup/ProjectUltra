// Synthetic receipts and fixed station evidence. A status and its named attachment
// can contain exactly the same bytes, so their identity and boundaries both matter.

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "batch_audit.hpp"
#include "check.hpp"
#include "link/queued_content.hpp"

namespace ultra::parity {

namespace {

using Kind = engine::StationEventKind;
constexpr wire::StationHash kCaller{11};
constexpr wire::StationHash kPeer{12};
constexpr std::uint16_t kSeq = 7;
constexpr SampleTime kLimit = 200;

template <typename F>
bool rejects(F action) {
    try {
        action();
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

std::vector<BatchItem> plan(std::size_t count) {
    std::vector<BatchItem> items;
    std::uint32_t end = 0;
    for (std::size_t i = 0; i < count; ++i) {
        link::ItemMetadata meta{};
        if (i % 2 != 0) meta = {link::ContentType::File, "wx.log"};
        const std::vector<std::uint8_t> bytes{'W', 'X'};
        const auto encoded = link::encodeItem(meta, bytes);
        if (!encoded) throw std::runtime_error("cannot prepare receipt fixture");
        end += static_cast<std::uint32_t>(encoded->bytes.size());
        items.push_back({meta, bytes, end});
    }
    return items;
}

struct Call {
    std::vector<BatchItem> items;
    BatchAudit audit{items};
    StationAudit caller{true, kPeer, items.back().end};
    StationAudit peer{false, kCaller, items.back().end};
    Result result{};
    std::uint32_t prefix = 0;

    explicit Call(bool brief = true, std::size_t count = 2) : items(plan(count)) {
        if (brief) prefix = static_cast<std::uint32_t>(link::kCallsignItemBytes);
        for (auto* station : {&caller, &peer}) {
            station->seq = kSeq;
            station->rung = kOfdmRungCodes.front();
            if (brief) station->code = wire::ControlCode::Bits224;
            station->prefixed = brief;
            station->expected_end = station->bytes + prefix;
            station->identified_seq = kSeq;
        }
        result.receiver.connected = 40;
        result.sender.connected = 50;
        caller.turn = 1;
        caller.identified = brief ? -1 : 49;
        peer.identified = brief ? 70 : 39;
        peer.ack_starts = {100};
    }

    engine::StationEvent event(std::size_t i, Kind kind, SampleTime at) const {
        engine::StationEvent e{};
        e.kind = kind;
        e.peer = kind == Kind::FileSent ? kPeer : kCaller;
        e.at = at;
        e.seq = kSeq;
        e.item_end = items.at(i).end + prefix;
        return e;
    }

    engine::ReceivedItem content(std::size_t i) const {
        const auto& item = items.at(i);
        return {kCaller, kSeq, {item.metadata, item.payload, item.end + prefix}};
    }

    void observe(const engine::StationEvent& e) {
        if (e.kind == Kind::FileSent)
            audit.observe(e, caller, result.sender, kLimit);
        else
            audit.observe(e, peer, result.receiver, kLimit);
    }

    void receive(std::size_t i, SampleTime at) {
        observe(event(i, Kind::FileReceived, at));
        audit.accept(content(i), peer);
        result.matches = audit.complete(kLimit);
    }

    void confirm(std::size_t i, SampleTime at) { observe(event(i, Kind::FileSent, at)); }

    void check() const { audit.check(caller, peer, result, kLimit); }
};

}  // namespace

ULTRA_TEST(oneAckCanReleaseTheStatusAndItsAttachmentTogether) {
    for (const bool brief : {false, true}) {
        Call call(brief);
        // The caller's event queue can drain before the peer's.
        call.confirm(0, kLimit);
        CHECK(call.result.sender.successes == 0 && call.result.sender.success < 0);
        call.confirm(1, kLimit);
        call.receive(0, 90);
        CHECK(!call.result.matches && call.result.receiver.successes == 0);
        CHECK(call.result.receiver.success < 0);
        call.receive(1, 90);
        call.check();
        CHECK(call.result.matches && call.result.receiver.successes == 1);
        CHECK(call.result.sender.successes == 1 && call.result.sender.success == kLimit);
        CHECK(call.result.receiver.success == 90);
        CHECK(decide(call.result.sender, call.result.receiver, kLimit, call.result.matches)
                  .delivered);
        for (const auto& t : call.audit.times()) {
            CHECK(t.received == 90 && t.confirmed == kLimit);
        }
        CHECK(rejects([&] { call.confirm(1, kLimit); }));
        CHECK(rejects([&] { call.receive(1, 90); }));
    }
}

ULTRA_TEST(aLaterFailureLeavesTheFirstItemIntactWithoutWholeCallCredit) {
    Call call;
    call.check();
    call.receive(0, 90);
    call.check();
    call.confirm(0, 110);
    call.result.sender.failed = 170;
    call.result.receiver.disconnected = 180;
    call.check();
    const auto stamps = call.audit.times();
    CHECK(stamps[0].received == 90 && stamps[0].confirmed == 110);
    CHECK(stamps[1].received < 0 && stamps[1].confirmed < 0);
    CHECK(!call.audit.complete(kLimit) && !call.result.matches);
    CHECK(!decide(call.result.sender, call.result.receiver, kLimit, false).delivered);
    CHECK(rejects([&] { call.confirm(1, 190); }));
    CHECK(rejects([&] { call.receive(1, 190); }));
    call.result.receiver.success = 90;
    call.result.receiver.successes = 1;
    CHECK(rejects([&] { call.check(); }));
}

ULTRA_TEST(theFirstConfirmationAlsoNeedsTheRightReceiptAndAck) {
    Call call;
    call.confirm(0, 120);
    CHECK(rejects([&] { call.check(); }));
    call.receive(0, 130);
    CHECK(rejects([&] { call.check(); }));
    Call valid;
    valid.receive(0, 80);
    valid.confirm(0, 120);
    valid.receive(1, 150);
    valid.confirm(1, 170);
    valid.peer.ack_starts.push_back(160);
    valid.check();
    const auto reject = [&](auto change) {
        auto copy = valid;
        change(copy);
        CHECK(rejects([&] { copy.check(); }));
    };
    reject([](Call& c) { c.peer.ack_starts.clear(); });
    reject([](Call& c) { c.peer.ack_starts = {130, 160}; });
    reject([](Call& c) { c.peer.ack_starts = {100, 171}; });
    reject([](Call& c) { c.peer.identified = 90; });
    reject([](Call& c) { c.peer.identified_seq = kSeq - 1; });
    reject([](Call& c) { c.caller.turn = 0; });
    reject([](Call& c) { c.result.sender.success = 120; });
    reject([](Call& c) { c.result.matches = false; });
    Call full(false);
    full.receive(0, 80);
    full.caller.identified = 51;
    CHECK(rejects([&] { full.check(); }));
    full.caller.identified = 49;
    full.peer.ack_starts = {45};
    full.confirm(0, 120);
    CHECK(rejects([&] { full.check(); }));
}

// A repeated full request can leave the answerer up while the caller is still dialing.
// An empty reply during that gap can neither back nor veto a later delivery.
ULTRA_TEST(anEarlyReplyCannotHideTheAckAfterReceipt) {
    Call call(false, 1);
    call.result.sender.connected = 110;
    call.caller.identified = 109;
    call.receive(0, 130);
    call.confirm(0, 170);
    CHECK(rejects([&] { call.check(); }));
    engine::CallTrace reply{};
    reply.kind = engine::TraceKind::KeyedSpan;
    reply.key = engine::TraceKey::Ack;
    reply.call = 1;
    reply.begin = 140;
    reply.at = 150;
    call.peer.trace(reply, kLimit);
    CHECK(!rejects([&] { call.check(); }));
}

ULTRA_TEST(anAckBeforeAnAttachmentCannotConfirmIt) {
    Call call;
    call.receive(0, 80);
    call.confirm(0, 120);
    call.receive(1, 130);
    call.confirm(1, 170);
    CHECK(rejects([&] { call.check(); }));
}

ULTRA_TEST(theTwoStreamsRejectSkippedRepeatedOrMisdatedEvents) {
    Call call;
    const auto reject = [&](auto mutate) {
        auto e = call.event(0, Kind::FileReceived, 90);
        mutate(e);
        CHECK(rejects([&] { call.observe(e); }));
    };
    reject([](auto& e) { e.peer = kPeer; });
    reject([](auto& e) { ++e.seq; });
    reject([](auto& e) { e.at = 39; });
    reject([](auto& e) { e.kind = Kind::Connected; });
    reject([&](auto& e) { e.item_end -= call.prefix; });
    auto e = call.event(0, Kind::FileSent, 110);
    CHECK(rejects([&] { call.audit.observe(e, call.peer, call.result.receiver, kLimit); }));
    CHECK(rejects([&] { call.confirm(1, 150); }));
    CHECK(rejects([&] { call.receive(1, 100); }));
    call.receive(0, 90);
    call.confirm(0, 110);
    CHECK(rejects([&] { call.receive(0, 90); }));
    CHECK(rejects([&] { call.confirm(0, 110); }));
    CHECK(rejects([&] { call.receive(1, 89); }));
    CHECK(rejects([&] { call.confirm(1, 109); }));
    ++call.peer.seq;
    ++call.caller.seq;
    ++call.peer.identified_seq;
    CHECK(rejects([&] { call.receive(1, 160); }));
    CHECK(rejects([&] { call.check(); }));
}

ULTRA_TEST(eachEventPairsWithExactlyOneVerifiedQueueItem) {
    Call call;
    CHECK(rejects([&] { call.audit.accept(call.content(0), call.peer); }));
    call.observe(call.event(0, Kind::FileReceived, 90));
    CHECK(rejects([&] { call.check(); }));
    CHECK(rejects([&] { call.receive(1, 90); }));
    CHECK(rejects([&] { call.audit.accept(call.content(1), call.peer); }));
    call.audit.accept(call.content(0), call.peer);
    CHECK(rejects([&] { call.audit.accept(call.content(0), call.peer); }));
    call.observe(call.event(1, Kind::FileReceived, kLimit));
    CHECK(!call.audit.complete(kLimit));
    const auto reject = [&](auto mutate) {
        auto item = call.content(1);
        mutate(item);
        CHECK(rejects([&] { call.audit.accept(item, call.peer); }));
    };
    reject([](auto& item) { ++item.seq; });
    reject([](auto& item) { item.peer = kPeer; });
    reject([](auto& item) { item.content.metadata.name = "other.log"; });
    reject([](auto& item) { item.content.metadata.type = link::ContentType::Message; });
    reject([](auto& item) { ++item.content.bytes[0]; });
    reject([](auto& item) { --item.content.end; });
    call.audit.accept(call.content(1), call.peer);
    call.result.matches = call.audit.complete(kLimit);
    CHECK(call.result.matches && !call.audit.complete(kLimit - 1));
    call.check();  // lost final ACK
}

ULTRA_TEST(lookaheadItemsStillRequireTheExactAttachmentButEarnNoCredit) {
    Call call;
    call.receive(0, 90);
    call.confirm(0, 120);
    call.observe(call.event(1, Kind::FileReceived, kLimit + 1));
    auto wrong = call.content(1);
    wrong.content.metadata.name = "other.log";
    CHECK(rejects([&] { call.audit.accept(wrong, call.peer); }));
    call.audit.accept(call.content(1), call.peer);
    CHECK(!call.audit.complete(kLimit) && call.audit.complete(kLimit + 1));
    CHECK(call.result.receiver.success == kLimit + 1);
    call.check();
    auto early = call;
    early.confirm(1, kLimit);
    CHECK(rejects([&] { early.check(); }));
    call.confirm(1, kLimit + 2);
    call.check();
    CHECK(decide(call.result.sender, call.result.receiver, kLimit, false).timeout);
}

ULTRA_TEST(theBatchNeedsOneToFourIncreasingEncodedEnds) {
    for (std::size_t count = 1; count <= 4; ++count) {
        Call call(true, count);
        CHECK(call.audit.times().size() == count);
        for (std::size_t i = 0; i < count; ++i) {
            call.receive(i, 90);
            call.confirm(i, 120);
        }
        call.check();
        CHECK(call.result.sender.successes == 1 && call.result.receiver.successes == 1);
    }
    const auto empty = plan(0);
    const auto oversized = plan(5);
    CHECK(rejects([&] { (void)BatchAudit(empty); }));
    CHECK(rejects([&] { (void)BatchAudit(oversized); }));
    auto items = plan(2);
    items[1].end = items[0].end;
    CHECK(rejects([&] { (void)BatchAudit(items); }));
    items[1].end = wire::kStreamLimit + 1;
    CHECK(rejects([&] { (void)BatchAudit(items); }));
    items[1].end = wire::kStreamLimit;
    items[0].end = 0;
    CHECK(rejects([&] { (void)BatchAudit(items); }));
}

}  // namespace ultra::parity
