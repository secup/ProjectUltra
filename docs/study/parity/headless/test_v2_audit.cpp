// Synthetic station events and trace records only. No simulated channel.
#include <cstdint>
#include <stdexcept>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "v2_audit.hpp"
#include "v2_bounds.hpp"

namespace ultra::parity {

namespace {

using Kind = engine::StationEventKind;
using Job = session::ControlJob;
using engine::TraceAnchor;
using engine::TraceKey;
using engine::TraceKind;

constexpr SampleTime kLimit = samplesFromMs(60'000);
constexpr wire::StationHash kCaller{11}, kPeer{12};

template <class F>
bool rejects(F check) {
    try {
        check();
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

engine::StationEvent event(Kind kind, wire::StationHash peer, SampleTime at,
                           std::uint16_t seq = 2) {
    engine::StationEvent e{};
    e.kind = kind;
    e.at = at;
    e.peer = peer;
    e.seq = seq;
    return e;
}

engine::StationEvent connect(wire::StationHash peer, bool brief, SampleTime at,
                             std::uint16_t seq = 2) {
    auto e = event(Kind::Connected, peer, at, seq);
    e.data_rung = kOfdmRungCodes.front();
    e.short_call = brief;
    if (brief) e.short_code = wire::ControlCode::Bits224;
    return e;
}

void transmit(StationAudit& station, End& end, Job job, SampleTime at) {
    auto e = event(Kind::ControlSent, kPeer, at);
    e.control = job;
    station.observe(e, end, kLimit);
}

engine::CallTrace keyed(TraceKey key, SampleTime begin, SampleTime end, std::uint32_t call = 1) {
    engine::CallTrace row{};
    row.kind = TraceKind::KeyedSpan;
    row.call = call;
    row.seq = 2;
    row.key = key;
    row.begin = begin;
    row.at = end;
    return row;
}

void burst(StationAudit& station, TraceAnchor anchor, SampleTime delta = 0,
           SampleTime cutoff = kLimit, std::uint32_t generation = 1,
           sync::ChirpLength chirp = sync::ChirpLength::Full) {
    auto data = keyed(TraceKey::None, 0, 0, generation);
    data.kind = TraceKind::DataKeyDown;
    data.rung = anchor == TraceAnchor::None ? kRobustRungCodes.front() : kOfdmRungCodes.front();
    data.turn = station.turn + 1;
    const SampleTime begin = station.last_end + 201;
    data.count = static_cast<std::uint16_t>(engine::dataWindow(Band::Wide, data.rung));
    data.anchor = anchor;
    data.chirp = chirp;
    data.at = begin + delta +
              engine::dataBurstSamples(Band::Wide, data.rung, data.count,
                                       anchor != TraceAnchor::Omitted, chirp);
    station.trace(keyed(TraceKey::Data, begin, data.at, generation), cutoff);
    station.trace(data, cutoff);
    station.drained(0, 0, false);
}

struct Exchange {
    StationAudit caller{true, kPeer, 123};
    StationAudit peer{false, kCaller, 123};
    Result result{};

    void receive(bool brief) {
        if (brief || result.receiver.connected >= 0) {
            transmit(caller, result.sender, Job::CallSignature, 5);
            transmit(caller, result.sender, Job::ShortConnect, 8);
        }
        if (!brief) {
            transmit(caller, result.sender, Job::Connect, 20);
            peer.observe(event(Kind::PeerIdentified, kCaller, 40), result.receiver, kLimit);
            // On fallback the old short exchange can end after the new proof arrives.
            if (result.receiver.connected >= 0)
                peer.observe(event(Kind::Disconnected, kCaller, 50, 1), result.receiver, kLimit);
            caller.observe(event(Kind::PeerIdentified, kPeer, 80), result.sender, kLimit);
        }
        peer.observe(connect(kCaller, brief, 70), result.receiver, kLimit);
        caller.observe(connect(kPeer, brief, 90), result.sender, kLimit);
        burst(caller, TraceAnchor::Kept);
        if (brief)
            peer.observe(event(Kind::PeerIdentified, kCaller, kLimit - 40), result.receiver,
                         kLimit);
        auto received = event(Kind::FileReceived, kCaller, kLimit - 30);
        received.item_end = brief ? 141 : 123;  // 18-byte caller item on the short call
        peer.observe(received, result.receiver, kLimit);
        result.matches = true;
    }

    void confirm() {
        peer.trace(keyed(TraceKey::Ack, kLimit - 20, kLimit - 10), kLimit);
        auto sent = event(Kind::FileSent, kPeer, kLimit);
        sent.item_end = caller.expected_end;
        caller.observe(sent, result.sender, kLimit);
    }

    void check() const { checkReceipts(caller, peer, result, kLimit); }
};

}  // namespace

ULTRA_TEST(aFullRetryAfterLostFrameFourUsesTheFinalExchange) {
    Exchange e;
    e.peer.observe(connect(kCaller, true, 10, 1), e.result.receiver, kLimit);
    e.peer.trace(keyed(TraceKey::Ack, 20, 30), kLimit);
    e.receive(false);
    CHECK(e.peer.ack_starts.empty());
    e.confirm();
    e.check();
    CHECK(e.result.receiver.connected == 70 && e.result.receiver.disconnected < 0);
    CHECK(e.peer.seq == 2 && e.peer.expected_end == 123);
    CHECK(e.caller.evidence.fallback && e.caller.evidence.setup == "fallback");
    CHECK(e.caller.evidence.stream_bytes == 123);
    e.peer.identified_seq = 1;
    CHECK(rejects([&] { e.check(); }));
}

ULTRA_TEST(aShortCallNeedsTheCurrentCallersNameAndMatchingSetups) {
    Exchange e;
    e.receive(true);
    e.confirm();
    e.check();
    CHECK(e.peer.expected_end == 141);
    CHECK(!e.caller.evidence.fallback && e.caller.evidence.setup == "short");
    CHECK(e.caller.evidence.stream_bytes == 141);
    auto reject = [&](auto mutate) {
        auto copy = e;
        mutate(copy.peer);
        CHECK(rejects([&] { copy.check(); }));
    };
    reject([](StationAudit& s) { s.seq = 1; });
    reject([](StationAudit& s) { s.code = wire::ControlCode::Bits336; });
    reject([](StationAudit& s) { s.rung = kRobustRungCodes.front(); });
    reject([](StationAudit& s) { s.identified = -1; });
    reject([](StationAudit& s) { s.identified = 20; });
    reject([](StationAudit& s) { s.ack_starts = {100}; });
    // An ACK before the name asks for it again. It backs no content, and spoils none.
    auto asked = e;
    asked.peer.ack_starts.insert(asked.peer.ack_starts.begin(), 100);
    asked.check();
    CHECK(rejects([&] { e.peer.observe(connect(kPeer, true, 20), e.result.receiver, kLimit); }));
    auto wrong = event(Kind::FileReceived, kCaller, kLimit);
    wrong.item_end = 123;
    CHECK(rejects([&] { e.peer.observe(wrong, e.result.receiver, kLimit); }));
}

ULTRA_TEST(ackSpansMustBeOrderedAndReportedByTheDeadline) {
    StationAudit peer{false, kCaller, 123};
    const auto record = [&](SampleTime begin, SampleTime end) {
        peer.trace(keyed(TraceKey::Ack, begin, end), kLimit);
    };
    CHECK(rejects([&] { record(-1, 40); }));
    CHECK(rejects([&] { record(90, 85); }));
    record(100, 110);
    CHECK(rejects([&] { record(100, 110); }));
    CHECK(rejects([&] { record(95, 120); }));
    record(130, kLimit + 1);
    CHECK(!peer.repliedBetween(120, kLimit));
    CHECK(peer.repliedBetween(90, 120));
}

ULTRA_TEST(aLookaheadItemHasNoByteCredit) {
    Exchange e;
    e.receive(false);
    const link::ItemMetadata meta{link::ContentType::File, "sample.bin"};
    const std::vector<std::uint8_t> payload{1, 2, 3};
    engine::ReceivedItem item{kCaller, 2, {meta, payload, 123}};
    CHECK(e.peer.matches(item, meta, payload, kLimit, kLimit));
    CHECK(!e.peer.matches(item, meta, payload, kLimit + 1, kLimit));
    item.content.metadata.name = "other.bin";
    CHECK(!e.peer.matches(item, meta, payload, kLimit, kLimit));
    item.content.metadata = meta;
    item.content.bytes[2] = 0;
    CHECK(!e.peer.matches(item, meta, payload, kLimit, kLimit));
}

ULTRA_TEST(onlyAnInTimeConfirmationNeedsEarlierReceipt) {
    Exchange e;
    e.check();  // no connection
    e.receive(true);
    e.check();  // receipt only, the ACK can be lost
    e.confirm();
    e.result.receiver.success = kLimit - 1;
    e.result.sender.success = kLimit - 2;
    CHECK(rejects([&] { e.check(); }));
    e.result.receiver = {};
    e.result.matches = false;
    CHECK(rejects([&] { e.check(); }));
    e.result.sender.success = kLimit + 1;
    e.check();
}

ULTRA_TEST(completedDataMustCoverEveryPlannedSample) {
    for (const auto anchor : {TraceAnchor::Kept, TraceAnchor::Omitted, TraceAnchor::None}) {
        StationAudit a{true, kPeer, 123};
        End end;
        transmit(a, end, Job::Connect, 10);
        a.observe(connect(kPeer, false, 90), end, kLimit);
        burst(a, anchor, 0, 201);  // an ongoing transmission at the cutoff
        CHECK(a.evidence.first_sent_rung == kNoRung);
        burst(a, anchor);
        CHECK(a.evidence.first_sent_rung != kNoRung);
        CHECK(rejects([&] { burst(a, anchor, -1); }));
        if (anchor == TraceAnchor::Omitted) continue;
        // Behind the short chirp the same members end sooner: whole at that length only.
        constexpr auto kShort = sync::ChirpLength::Short;
        StationAudit b{true, kPeer, 123};
        End short_end;
        transmit(b, short_end, Job::Connect, 10);
        b.observe(connect(kPeer, false, 90), short_end, kLimit);
        burst(b, anchor, 0, kLimit, 1, kShort);
        CHECK(b.evidence.first_sent_rung != kNoRung);
        CHECK(rejects([&] { burst(b, anchor, -1, kLimit, 1, kShort); }));
    }
}

ULTRA_TEST(stationFaultsAreNotRadioFailures) {
    StationAudit a{true, kPeer, 123};
    CHECK(rejects([&] { a.drained(1, 0, false); }));
    CHECK(rejects([&] { a.drained(0, 1, false); }));
    CHECK(rejects([&] { a.drained(0, 0, true); }));
    CHECK(rejects([&] { a.trace({}, kLimit); }));
    // The report of an already dropped generation carries no live burst trace.
    a.trace(keyed(TraceKey::Data, 10, 90, 0), kLimit);
    a.drained(0, 0, false);
    a.trace(keyed(TraceKey::Data, 100, 400), kLimit);
    CHECK(rejects([&] { a.drained(0, 0, false); }));
}

ULTRA_TEST(aTimedOutFallbackReportsOnlyWhatWasSentByTheDeadline) {
    StationAudit a{true, kPeer, 123};
    End end;
    transmit(a, end, Job::CallSignature, 1);
    auto late = a;
    transmit(late, end, Job::Connect, kLimit + 1);
    CHECK(!late.evidence.fallback);
    transmit(a, end, Job::Connect, kLimit);
    a.observe(connect(kPeer, false, kLimit + 1), end, kLimit);
    CHECK(end.connected > kLimit);
    CHECK(a.evidence.fallback && a.evidence.setup == "none");
    CHECK(a.evidence.picked_rung == kNoRung && a.evidence.stream_bytes == 0);
}

ULTRA_TEST(aFullRetryKeepsThePickSeparateFromTransmittedRungs) {
    StationAudit a{true, kPeer, 123};
    End end;
    transmit(a, end, Job::Connect, 10);
    transmit(a, end, Job::Connect, 20);
    a.observe(connect(kPeer, false, 90), end, kLimit);
    const auto& evidence = a.evidence;
    CHECK(!evidence.fallback && evidence.setup == "full");
    CHECK(evidence.stream_bytes == 123 && evidence.picked_rung == kOfdmRungCodes.front());
    CHECK(evidence.first_sent_rung == kNoRung);
    burst(a, TraceAnchor::None);
    burst(a, TraceAnchor::Kept);
    burst(a, TraceAnchor::Omitted);
    CHECK(evidence.first_sent_rung == kRobustRungCodes.front());
    CHECK(evidence.bursts.at(kRobustRungCodes.front().value) == 1);
    CHECK(evidence.bursts.at(kOfdmRungCodes.front().value) == 2);
}

ULTRA_TEST(aStaleGenerationOrAnotherCallerSetupCannotAddEvidence) {
    StationAudit a{true, kPeer, 123};
    End end;
    auto foreign = event(Kind::ControlSent, kCaller, 10);
    foreign.control = Job::Connect;
    CHECK(rejects([&] { a.observe(foreign, end, kLimit); }));
    transmit(a, end, Job::Connect, 10);
    a.observe(connect(kPeer, false, 90), end, kLimit);
    burst(a, TraceAnchor::Kept);
    CHECK(rejects([&] { burst(a, TraceAnchor::Kept, 0, kLimit, 2); }));
    CHECK(a.evidence.bursts.at(kOfdmRungCodes.front().value) == 1);
    CHECK(rejects([&] { a.observe(connect(kPeer, false, 200, 3), end, kLimit); }));
}

ULTRA_TEST(aTimeoutAfterSetupStillRequiresMatchingConnectedEvents) {
    Exchange e;
    transmit(e.caller, e.result.sender, Job::Connect, 10);
    e.caller.observe(connect(kPeer, false, 90), e.result.sender, kLimit);
    e.peer.observe(connect(kCaller, false, 70, 1), e.result.receiver, kLimit);
    CHECK(rejects([&] { e.check(); }));
}

ULTRA_TEST(thePolicyLabelRequiresBothConfiguredStations) {
    engine::StationSettings caller{};
    caller.ofdm_rate = engine::ofdmRatePolicy(Band::Wide);
    auto peer = caller;
    CHECK(checkedPolicy(caller, peer, Band::Wide) == "provisional");
    peer.ofdm_rate->cost.retry_up_s += 1.0;
    CHECK(rejects([&] { (void)checkedPolicy(caller, peer, Band::Wide); }));
    peer = caller;
    CHECK(rejects([&] { (void)checkedPolicy(caller, peer, Band::Narrow); }));
    caller.receiver_commands = false;
    CHECK(rejects([&] { (void)checkedPolicy(caller, peer, Band::Wide); }));
}

// The label is the requested profile's, once both stations' settings are really it.
ULTRA_TEST(theCostLabelRequiresBothConfiguredStations) {
    for (const auto& profile : kCostProfiles) {
        engine::StationSettings good{};
        setCosts(good, profile);
        CHECK(checkedCosts(good, good, profile) == profile.name);
        const auto refused = [&](auto change) {
            auto other = good;
            change(other);
            return rejects([&] { (void)checkedCosts(good, other, profile); }) &&
                   rejects([&] { (void)checkedCosts(other, good, profile); });
        };
        CHECK(refused([](auto& s) { s.render_costs.frame += 1; }));
        CHECK(refused([](auto& s) { s.decode_costs.robust.back().pass += 1; }));
        CHECK(refused([](auto& s) { s.decode_costs.ofdm.reread += 1; }));
        CHECK(refused([](auto& s) { s.frame_render_bound += 1; }));
        CHECK(refused([](auto& s) { s.render_bound += 1; }));
        CHECK(refused([](auto& s) { s.threading = engine::Threading::Threads; }));
        const auto& another =
            &profile == &kCostProfiles.front() ? kCostProfiles.back() : kCostProfiles.front();
        CHECK(refused([&](auto& s) { setCosts(s, another); }));
        CHECK(rejects([&] { (void)checkedCosts(good, good, another); }));
    }
    CHECK(costProfile("free") == &kCostProfiles.back() && !costProfile("fast"));
}

ULTRA_TEST(aCrossingCountsEachCompletedMemberAtItsOwnCapacity) {
    sweep::TransferCell cell{};
    cell.first_rung = kNoRung;
    cell.paths[0].snr_db = 0;
    StationAudit a{true, kPeer, 123};
    End end;
    transmit(a, end, Job::Connect, 10);
    a.observe(connect(kPeer, false, 90), end, kLimit);
    burst(a, TraceAnchor::None);
    burst(a, TraceAnchor::Kept);
    const auto limits = boundsOf(cell, a.evidence, {kLimit, false, true});
    const auto n = engine::dataWindow(Band::Wide, RungCode{1});
    const auto m = engine::dataWindow(Band::Wide, RungCode{4});
    CHECK(a.evidence.members.at(1) == n && a.evidence.members.at(4) == m);
    CHECK(limits.capacity_bytes == 50 * n + 152 * m);
    CHECK(limits.raw_bps.at(1) == 46.875 && limits.raw_bps.at(2) == 0.0);
    CHECK_NEAR(limits.raw_bps.at(4), 59.0 * 0.5 * 48000.0 / 1152.0, 1e-9);
    CHECK_NEAR(rawRate(Band::Wide, kRungs[1]), 93.75, 1e-9);
    CHECK_NEAR(rawRate(Band::Wide, kRungs[2]), 480.0 * 48000 / (121 * 1024), 1e-9);
    CHECK(limits.occupied_hz == 2765.625);
    CHECK_NEAR(limits.shannon_bps, 2765.625 * std::log2(1 + 3000 / 2765.625), 1e-9);
}

// 500 Hz: 21 carriers of 48000 / 2048 Hz, 2240-sample symbols. The spread frame is 160 blocks of 16
// slots of 2 chips of 128 samples at R1, half of them at R2. No DQPSK, and two members at most.
ULTRA_TEST(aNarrowCallIsBoundedByItsOwnBand) {
    sweep::TransferCell cell{};
    cell.band = Band::Narrow;
    cell.first_rung = kNoRung;
    cell.paths[0].snr_db = 0;
    V2Evidence e{};
    e.bursts.at(1) = e.members.at(1) = 1;
    e.bursts.at(4) = 1;
    e.members.at(4) = 2;
    const Verdict open{kLimit, true, false};
    const auto limits = boundsOf(cell, e, open);
    CHECK(limits.occupied_hz == 492.1875 && limits.capacity_bytes == 50 + 2 * 152);
    CHECK_NEAR(limits.shannon_bps, 492.1875 * std::log2(1 + 3000 / 492.1875), 1e-9);
    CHECK_NEAR(limits.raw_bps.at(1), 480.0 * 48000 / 655'360, 1e-9);
    CHECK_NEAR(rawRate(Band::Narrow, kRungs[1]), 480.0 * 48000 / 327'680, 1e-9);
    CHECK_NEAR(limits.raw_bps.at(4), 21.0 * 0.5 * 48000 / 2240, 1e-9);
    e.members.at(4) = 3;
    CHECK(rejects([&] { (void)boundsOf(cell, e, open); }));
    e.members.at(4) = 2;
    e.bursts.at(3) = e.members.at(3) = 1;
    CHECK(rejects([&] { (void)boundsOf(cell, e, open); }));
}

ULTRA_TEST(onlyConfirmedStreamBytesCanEarnCreditWithinPhysicalLimits) {
    sweep::TransferCell cell{};
    cell.first_rung = kNoRung;
    cell.paths[0].snr_db = 10;
    V2Evidence e{};
    e.bursts.at(2) = 1;
    e.members.at(2) = 1;
    e.stream_bytes = 50;
    const Verdict delivered{kLimit, false, true};
    CHECK(boundsOf(cell, e, delivered).capacity_bytes == 50);
    e.stream_bytes = 51;
    CHECK(rejects([&] { (void)boundsOf(cell, e, delivered); }));
    CHECK(boundsOf(cell, e, {kLimit, true, false}).capacity_bytes == 50);
    e.stream_bytes = 50;
    CHECK(rejects([&] { (void)boundsOf(cell, e, {samplesFromMs(4000), false, true}); }));
    e.members.at(2) = 0;
    CHECK(rejects([&] { (void)boundsOf(cell, e, delivered); }));
    e.members.at(2) = 100;
    CHECK(rejects([&] { (void)boundsOf(cell, e, delivered); }));
    // The encoded stream fits the member and the raw rate but exceeds Shannon.
    e = {};
    e.bursts.at(4) = e.members.at(4) = 1;
    e.stream_bytes = 150;
    cell.paths[0].snr_db = -12;
    CHECK(rejects([&] { (void)boundsOf(cell, e, {samplesFromMs(2000), false, true}); }));
}

}  // namespace ultra::parity
