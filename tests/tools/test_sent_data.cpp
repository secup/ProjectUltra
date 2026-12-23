#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/stations.hpp"
#include "sync/burst_places.hpp"
#include "tools/raw_stream.hpp"
#include "tools/sent_data_fixture.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/peak_control.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceAnchor;
using engine::TraceKind;

using test::kLow;
using test::limits;
using test::payload;
constexpr RungCode kHigh{13};

// One reported frame, at the renderer's actual offsets. Each burst sends the same range.
void send(std::vector<CallTrace>& records, SampleTime start, RungCode rung,
          TraceAnchor anchor = TraceAnchor::Kept) {
    const auto data = rx::ofdmDataShape(phy::kWideOfdm, rung);
    const bool anchored = anchor != TraceAnchor::Omitted;
    CallTrace key{};
    key.kind = TraceKind::KeyedSpan;
    key.key = engine::TraceKey::Data;
    key.begin = start;
    key.scheduled = start;
    key.at = start + engine::dataBurstSamples(Band::Wide, rung, 1, anchored);
    records.push_back(key);
    CallTrace burst{};
    burst.kind = TraceKind::DataKeyDown;
    burst.rung = rung;
    burst.epoch = 0;
    burst.flag = data.has_value();
    burst.anchor = data ? anchor : TraceAnchor::None;
    burst.chirp_at = start;
    if (data)
        burst.chirp_at +=
            static_cast<SampleTime>(tx::ofdmBurstLayout(data->shape, 1, true, anchored).lead);
    burst.at = key.at;
    burst.count = 1;
    records.push_back(burst);
    CallTrace member{};
    member.kind = TraceKind::Member;
    member.at = key.at;
    member.length = 16;
    records.push_back(member);
}

}  // namespace

// A closed DATA key needs its report even when the transfer fails and the call's
// generation is gone. An open key supplies no report, and lookahead earns no credit.
ULTRA_TEST(aCompletedDataKeyRequiresItsBurstAndExactlyItsMembers) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    const auto end = records.front().at;
    const auto read = [](const std::vector<CallTrace>& trace, SampleTime cutoff) {
        constexpr double kPpm = 50.0;
        const AuditCall call{{trace, kPpm}, {}, rawStream(100), airSeconds(cutoff, kPpm)};
        return sentData(call, false, limits());
    };
    const auto rejected = [&](const std::vector<CallTrace>& trace) {
        try {
            (void)read(trace, end);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    auto& key = records[0];
    const auto& burst = records[1];
    auto& member = records[2];
    CHECK(read({}, end).planned.empty());
    CHECK(read({key}, end - 1).planned.empty());
    CHECK(read(records, end).members.size() == 1);
    CHECK(rejected({key}));
    CHECK(rejected({key, member}));
    CHECK(rejected({key, burst}));
    CHECK(rejected({key, burst, member, member}));
    ++key.call;
    CHECK(rejected(records));
    --key.call;
    --key.at;
    CHECK(rejected(records));
    ++key.at;
    ++member.turn;
    CHECK(rejected(records));
}

// The trace marks the descriptor itself when the chirp was omitted. Count a frame through
// its last sample, without charging the filter tail or a chirp that never went on the air.
ULTRA_TEST(onlyAnOmittedAnchorMovesTheMemberUpToTheDescriptorEnd) {
    const auto data = rx::ofdmDataShape(phy::kWideOfdm, kLow);
    CHECK(data.has_value());
    if (!data) return;
    const auto descriptor = tx::ofdmDescriptorShape(phy::kWideOfdm);
    const auto chirp = static_cast<SampleTime>(sync::anchorSamples(sync::kWideChirp));
    for (const auto anchor :
         {TraceAnchor::Kept, TraceAnchor::BelowFloor, TraceAnchor::Late, TraceAnchor::Omitted}) {
        std::vector<CallTrace> records;
        send(records, 0, kLow, anchor);
        const auto begin = records[1].chirp_at + (anchor == TraceAnchor::Omitted ? 0 : chirp) +
                           static_cast<SampleTime>(phy::frameSamples(descriptor.shape));
        const auto end = begin + static_cast<SampleTime>(phy::frameSamples(data->shape));
        AuditCall call{
            {records}, {}, {payload(kLow), link::kFileHeaderBytes}, airSeconds(end, 0.0)};
        const auto sent = sentData(call, true, limits());
        CHECK(!sent.over_capacity && sent.capacity_bytes == call.stream.bytes());
        CHECK(sent.members.size() == 1 && sent.members.front().begin == begin &&
              sent.members.front().end == end);
        CHECK(sent.planned.size() == 1 && sent.planned.front().end == end);
        call.elapsed_s = airSeconds(end - 1, 0.0);
        CHECK(sentData(call, true, limits()).over_capacity);
    }
}

ULTRA_TEST(anOmittedAnchorRequiresAnOfdmDescriptor) {
    for (const auto rung : {kLow, kRobustRungCodes.front()}) {
        std::vector<CallTrace> records;
        send(records, 0, rung);
        records[1].anchor = TraceAnchor::Omitted;
        records[1].flag = false;
        bool rejected = false;
        try {
            (void)sentData({{records}, {}, rawStream(100), 60.0}, false, limits());
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        CHECK(rejected);
    }
}

// The same transfer crosses down and back up. Each robust burst uses two members
// so a tail between members or an OFDM descriptor on this side moves a tested edge.
ULTRA_TEST(aCrossingUsesTheLayoutOfEachTransmittedRung) {
    for (const RungCode code : kRobustRungCodes) {
        const auto* rung = rungOfCode(code);
        CHECK(rung != nullptr);
        if (!rung) return;
        const auto shape = rx::robustDataShape(*rung);
        const auto samples = static_cast<SampleTime>(
            phy::robustModem(Band::Wide, shape.modulation).frame_samples(shape.code.air_bits));
        std::vector<CallTrace> records;
        send(records, 0, kLow);
        const SampleTime start = records.back().at;
        send(records, start, code);
        records[4].count = 2;
        const SampleTime end = start + engine::dataBurstSamples(Band::Wide, code, 2);
        records[3].at = records[4].at = records[5].at = end;
        auto repeat = records[5];
        repeat.slot = 1;
        repeat.flag = true;
        records.push_back(repeat);
        send(records, end, kLow);
        const AuditCall call{{records}, {}, rawStream(100), 120.0};
        const auto sent = sentData(call, true, limits());
        CHECK(sent.members.size() == 4);
        if (sent.members.size() != 4) return;
        const auto first = start + static_cast<SampleTime>(sync::anchorSamples(sync::kWideChirp));
        CHECK(sent.members[1].begin == first && sent.members[1].end == first + samples);
        CHECK(sent.members[2].begin == first + samples &&
              sent.members[2].end == first + 2 * samples);
        CHECK(sent.members[2].end == end - static_cast<SampleTime>(tx::kPeakControlTailSamples));
        CHECK(sent.members[3].begin == end + sent.members[0].begin);
        CHECK(sent.capacity_bytes == 2 * payload(code) + 2 * payload(kLow));
    }
}

ULTRA_TEST(theCapacityFollowsEachSentRungAndStopsWhereAFrameCouldNotDecode) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    send(records, records.back().at, kHigh);
    const auto bytes = payload(kLow) + payload(kHigh);
    AuditCall call{{records}, {}, {bytes, link::kFileHeaderBytes}, 60.0};
    const auto full = sentData(call, true, limits());
    CHECK(full.members.size() == 2 && full.capacity_bytes == bytes);
    CHECK(!full.over_capacity && !full.over_shannon);
    if (full.members.size() != 2) return;
    ++call.stream.item_bytes;
    CHECK(sentData(call, true, limits()).over_capacity);
    CHECK(!sentData(call, false, limits()).over_capacity);
    const auto end = full.members.back().end;
    call.sender.clock_ppm = 50.0;
    call.elapsed_s = airSeconds(end, call.sender.clock_ppm);
    CHECK(sentData(call, true, limits()).capacity_bytes == bytes);
    call.elapsed_s = airSeconds(end - 1, call.sender.clock_ppm);
    CHECK(sentData(call, true, limits()).capacity_bytes == payload(kLow));
    call.elapsed_s = 60.0;
    // Rung 13 holds 11,664 information bits. Its 38th data symbol, the frame's 40th, takes the
    // coded bits sent from 11,454 at most to 11,766: stopped in it the frame can decode, stopped
    // before it cannot. Either way it is no sent member.
    const auto& last = full.members.back();
    constexpr SampleTime kNeeded = 39 * 1152 + 1;
    for (const SampleTime short_by : {SampleTime{0}, SampleTime{1}}) {
        for (std::size_t i = 3; i < records.size(); ++i)
            records[i].at = last.begin + kNeeded - short_by;
        const auto stopped = sentData(call, true, limits());
        CHECK(stopped.members.size() == 1);
        CHECK(stopped.capacity_bytes == (short_by == 0 ? bytes : payload(kLow)));
    }
}

// DQPSK is no 500 Hz rung: a record that names it there is refused.
ULTRA_TEST(aRungItsBandDoesNotCarryIsRefused) {
    std::vector<CallTrace> records;
    send(records, 0, RungCode{3});
    AuditCall call{{records}, {}, {payload(RungCode{3}), link::kFileHeaderBytes}, 60.0};
    CHECK(sentData(call, true, limits()).members.size() == 1);
    call.band = Band::Narrow;
    bool refused = false;
    try {
        (void)sentData(call, true, limits());
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    CHECK(refused);
}

// 480 information bits: spread's 480th data slot starts 548 slots of 192 samples in, its pilots
// among them, and DQPSK's 30th data symbol follows its reference.
ULTRA_TEST(aRobustFrameStoppedEarnsCapacityOnceItsDataCouldDecode) {
    struct Case {
        RungCode rung;
        SampleTime last_needed;
    };
    for (const Case& c :
         {Case{RungCode{1}, SampleTime{548} * 192}, Case{RungCode{2}, SampleTime{548} * 192},
          Case{RungCode{3}, SampleTime{30} * 1024}}) {
        std::vector<CallTrace> records;
        send(records, 0, c.rung);
        const AuditCall call{{records}, {}, {payload(c.rung), link::kFileHeaderBytes}, 60.0};
        const auto whole = sentData(call, true, limits());
        CHECK(whole.members.size() == 1);
        if (whole.members.size() != 1) continue;
        for (const SampleTime more : {SampleTime{0}, SampleTime{1}}) {
            for (CallTrace& record : records)
                record.at = whole.members.front().begin + c.last_needed + more;
            CHECK(sentData(call, true, limits()).capacity_bytes ==
                  (more == 0 ? 0 : payload(c.rung)));
        }
    }
}

// The decoder can recover a frame cut short on air: it earns capacity and is no sent member,
// and even a fully held byte range cannot prove a slot that never started.
ULTRA_TEST(aStoppedMemberCanBeAcknowledgedWithoutBeingASentMember) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    std::vector<CallTrace> rx(3);
    const AuditCall call{{records}, {rx}, rawStream(100), 60.0};
    const auto frame = sentData(call, false, limits()).members.at(0);
    const auto stop = frame.end - 1;
    records[0].at = records[1].at = records[2].at = stop;
    rx[0].kind = TraceKind::Accepted;
    rx[0].at = stop + 1;
    rx[0].length = records[2].length;
    rx[1].kind = TraceKind::KeyedSpan;
    rx[1].key = engine::TraceKey::Ack;
    rx[1].begin = stop + 2;
    rx[1].at = stop + 3;
    rx[2].kind = TraceKind::AckSent;
    rx[2].at = rx[1].at;
    rx[2].word_set = true;
    rx[2].word.group = 1;
    const auto partial = sentData(call, false, limits());
    CHECK(partial.members.empty() && partial.capacity_bytes == payload(kLow));
    CHECK(!checkAcks(call, partial).false_ack_s);
    --rx[0].length;
    CHECK(checkAcks(call, partial).false_ack_s.has_value());
    ++rx[0].length;
    records[0].at = records[1].at = records[2].at = frame.begin;
    CHECK(checkAcks(call, sentData(call, false, limits())).false_ack_s.has_value());
}

ULTRA_TEST(theShannonCheckUsesOriginalElapsedSecondsAndNoPartialDelivery) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    const AuditCall call{{records}, {}, rawStream(100), 20.0};
    auto bounds = limits();
    bounds.shannon_bps = 8.0 * static_cast<double>(call.stream.bytes()) / call.elapsed_s;
    CHECK(!sentData(call, true, bounds).over_shannon);
    bounds.shannon_bps = std::nextafter(bounds.shannon_bps, 0.0);
    CHECK(sentData(call, true, bounds).over_shannon);
    CHECK(!sentData(call, false, bounds).over_shannon);
}

ULTRA_TEST(bothCeilingsChargeTheCompleteCompressedStream) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    const std::vector<std::uint8_t> file(4096, 'x');
    const auto stream = encodedLayout(file, DataSetup::Full);
    CHECK(stream.bytes() < payload(kLow) && file.size() > payload(kLow));
    const AuditCall call{{records}, {}, stream, 20.0};
    auto bounds = limits();
    bounds.shannon_bps = 8.0 * static_cast<double>(stream.bytes()) / call.elapsed_s;
    const auto data = sentData(call, true, bounds);
    CHECK(!data.over_capacity && !data.over_shannon);
    bounds.shannon_bps = std::nextafter(bounds.shannon_bps, 0.0);
    CHECK(sentData(call, true, bounds).over_shannon);
    CHECK(!sentData(call, false, bounds).over_shannon);
    // A range past the compressed end can still be well inside the original file.
    records.back().offset = static_cast<std::uint32_t>(stream.bytes() - 1);
    bool refused = false;
    try {
        (void)sentData(call, false, bounds);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    CHECK(refused);
}

ULTRA_TEST(onlyAShortConnectionChargesTheCallsignAgainstCapacityAndShannon) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    AuditCall call{{records}, {}, rawStream(payload(kLow) - link::kFileHeaderBytes), 60.0};
    auto bounds = limits();
    bounds.shannon_bps = 8.0 * static_cast<double>(payload(kLow)) / call.elapsed_s;
    const auto full = sentData(call, true, bounds);
    CHECK(!full.over_capacity && !full.over_shannon);
    call.stream.setup = DataSetup::Short;
    const auto short_call = sentData(call, true, bounds);
    CHECK(short_call.over_capacity && short_call.over_shannon);
    call.stream.setup = DataSetup::Failed;
    bool refused = false;
    try {
        (void)sentData(call, false, bounds);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    CHECK(refused);
}

ULTRA_TEST(aDuplicateRequiresTheWholeRangeAcknowledgedBeforeTheKey) {
    std::vector<CallTrace> records;
    send(records, 0, kLow);
    CallTrace ack{};
    ack.kind = TraceKind::Acknowledged;
    ack.at = records.back().at + 10;
    ack.length = 16;
    records.push_back(ack);
    send(records, ack.at + 1, kLow);
    const AuditCall call{{records}, {}, rawStream(100), 60.0};
    const auto repeated = sentData(call, false, limits());
    CHECK(repeated.members.size() == 2);
    if (repeated.members.size() != 2) return;
    CHECK(!repeated.members.front().duplicate && repeated.members.back().duplicate);
    ++records[3].at;
    CHECK(!sentData(call, false, limits()).members.at(1).duplicate);
    --records[3].at;
    --records[3].length;
    CHECK(!sentData(call, false, limits()).members.at(1).duplicate);
}

ULTRA_TEST(checkingAStreamHeaderNeverAddsFileBytes) {
    FileCoverage coverage(rawStream(12));
    CHECK(coverage.acknowledge(1, link::kFileHeaderBytes).has_value());
    CHECK(coverage.covered() == 1 && !coverage.holds(0, link::kFileHeaderBytes));
    CHECK(coverage.acknowledge(0, 1).has_value());
    CHECK(coverage.covered() == 1 && coverage.holds(0, link::kFileHeaderBytes + 1));
    CHECK(!coverage.holds(0, 0));
    CHECK(!coverage.holds(1, std::numeric_limits<std::size_t>::max()));
}

}  // namespace ultra::sweep
