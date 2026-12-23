// The item CRC is independent of the DATA frame checks. A failure on the last member
// or earlier in its burst must get a Close in the ACK turn. If that answer is lost, the
// unaltered retry still gets a Close. Items completed together either all reach the operator
// once, even with a lost ACK, or none do.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "fec/codec.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/item_header.hpp"
#include "link/stream_piece.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;
using Bytes = std::vector<std::uint8_t>;

constexpr RungCode kRung{2};
constexpr std::size_t kSlots = 3;
constexpr std::size_t kTraceSize = 128;
enum class Case : std::uint8_t { BadLast, BadMiddle, Good };

std::size_t capacity() {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
}

// Rebuild A's first burst using the seq it actually connected with. Each item starts
// on a member boundary. Change only the chosen item's CRC, then reseal every copy.
std::vector<float> corruptBurst(const StationSettings& caller, const wire::Callsign& peer,
                                std::uint16_t seq, const link::FileStream& stream,
                                std::size_t member) {
    const auto me = wire::hashCallsign(caller.callsign);
    session::DataSetup setup{};
    setup.role = session::CallRole::Caller;
    setup.peer = wire::hashCallsign(peer);
    setup.seq = seq;
    setup.band = Band::Wide;
    setup.first_rung = kRung;
    setup.keys.callee = wire::callsignKey(peer);
    DataSender sender(setup, me, stream);
    auto job = sender.nextJob(0);
    CHECK(job && job->frames.size() == kSlots);
    if (!job || job->frames.size() != kSlots) return {};

    auto pieces = link::cutRun(0, stream.bytes, capacity());
    CHECK(member < pieces.size() && member < kSlots);
    if (member >= pieces.size() || member >= kSlots) return {};
    auto& bytes = pieces[member].bytes;
    CHECK(bytes.size() == capacity());
    if (bytes.size() < link::kFileHeaderBytes) return {};
    const auto key = wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), seq);
    const fec::Codec codec(rx::robustDataShape(*rungOfCode(kRung)).code);
    std::vector<std::uint8_t> block(dataBlockBytes(Band::Wide, kRung));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    const auto encode = [&] {
        wire::packData({.seq = static_cast<std::uint16_t>(member),
                        .offset = pieces[member].offset,
                        .from_origin = static_cast<std::uint8_t>(member),
                        .move_epoch = 0},
                       bytes, content);
        wire::sealInfoBlock(content, key, block);
        std::vector<std::uint8_t> air(fec::airBytes(codec.spec()));
        codec.encode(block, air);
        return air;
    };
    const auto original = encode();
    CHECK(job->frames[member].air == original);
    bytes[link::kFileHeaderBytes - 1] ^= 1;
    const auto altered = encode();
    CHECK(altered != original);
    for (auto& frame : job->frames)
        if (frame.air == original) frame.air = altered;
    return tx::renderJob(*job, caller.peak, 0);
}

// Substitute only samples B is about to hear. Align the two bursts on the first audible
// chirp sample, and check the alignment again against the end reported by A's playout.
void replaceFirst(Station& a, Station& b, Air& air, SampleTime audible,
                  const std::vector<float>& burst) {
    const auto first = std::find_if(burst.begin(), burst.end(), [](float s) { return s != 0.0F; });
    CHECK(first != burst.end());
    if (first == burst.end()) return;
    const auto start = audible - static_cast<SampleTime>(first - burst.begin());
    const auto end = start + static_cast<SampleTime>(burst.size());
    while (air.at - b.keying.input_latency < end) {
        const auto heard = air.at - b.keying.input_latency;
        const auto stop = std::min(heard + static_cast<SampleTime>(kPeriod), end);
        CHECK(stop <= static_cast<SampleTime>(a.air.size()));
        if (stop > static_cast<SampleTime>(a.air.size())) return;
        for (SampleTime t = std::max(heard, start); t < stop; ++t)
            a.air[static_cast<std::size_t>(t)] = burst[static_cast<std::size_t>(t - start)];
        step(a, b, air, air.level);
    }
    while (a.sent < 2 && air.at < end + samplesFromMs(1000))
        step(a, b, air, air.level);
    CHECK(a.sent_at.size() == 2 && a.sent_at.back() == end);
}

std::vector<CallTrace> traces(Station& station) {
    std::vector<CallTrace> records(kTraceSize);
    records.resize(station.core.takeTraces(records));
    CHECK(!station.core.traceOverflowed());
    return records;
}

// Slow recovery at A leaves B ready to key exactly at the announced bound, on each burst.
void checkAnswers(const Station& a, Station& b, std::size_t before, Case trial) {
    const auto expected = trial == Case::Good ? wire::AckType::Ack : wire::AckType::Close;
    const std::size_t turns = trial == Case::BadLast ? 1 : 2;
    const auto deaf = session::announcedDeafAfter(audio::deafAfterBound(a.keying, kPeriod));
    const auto duration = tx::ackShapeFor(Band::Wide, kRung).rendered_samples;
    std::size_t answers = 0;
    std::size_t settled = 0;
    std::size_t members = 0;
    std::size_t covered = 0;
    for (const auto& record : traces(b)) {
        if (record.kind == TraceKind::MemberRead) {
            CHECK(record.read == TraceRead::Decoded);
            ++members;
        }
        if (record.kind == TraceKind::Covered) {
            ++covered;
            CHECK(record.rx_burst == 1 && covered == members);
        }
        if (record.kind == TraceKind::Settled) {
            CHECK(record.count == kSlots && record.failed == 0);
            ++settled;
        }
        if (record.kind != TraceKind::AckSent) continue;
        CHECK(record.word_set && record.word.type == expected && !record.word.anchor_optional);
        // Even a Close can carry a group covering the whole burst.
        CHECK(record.word.group == covered && record.word.frame_mask == 0);
        const std::size_t index = before + kSlots * answers;
        ++answers;
        CHECK(record.rx_burst == answers && settled == answers);
        CHECK(index < b.frames_heard.size());
        if (index >= b.frames_heard.size()) continue;
        const auto& head = b.frames_heard[index].evidence;
        const auto samples = static_cast<double>(fullBurstSamples(Band::Wide, kRung));
        const auto end =
            head.start - b.keying.input_latency + std::llround(samples * head.clock_ratio);
        CHECK(record.at - duration == link::replyNotBefore(end, deaf));
    }
    CHECK(covered == (trial == Case::BadLast ? kSlots : kSlots - 1));
    CHECK(answers == turns);
    CHECK(settled == turns);
    CHECK(b.controls_sent.size() == 2 &&
          b.controls_sent.back().control == session::ControlJob::Ident);
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

void checkSender(Station& a, Case trial, std::size_t items) {
    const bool good = trial == Case::Good;
    const bool lost = trial != Case::BadLast;
    std::vector<TraceDisposition> verdicts;
    std::size_t claims = 0;
    for (const auto& record : traces(a)) {
        if (record.kind == TraceKind::AckDisposition) {
            verdicts.push_back(record.disposition);
            if (record.disposition == TraceDisposition::Applied)
                for (const auto& receipt : a.items)
                    CHECK(receipt.at == record.at);
        }
        if (record.kind == TraceKind::Acknowledged) {
            CHECK(good && record.turn == 2);
            ++claims;
        }
    }
    CHECK(claims == (good ? kSlots - 1 : 0));
    CHECK(verdicts.size() == (lost ? 2U : 1U));
    if (lost) CHECK(!verdicts.empty() && verdicts.front() == TraceDisposition::Missed);
    CHECK(!verdicts.empty() &&
          verdicts.back() == (good ? TraceDisposition::Applied : TraceDisposition::Closed));
    CHECK(a.answered == (good ? 1 : 0));
    CHECK(a.items.size() == (good ? items : 0));
    CHECK(a.count(Kind::FileSent) == (good ? static_cast<std::ptrdiff_t>(items) : 0));
    if (good)
        CHECK(a.failed_why.empty());
    else
        CHECK(a.failed_why == std::vector{TransferEnd::PeerClosed});
}

// On a two-item dial each raw item occupies one member. The second member's item
// can fail after the first has passed, with the repeat of the first still on air.
link::FileStream queueContent(Station& a, const wire::Callsign& peer,
                              const std::vector<Bytes>& items) {
    link::FileStream stream;
    for (const auto& file : items) {
        if (items.size() == 1)
            CHECK(a.core.sendFile(file));
        else
            CHECK(a.core.queueItem(peer, {}, file));
        const auto encoded = link_fixture::encodedFile(file);
        CHECK(encoded.bytes.size() == file.size() + link::kFileHeaderBytes);
        if (items.size() == 2) CHECK(encoded.bytes.size() == capacity());
        stream.bytes.insert(stream.bytes.end(), encoded.bytes.begin(), encoded.bytes.end());
        stream.original_bytes += file.size();
    }
    return stream;
}

// Inspect and drain B before the unmodified retry. A heard no answer, so even
// when B can already deliver both items A cannot report a receipt for either.
void checkFirstBatch(const Station& a, Station& b, const std::vector<Bytes>& items,
                     std::size_t before, Case trial) {
    CHECK(a.items.empty() && a.answered == 0 && a.count(Kind::AckHeard) == 1);
    CHECK(b.sent_at.size() == 2 && b.frames_heard.size() == before + kSlots);
    ReceivedItem got;
    if (trial == Case::Good) {
        CHECK(b.items.size() == items.size() && b.failed_why.empty());
        if (b.items.size() != items.size() || b.frames_heard.size() != before + kSlots ||
            b.sent_at.size() != 2)
            return;
        const auto decided = b.frames_heard.back().at;
        CHECK(decided < b.sent_at.back() - tx::ackShapeFor(Band::Wide, kRung).rendered_samples);
        for (std::size_t i = 0; i < items.size(); ++i) {
            const auto& event = b.items[i];
            CHECK(event.kind == Kind::FileReceived && event.at == decided);
            CHECK(event.item_end == (i + 1) * capacity() && event.seq == a.connected.front().seq);
            CHECK(b.core.takeItem(got) && got.content.bytes == items[i]);
            CHECK(got.content.end == event.item_end && got.seq == event.seq &&
                  got.peer == event.peer);
        }
    } else {
        CHECK(b.failed_why == std::vector{TransferEnd::FileCorrupt} && b.items.empty());
    }
    CHECK(!b.core.takeItem(got));
}

void checkDelivered(Station& a, Station& b, const std::vector<Bytes>& items, Case trial) {
    Bytes received;
    if (trial != Case::Good) {
        CHECK(b.failed_why == std::vector{TransferEnd::FileCorrupt});
        CHECK(!b.saw(Kind::FileReceived) && b.items.empty());
    } else if (items.size() == 1) {
        CHECK(b.failed_why.empty() && b.count(Kind::FileReceived) == 1);
        CHECK(b.core.takeFile(received) && received == items.front());
    } else {
        CHECK(b.failed_why.empty() && b.count(Kind::FileReceived) == 2);
        CHECK(a.items.size() == 2 && b.items.size() == 2);
        if (a.items.size() != 2 || b.items.size() != 2) return;
        for (std::size_t i = 0; i < items.size(); ++i) {
            CHECK(a.items[i].kind == Kind::FileSent && a.items[i].seq == b.items[i].seq);
            CHECK(a.items[i].item_end == b.items[i].item_end);
            CHECK(a.items[i].at == a.items.front().at && a.items[i].at > a.timeOf(Kind::AckHeard));
        }
    }
    CHECK(!b.core.takeFile(received));
}

void checkVerdict(Case trial, bool batch = false) {
    CHECK(dataWindow(Band::Wide, kRung) == kSlots);
    auto caller = slowToHear("VE2ABC", 21);
    auto peer = settingsFor("W1AW", 22);
    caller.data_rung = kRung;
    peer.data_rung = kRung;
    caller.trace_capacity = kTraceSize;
    peer.trace_capacity = kTraceSize;
    Station a(caller);
    Station b(peer);
    Air air{0, 111, 112};
    // Two pieces finish in the middle of this three-slot burst. The last slot is a repeat.
    const auto pieces = trial == Case::BadLast ? kSlots : kSlots - 1;
    std::vector<Bytes> items{
        fileOf((batch ? 1 : pieces) * capacity() - link::kFileHeaderBytes, 23)};
    if (batch) items.push_back(fileOf(capacity() - link::kFileHeaderBytes, 24));
    const auto stream = queueContent(a, peer.callsign, items);
    CHECK(a.core.call(peer.callsign));
    const auto start = firstBurstStart(a, b, air);
    CHECK(start > 0 && a.connected.size() == 1);
    if (start <= 0 || a.connected.empty()) return;
    const auto before = b.frames_heard.size();
    if (trial != Case::Good)
        replaceFirst(
            a, b, air, start,
            corruptBurst(caller, peer.callsign, a.connected.front().seq, stream, items.size() - 1));
    // Drop only the first answer. B then hears A's own unmodified stream.
    a.deaf_to_peer = trial != Case::BadLast;
    while (a.deaf_to_peer && air.at < start + samplesFromMs(40000)) {
        step(a, b, air, air.level);
        if (a.saw(Kind::AckHeard)) a.deaf_to_peer = false;
    }
    CHECK(!a.deaf_to_peer);
    if (batch) checkFirstBatch(a, b, items, before, trial);
    CHECK(runUntil(a, b, air, 90.0,
                   [&] { return a.saw(Kind::Disconnected) && b.saw(Kind::Disconnected); }) > 0.0);
    checkAnswers(a, b, before, trial);
    checkSender(a, trial, items.size());
    checkDelivered(a, b, items, trial);
}

}  // namespace

ULTRA_TEST(aBadFileCrcOnTheLastMemberGetsOnlyClose) {
    checkVerdict(Case::BadLast);
}

ULTRA_TEST(aBadFileCrcMidBurstStaysClosedAfterALostClose) {
    checkVerdict(Case::BadMiddle);
}

ULTRA_TEST(aLostFinalAckDeliversTheFileOnlyOnce) {
    checkVerdict(Case::Good);
}

ULTRA_TEST(aBadSecondItemRejectsBothItemsEvenAfterALostClose) {
    checkVerdict(Case::BadMiddle, true);
}

ULTRA_TEST(aLostFinalAckDeliversAndAcknowledgesBothItemsOnlyOnce) {
    checkVerdict(Case::Good, true);
}

}  // namespace ultra::engine
