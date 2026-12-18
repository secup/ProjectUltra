// The whole-file CRC is independent of the DATA frame checks. A failure on the last member
// or earlier in its burst must get a Close in the ACK turn. If that answer is lost, the
// unaltered retry still gets a Close. A good file whose final ACK is lost is delivered once.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "audio/playout.hpp"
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

constexpr RungCode kRung{2};
constexpr std::size_t kSlots = 3;
constexpr std::size_t kTraceSize = 128;
enum class Case : std::uint8_t { BadLast, BadMiddle, Good };

std::size_t capacity() {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
}

// Rebuild A's first burst using the seq it actually connected with. Change only the file
// CRC in the first piece, seal the DATA frame again, and replace every copy of that piece.
std::vector<float> corruptBurst(const StationSettings& caller, const wire::Callsign& peer,
                                std::uint16_t seq, const std::vector<std::uint8_t>& file) {
    const auto me = wire::hashCallsign(caller.callsign);
    session::DataSetup setup{};
    setup.role = session::CallRole::Caller;
    setup.peer = wire::hashCallsign(peer);
    setup.seq = seq;
    setup.band = Band::Wide;
    setup.first_rung = kRung;
    setup.keys.callee = wire::callsignKey(peer);
    const auto stream = link_fixture::encodedFile(file);
    CHECK(stream.bytes.size() == file.size() + link::kFileHeaderBytes);
    DataSender sender(setup, me, stream);
    auto job = sender.nextJob(0);
    CHECK(job && job->frames.size() == kSlots);
    if (!job || job->frames.size() != kSlots) return {};

    auto pieces = link::cutRun(0, stream.bytes, capacity());
    auto& bytes = pieces.front().bytes;
    const auto key = wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), seq);
    const fec::Codec codec(rx::robustDataShape(*rungOfCode(kRung)).code);
    std::vector<std::uint8_t> block(dataBlockBytes(Band::Wide, kRung));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    const auto encode = [&] {
        wire::packData({.seq = 0, .offset = 0, .epoch_rebase = true, .move_epoch = 0}, bytes,
                       content);
        wire::sealInfoBlock(content, key, block);
        std::vector<std::uint8_t> air(fec::airBytes(codec.spec()));
        codec.encode(block, air);
        return air;
    };
    const auto original = encode();
    CHECK(job->frames.front().air == original);
    bytes[link::kFileHeaderBytes - 1] ^= 1;
    const auto altered = encode();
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
    const auto duration = tx::ackShapeFor(kRung).rendered_samples;
    std::size_t answers = 0;
    std::size_t settled = 0;
    std::size_t members = 0;
    std::size_t covered = 0;
    for (const auto& record : traces(b)) {
        if (record.kind == TraceKind::MemberRead) ++members;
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

void checkSender(Station& a, Case trial) {
    const bool good = trial == Case::Good;
    const bool lost = trial != Case::BadLast;
    std::vector<TraceDisposition> verdicts;
    for (const auto& record : traces(a)) {
        if (record.kind == TraceKind::AckDisposition) verdicts.push_back(record.disposition);
        if (record.kind == TraceKind::Acknowledged) CHECK(good && record.turn == 2);
    }
    CHECK(verdicts.size() == (lost ? 2U : 1U));
    if (lost) CHECK(!verdicts.empty() && verdicts.front() == TraceDisposition::Missed);
    CHECK(!verdicts.empty() &&
          verdicts.back() == (good ? TraceDisposition::Applied : TraceDisposition::Closed));
    CHECK(a.answered == (good ? 1 : 0));
    CHECK(a.count(Kind::FileSent) == (good ? 1 : 0));
    if (good)
        CHECK(a.failed_why.empty());
    else
        CHECK(a.failed_why == std::vector{TransferEnd::PeerClosed});
}

void checkVerdict(Case trial) {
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
    const auto file = fileOf(pieces * capacity() - link::kFileHeaderBytes, 23);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(peer.callsign));
    const auto start = firstBurstStart(a, b, air);
    CHECK(start > 0 && a.connected.size() == 1);
    if (start <= 0 || a.connected.empty()) return;
    const auto before = b.frames_heard.size();
    if (trial != Case::Good)
        replaceFirst(a, b, air, start,
                     corruptBurst(caller, peer.callsign, a.connected.front().seq, file));
    // In both retry cases drop only the first answer. B then hears A's own unmodified file.
    a.deaf_to_peer = trial != Case::BadLast;
    while (a.deaf_to_peer && air.at < start + samplesFromMs(40000)) {
        step(a, b, air, air.level);
        if (a.saw(Kind::AckHeard)) a.deaf_to_peer = false;
    }
    CHECK(!a.deaf_to_peer);
    CHECK(runUntil(a, b, air, 90.0,
                   [&] { return a.saw(Kind::Disconnected) && b.saw(Kind::Disconnected); }) > 0.0);
    checkAnswers(a, b, before, trial);
    checkSender(a, trial);
    std::vector<std::uint8_t> received;
    if (trial == Case::Good) {
        CHECK(b.failed_why.empty() && b.count(Kind::FileReceived) == 1);
        CHECK(b.core.takeFile(received) && received == file);
    } else {
        CHECK(b.failed_why == std::vector{TransferEnd::FileCorrupt});
        CHECK(!b.saw(Kind::FileReceived));
    }
    CHECK(!b.core.takeFile(received));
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

}  // namespace ultra::engine
