// Two short-call stations. A's stream prefix alone identifies A before the first ACK.
// An intact later member, a public Ident and even a valid file cannot stand in for it.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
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
#include "link/callsign_item.hpp"
#include "link/file_fixture.hpp"
#include "link/item_header.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/peak_control.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;
using Job = session::ControlJob;
constexpr RungCode kRung{2};
constexpr std::size_t kTraceSize = 128;
constexpr const char* kCaller = "W1AW";
constexpr const char* kCallee = "VE2ABC";
constexpr const char* kTwin = "N15TJZU";  // same hash as W1AW

StationSettings shortStation(const char* name, std::uint64_t seed) {
    auto settings = settingsFor(name, seed);
    settings.short_attempts = 1;
    settings.data_rung = kRung;  // three slots, either three distinct members or one repeated
    settings.trace_capacity = kTraceSize;
    return settings;
}

std::vector<CallTrace> traces(Station& station) {
    std::vector<CallTrace> records(kTraceSize);
    records.resize(station.core.takeTraces(records));
    CHECK(!station.core.traceOverflowed());
    return records;
}

struct Transfer {
    Station a{shortStation(kCaller, 1)};
    Station b{shortStation(kCallee, 2)};
    Air air{0, 11, 22};
    std::vector<std::uint8_t> file;
    SampleTime start = 0;

    bool begin(std::size_t bytes) {
        file = fileOf(bytes, 5);
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf(kCallee)));
        start = firstBurstStart(a, b, air);
        CHECK(start > 0 && a.connected.size() == 1 && b.connected.size() == 1);
        if (start <= 0 || a.connected.size() != 1 || b.connected.size() != 1) return false;
        const auto& caller = a.connected.front();
        const auto& peer = b.connected.front();
        CHECK(caller.short_call && peer.short_call && caller.short_code == peer.short_code);
        CHECK(caller.seq == peer.seq && caller.seq != 0);
        CHECK(caller.data_rung == kRung && peer.data_rung == kRung);
        return true;
    }

    // Replace A's samples only as they reach B. Keep B's monitor and noise unchanged.
    // An empty replacement erases the selected part of this burst.
    void replace(SampleTime from, SampleTime end, std::span<const float> instead = {}) {
        CHECK(static_cast<SampleTime>(instead.size()) <= end - from);
        while (air.at - b.keying.input_latency < end) {
            const auto first = air.at - b.keying.input_latency;
            const auto last = std::min(first + static_cast<SampleTime>(kPeriod), end);
            CHECK(last <= static_cast<SampleTime>(a.air.size()));
            if (last > static_cast<SampleTime>(a.air.size())) return;
            for (SampleTime t = std::max(first, from); t < last; ++t) {
                const auto i = static_cast<std::size_t>(t - from);
                a.air[static_cast<std::size_t>(t)] = i < instead.size() ? instead[i] : 0.0F;
            }
            step(a, b, air, kQuiet);
        }
    }

    void finish() {
        CHECK(runUntil(a, b, air, 150, [&] {
                  return a.saw(Kind::Disconnected) && b.saw(Kind::Disconnected);
              }) >= 0);
        CHECK(a.connected.size() == 1 && b.connected.size() == 1);
        std::vector<Job> controls;
        controls.reserve(a.controls_sent.size());
        for (const auto& event : a.controls_sent)
            controls.push_back(event.control);
        CHECK((controls == std::vector{Job::CallSignature, Job::ShortConnect, Job::Disconnect}));
        CHECK(b.controls_sent.size() == 3 && b.controls_sent.back().control == Job::Ident);
        CHECK(std::ranges::all_of(b.data_frames_sent, [](std::uint32_t n) { return n == 0; }));
    }

    // `gaps`: the replies that asked for the prefix before one could follow its acceptance.
    void delivered(int turns, int replies, int gaps = 0) {
        finish();
        CHECK(a.failed_why.empty() && b.failed_why.empty());
        CHECK(b.count(Kind::FileReceived) == 1 && a.count(Kind::FileSent) == 1);
        CHECK(b.timeOf(Kind::FileReceived) < a.timeOf(Kind::FileSent));
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
        CHECK(!b.core.takeFile(received));
        CHECK(a.count(Kind::AckHeard) == turns && a.answered == 1 + gaps);
        CHECK(a.sent == 2 + turns + 1 && b.sent == 2 + replies + 1);
        const auto first = static_cast<std::size_t>(gaps) + 2;
        CHECK(b.identified.size() == 1 && b.sent_at.size() > first);
        if (b.identified.size() != 1 || b.sent_at.size() <= first) return;
        const auto& proof = b.identified.front();
        CHECK(proof.seq == b.connected.front().seq && proof.peer == b.connected.front().peer);
        CHECK(proof.at <= b.timeOf(Kind::FileReceived));
        CHECK(proof.at < b.sent_at[first] - tx::ackShapeFor(Band::Wide, kRung).rendered_samples);
    }

    void noFile() {
        CHECK(!a.saw(Kind::FileSent) && !b.saw(Kind::FileReceived));
        std::vector<std::uint8_t> received;
        CHECK(!b.core.takeFile(received));
    }
};

// Leave the chirp and both later DATA members intact. A file of 100 bytes plus its
// header and callsign takes all three slots, with no other copy of offset zero.
bool loseFirstMember(Transfer& pair) {
    if (!pair.begin(100)) return false;
    const auto one = dataBurstSamples(Band::Wide, kRung, 1);
    const auto length = dataBurstSamples(Band::Wide, kRung, 2) - one;
    const auto end = pair.start + one - static_cast<SampleTime>(tx::kPeakControlTailSamples);
    pair.replace(end - length, end);
    return true;
}

// The one answer so far asks for the prefix: it credits the later members alone.
void checkPrefixGap(Transfer& pair) {
    CHECK(pair.b.identified.empty());
    pair.noFile();
    std::vector<std::uint32_t> decoded;
    int answers = 0;
    for (const auto& record : traces(pair.b)) {
        CHECK(record.kind != TraceKind::Covered);
        if (record.kind == TraceKind::AckSent) {
            ++answers;
            CHECK(record.word_set && record.word.type == wire::AckType::Ack);
            CHECK(record.word.group == 0 && record.word.frame_mask == 6);
        }
        if (record.kind == TraceKind::MemberRead && record.read == TraceRead::Decoded)
            decoded.push_back(record.seq);
    }
    CHECK((decoded == std::vector<std::uint32_t>{1, 2}));
    CHECK(answers == 1);
}

void hearPrefixGap(Transfer& pair) {
    while (!pair.a.saw(Kind::AckHeard) && pair.air.at < kLinkLost)
        step(pair.a, pair.b, pair.air, kQuiet);
    CHECK(pair.a.count(Kind::AckHeard) == 1 && pair.a.answered == 1 && pair.b.sent == 3);
    checkPrefixGap(pair);
}

// Both the true caller and its twin can send an otherwise valid public Ident.
std::vector<float> publicIdent(std::uint16_t seq, const wire::Callsign& caller) {
    CHECK(wire::hashCallsign(caller) == wire::hashCallsign(callsignOf(kCaller)));
    const auto peer = callsignOf(kCallee);
    const wire::ControlFrame ident{.seq = seq,
                                   .from = wire::hashCallsign(caller),
                                   .to = wire::hashCallsign(peer),
                                   .body = wire::Ident{caller, peer}};
    const auto frame =
        tx::controlTxFrame(ident, tx::kControlModulation, std::nullopt, wire::callsignKey(peer));
    CHECK(frame.has_value());
    if (!frame) return {};
    tx::TxJob job{};
    job.frames.push_back(*frame);
    return tx::renderJob(job, StationSettings{}.peak, 0);
}

void publicIdentInstead(Transfer& pair, std::uint16_t seq, const char* name) {
    const auto public_frame = publicIdent(seq, callsignOf(name));
    pair.replace(pair.start, pair.start + fullBurstSamples(Band::Wide, kRung), public_frame);
    const auto expected = pair.start + pair.b.keying.input_latency;
    CHECK(std::ranges::any_of(pair.b.frames_heard, [expected](const StationEvent& event) {
        constexpr auto kTolerance = static_cast<SampleTime>(kPeriod);
        return event.frame_kind == rx::RxEventKind::FrameDecoded &&
               event.evidence.start >= expected - kTolerance &&
               event.evidence.start <= expected + kTolerance;
    }));
    CHECK(pair.b.identified.empty());
}

// Send a well-formed file under this very call's DATA key. Either omit the prefix or
// insert a different station's valid callsign (including the CRC of the packed name).
std::vector<float> wrongStream(const Transfer& pair, bool conflict) {
    const auto caller = wire::hashCallsign(callsignOf(kCaller));
    const auto peer = callsignOf(kCallee);
    session::DataSetup setup{};
    setup.role = session::DataRole::Sender;
    setup.peer = wire::hashCallsign(peer);
    setup.seq = pair.a.connected.front().seq;
    setup.band = Band::Wide;
    setup.first_rung = kRung;
    setup.keys.callee = wire::callsignKey(peer);
    setup.callsign_item = conflict;
    const auto other = callsignOf("K1ABC");
    CHECK(wire::hashCallsign(other) != caller);
    const auto name = link::encodeCallsignItem(other);
    std::span<const std::uint8_t> prefix;
    if (conflict) prefix = name;
    DataSender sender(setup, caller, link_fixture::encodedFile(pair.file), link::kChirplessFloorDb,
                      prefix);
    const auto job = sender.nextJob(0);
    CHECK(job.has_value());
    if (!job) return {};
    return tx::renderJob(*job, StationSettings{}.peak, 0);
}

void checkClose(Transfer& pair, std::size_t turns, std::size_t silent = 0) {
    pair.finish();
    pair.noFile();
    CHECK(pair.a.failed_why == std::vector{TransferEnd::PeerClosed});
    CHECK(pair.a.count(Kind::AckHeard) == static_cast<int>(turns) && pair.a.answered == 0);
    CHECK(pair.b.sent == 3 + static_cast<int>(turns - silent));  // Answer, frame 4, Close(s), Ident
    const auto deaf = session::announcedDeafAfter(audio::deafAfterBound(pair.a.keying, kPeriod));
    std::size_t replies = 0;
    for (const auto& record : traces(pair.b)) {
        if (record.kind != TraceKind::AckSent) continue;
        CHECK(record.word_set && record.word.type == wire::AckType::Close);
        const auto index = 2 + silent + replies++;
        CHECK(index < pair.a.sent_at.size());
        if (index >= pair.a.sent_at.size()) continue;
        const auto window = link::replyWindow(pair.a.sent_at[index], deaf);
        const auto start = record.at - tx::ackShapeFor(Band::Wide, kRung).rendered_samples;
        CHECK(start >= window.earliest && start <= window.latest);
    }
    CHECK(replies == turns - silent);
    for (const auto& record : traces(pair.a))
        CHECK(record.kind != TraceKind::Acknowledged);
}

}  // namespace

ULTRA_TEST(aShortCallIdentifiesFromItsFirstMemberBeforeAnswering) {
    Transfer pair;
    if (!pair.begin(16)) return;
    pair.delivered(1, 1);
    // The caller heard the answer signature name frame 3's code, and sent frame 3 at it.
    const auto answer = std::ranges::find_if(pair.a.frames_heard, [](const StationEvent& event) {
        return event.code == tx::signatureCode(wire::SignatureKind::Answer) &&
               event.frame_kind == rx::RxEventKind::FrameDecoded;
    });
    CHECK(answer != pair.a.frames_heard.end() && answer->named.has_value());
    if (answer != pair.a.frames_heard.end() && answer->named && pair.a.controls_sent.size() > 1)
        CHECK(pair.a.controls_sent[1].short_code == answer->named);
    // One frame and two repeats in the same key-down, with the callsign in each.
    CHECK((pair.a.data_frames_sent == std::vector<std::uint32_t>{0, 0, 3, 0}));
    std::size_t members = 0;
    for (const auto& record : traces(pair.a)) {
        if (record.kind != TraceKind::Member) continue;
        CHECK(record.offset == 0 && record.flag == (members != 0));
        CHECK(record.length ==
              pair.file.size() + link::kFileHeaderBytes + link::kCallsignItemBytes);
        ++members;
    }
    CHECK(members == 3);
}

ULTRA_TEST(aMissingShortCallPrefixIsAskedForAgainAtOnce) {
    Transfer pair;
    if (!loseFirstMember(pair)) return;
    hearPrefixGap(pair);
    pair.delivered(2, 2, 1);
}

ULTRA_TEST(aCallerThatGoesSilentWithItsNameOwedIsLinkLost) {
    Transfer pair;
    if (!loseFirstMember(pair)) return;
    hearPrefixGap(pair);
    pair.b.deaf_to_peer = true;
    const auto ended = [&] { return pair.b.saw(Kind::Disconnected); };
    CHECK(runUntil(pair.a, pair.b, pair.air, 200, ended) >= 0);
    CHECK(pair.b.failed_why == std::vector{TransferEnd::LinkLost});
}

ULTRA_TEST(aLostShortCallAckDoesNotRepeatIdentificationOrDelivery) {
    Transfer pair;
    if (!pair.begin(16)) return;
    pair.a.deaf_to_peer = true;
    while (!pair.a.saw(Kind::AckHeard) && pair.air.at < kLinkLost)
        step(pair.a, pair.b, pair.air, kQuiet);
    pair.a.deaf_to_peer = false;
    CHECK(pair.b.identified.size() == 1 && pair.b.saw(Kind::FileReceived));
    CHECK(pair.a.answered == 0 && !pair.a.saw(Kind::FileSent));
    pair.delivered(2, 2);
}

ULTRA_TEST(aPublicIdentCannotReplaceTheShortCallsPrefix) {
    for (const bool stale : {true, false}) {
        Transfer pair;
        if (!pair.begin(16)) return;
        // A stale name cannot constrain the current caller. Even a matching current
        // name proves nothing until the actual prefix arrives in the retry.
        const auto seq = stale ? std::uint16_t{0} : pair.a.connected.front().seq;
        publicIdentInstead(pair, seq, stale ? kTwin : kCaller);
        pair.delivered(2, 1);
        if (!pair.b.identified.empty())
            CHECK(pair.b.identified.front().at > pair.a.timeOf(Kind::AckHeard));
    }
}

// The retry's callsign passes the link hash check. Session also knows the full
// name claimed in this very call: a conflict there must still close the transfer.
ULTRA_TEST(aShortCallPrefixConflictingWithTheCurrentPublicNameGetsClose) {
    Transfer pair;
    if (!pair.begin(16)) return;
    publicIdentInstead(pair, pair.a.connected.front().seq, kTwin);
    checkClose(pair, 2, 1);
    CHECK(pair.b.identified.empty());
    CHECK(pair.b.failed_why == std::vector{TransferEnd::FileCorrupt});
}

ULTRA_TEST(aMissingOrConflictingCallsignAtOffsetZeroGetsOnlyClose) {
    for (const bool conflict : {false, true}) {
        Transfer pair;
        if (!pair.begin(16)) return;
        pair.replace(pair.start, pair.start + fullBurstSamples(Band::Wide, kRung),
                     wrongStream(pair, conflict));
        // Lose the first Close in the conflict case. Even a valid retry cannot revive it.
        pair.a.deaf_to_peer = conflict;
        while (pair.a.deaf_to_peer && !pair.a.saw(Kind::AckHeard) && pair.air.at < kLinkLost)
            step(pair.a, pair.b, pair.air, kQuiet);
        pair.a.deaf_to_peer = false;
        checkClose(pair, conflict ? 2 : 1);
        CHECK(pair.b.identified.empty());
        CHECK(pair.b.failed_why == std::vector{TransferEnd::FileCorrupt});
    }
}

ULTRA_TEST(aReceiverCanCloseBeforeTheCallersIdentArrives) {
    Transfer pair;
    if (!pair.begin(16)) return;
    CHECK(pair.b.identified.empty());
    CHECK(pair.b.core.hangUp());
    checkClose(pair, 1);
}

// The first call ends with later members held behind the absent prefix. A renewed full
// Connect from the same station proves only the new call and releases only its own file.
ULTRA_TEST(aLaterFullCallDoesNotReleaseAnEarlierUnidentifiedFile) {
    Transfer pair;
    if (!loseFirstMember(pair)) return;
    Station& a = pair.a;
    Station& b = pair.b;
    Air& air = pair.air;
    // Cancel during the live burst. By the missed-ACK event a retry may already be committed.
    CHECK(a.core.hangUp());
    pair.finish();
    CHECK(a.sent == 4 && b.sent == 4);
    CHECK(b.failed_why == std::vector{TransferEnd::PeerClosed});
    checkPrefixGap(pair);

    const int sent = a.sent;
    const auto fresh = fileOf(16, 6);
    CHECK(a.core.sendFile(fresh));
    CHECK(a.core.call(callsignOf(kCallee)));
    b.deaf_to_peer = true;
    const SampleTime limit = air.at + kLinkLost;
    while (a.sent == sent && air.at < limit)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 180, [&] { return b.count(Kind::Disconnected) == 2; }) >= 0);
    CHECK(a.sent == sent + 4);  // signature, full Connect, DATA, Disconnect
    CHECK(a.count(Kind::Connected) == 2 && b.count(Kind::Connected) == 2);
    CHECK(b.identified.size() == 1 && b.identified.front().seq == b.connected.back().seq);
    CHECK(a.count(Kind::FileSent) == 1 && b.count(Kind::FileReceived) == 1);
    std::vector<std::uint8_t> bytes;
    CHECK(b.core.takeFile(bytes) && bytes == fresh);
    CHECK(!b.core.takeFile(bytes));
}

}  // namespace ultra::engine
