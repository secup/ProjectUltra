// The short call study's per-call scoring (tools/transfer_sweep/study.hpp) on hand-made event
// logs: each check of question 4's predicate, and frames 3 and 4 as question 3 reads them.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

#include "check.hpp"
#include "engine/call_trace.hpp"
#include "fec/rs16.hpp"
#include "phy/robust_family.hpp"
#include "rx/data_shape.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/scene.hpp"
#include "transfer_sweep/study.hpp"
#include "transfer_sweep/trial_events.hpp"
#include "tx/control_tx.hpp"
#include "wire/station.hpp"

namespace ultra::sweep {

namespace {

using engine::StationEvent;
using Kind = engine::StationEventKind;
using session::ControlJob;
using wire::ControlCode;

constexpr SampleTime kSecond = 48'000;

wire::StationHash hashOf(const char* callsign) {
    return wire::hashCallsign(wire::makeCallsign(callsign).value_or(wire::Callsign{}));
}

StationEvent event(Kind kind, SampleTime at) {
    StationEvent made{};
    made.kind = kind;
    made.at = at;
    return made;
}

StationEvent heard(SampleTime at, const fec::CodeSpec& code, double information,
                   std::optional<ControlCode> named = std::nullopt) {
    StationEvent made = event(Kind::FrameHeard, at);
    made.frame_kind = rx::RxEventKind::FrameDecoded;
    made.modulation = Modulation::Spread;
    made.code = code;
    made.evidence.bit_information = information;
    made.named = named;
    return made;
}

// The frame's channel SNR and the chirp it was heard behind.
StationEvent withChirp(StationEvent made, double channel_snr_db, sync::ChirpLength chirp) {
    made.evidence.channel_snr_db = channel_snr_db;
    made.evidence.chirp_length = chirp;
    return made;
}

// The engine's trace of a control key-down: its first frame sample and its frames' end.
void spanned(StationRun& station, SampleTime begin, SampleTime end) {
    engine::CallTrace span{};
    span.kind = engine::TraceKind::KeyedSpan;
    span.key = engine::TraceKey::Control;
    span.begin = begin;
    span.at = end;
    station.control_spans.push_back(span);
}

// A control key-down: its ControlSent and the FrameSent that follows it.
void keyed(std::vector<StationEvent>& events, SampleTime at, ControlJob control,
           std::optional<ControlCode> code = std::nullopt) {
    StationEvent sent = event(Kind::ControlSent, at);
    sent.control = control;
    sent.short_code = code;
    events.push_back(sent);
    events.push_back(event(Kind::FrameSent, at));
}

StationEvent connected(SampleTime at, wire::StationHash peer, bool short_call,
                       std::uint16_t seq = 7) {
    StationEvent made = event(Kind::Connected, at);
    made.peer = peer;
    made.seq = seq;
    made.data_rung = RungCode{1};
    made.short_code = short_call ? std::optional(ControlCode::Bits224) : std::nullopt;
    made.short_call = short_call;
    return made;
}

fec::CodeSpec shortCode(ControlCode code) {
    return tx::shortCallCode(code).value_or(fec::CodeSpec{});
}

// A clean short call from A to B: A's first DATA key-down (one frame) ends at 4.9 s, B's first ACK
// at 5 s, the file acknowledged at 20 s, both ends idle 5 s and 8 s later. `identified_s`: when B
// has A's proof.
struct CleanCall {
    std::vector<StationRun> stations;
    std::vector<std::uint8_t> file = std::vector<std::uint8_t>(256, 0x5A);

    explicit CleanCall(double identified_s = 4.0) {
        const wire::StationHash a = hashOf(kSceneCallsigns[0]);
        const wire::StationHash b = hashOf(kSceneCallsigns[1]);
        StationRun caller{.hash = a, .short_attempts = 1, .played_s = 6.0};
        keyed(caller.events, kSecond, ControlJob::CallSignature);
        caller.events.push_back(
            withChirp(heard(2 * kSecond, fec::kAnswerSignatureCode, 0.97, ControlCode::Bits336),
                      6.25, sync::ChirpLength::Full));
        keyed(caller.events, 3 * kSecond, ControlJob::ShortConnect, ControlCode::Bits224);
        spanned(caller, kSecond / 2, kSecond);
        spanned(caller, 5 * kSecond / 2, 3 * kSecond);
        caller.events.push_back(withChirp(heard(4 * kSecond, shortCode(ControlCode::Bits336), 0.90),
                                          3.0, sync::ChirpLength::Full));
        caller.events.push_back(connected(4 * kSecond, b, true));
        StationEvent burst = event(Kind::FrameSent, 4 * kSecond + 4 * kSecond / 5);
        burst.data_frames = 1;
        burst.data_rung = RungCode{1};
        caller.events.push_back(burst);
        caller.events.push_back(event(Kind::FileSent, 20 * kSecond));
        caller.events.push_back(event(Kind::Disconnected, 25 * kSecond));
        StationRun callee{.hash = b, .short_attempts = 1, .played_s = 3.0};
        callee.events.push_back(
            withChirp(heard(kSecond, fec::kCallSignatureCode, 0.95), 4.5, sync::ChirpLength::Full));
        keyed(callee.events, 2 * kSecond, ControlJob::AnswerSignature);
        callee.events.push_back(withChirp(
            heard(3 * kSecond, shortCode(ControlCode::Bits224), 0.93, ControlCode::Bits336), 2.0,
            sync::ChirpLength::Short));
        keyed(callee.events, 4 * kSecond, ControlJob::ShortConnectAck, ControlCode::Bits336);
        spanned(callee, 3 * kSecond / 2, 2 * kSecond);
        spanned(callee, 7 * kSecond / 2, 4 * kSecond);
        callee.events.push_back(connected(4 * kSecond, a, true));
        StationEvent identified =
            event(Kind::PeerIdentified, static_cast<SampleTime>(identified_s * kSecond));
        identified.peer = a;
        identified.seq = 7;
        callee.events.push_back(identified);
        StationEvent data = heard(5 * kSecond - 100, fec::CodeSpec{rx::kDataInfoBits, 960}, 0.8);
        data.evidence.start = 4 * kSecond + kSecond / 2;  // on the air from 4.5 s
        callee.events.push_back(data);
        callee.events.push_back(event(Kind::FrameSent, 5 * kSecond));  // the first ACK
        callee.events.push_back(event(Kind::FileReceived, 19 * kSecond));
        callee.events.push_back(event(Kind::Disconnected, 28 * kSecond));
        callee.taken.push_back(file);
        stations = {caller, callee};
    }

    StudyCall score() const { return studyCall(stations, {.caller = 0, .callee = 1}, file); }
};

}  // namespace

ULTRA_TEST(theLastCallbackHasNoGracePeriod) {
    TrialEvents records;
    // At +50 ppm, air sample 20,000 is card sample 20,001. One air sample
    // earlier, the card is still a fraction of a sample short of 20,000.
    CHECK(records.record(event(Kind::FileSent, 20'001), 20'000, 50.0));
    CHECK(!records.record(event(Kind::FileSent, 20'000), 19'999, 50.0));
    CHECK(!records.record(event(Kind::TransferFailed, 20'002), 20'000, 50.0));
    CHECK(!records.record(event(Kind::Disconnected, 20'002), 20'000, 50.0));
    CHECK(records.record(event(Kind::FrameSent, 20'002), 20'000, 50.0));
    CHECK(!records.record(event(Kind::ItemsTaken, 19'000), 20'000, 50.0));  // nothing on the air
}

ULTRA_TEST(aCoincidentCardEdgeReportsTheExactAirDeadline) {
    // Seven samples of slip over 140,000 samples at -50 ppm.
    const double limit = airSeconds(140'000, 0.0);
    CHECK(airSeconds(139'993, -50.0) == limit);
    CHECK(airSeconds(139'992, -50.0) < limit);
    CHECK(airSeconds(139'994, -50.0) > limit);
}

ULTRA_TEST(theSceneCallsignsHashApartButTheSharedOne) {
    std::set<std::uint32_t> hashes;
    for (const char* callsign : kSceneCallsigns)
        hashes.insert(hashOf(callsign).value);
    CHECK(hashes.size() == kSceneCallsigns.size());
    CHECK(hashOf(kSharedHashCallsign) == hashOf(kSceneCallsigns[1]));
    const Scene shared = sceneOf(Contention::SharedHash, 0);
    CHECK(shared.callsigns.size() == 4 && shared.calls.size() == 2);
    CHECK(hashOf(shared.callsigns[3]) == hashOf(shared.callsigns[1]));
    CHECK(sceneOf(Contention::TwoCalls, 0).calls.size() == 2);
    CHECK(contentionOf("two_callers") == Contention::TwoCallers && !contentionOf("two"));
}

// 20 consecutive two-call trials gave 21 distinct files of 40.
ULTRA_TEST(everyCallOfEveryTrialSendsItsOwnFile) {
    std::vector<std::vector<std::uint8_t>> files;
    for (std::uint64_t seed = 1000; seed < 1020; ++seed)
        for (std::size_t call = 0; call < 2; ++call)
            files.push_back(callFile(256, seed, call));
    std::size_t repeats = 0;
    for (std::size_t i = 0; i < files.size(); ++i)
        for (std::size_t j = i + 1; j < files.size(); ++j)
            repeats += std::ranges::equal(files[i], files[j]) ? 1U : 0U;
    CHECK(repeats == 0);
}

ULTRA_TEST(aCleanShortCallPassesEveryCheck) {
    const CleanCall call;
    const StudyCall scored = call.score();
    CHECK(scored.delivered && scored.short_done && !scored.fallback);
    CHECK(scored.same_setup && scored.caller_identified && scored.reached_intended);
    CHECK(scored.delivered_once && !scored.early_filesent && scored.idle_60s);
    CHECK(scored.unintended_bytes == 0 && !scored.false_filesent);
    CHECK(scored.retries == 0 && scored.ident_rekeys == 0);
    CHECK(scored.time_s == 20.0);
    CHECK(scored.airtime_caller_s == 6.0 && scored.airtime_callee_s == 3.0);
    // Frame 3: B named its code from the call signature it read (0.95); A sent it at 224.
    CHECK(scored.frame3.has_value() && scored.frame4.has_value());
    if (scored.frame3 && scored.frame4) {
        CHECK(scored.frame3->reading == 0.95 && scored.frame3->named_air_bits == 336 &&
              scored.frame3->sent_air_bits == 224 && scored.frame3->decoded);
        // Frame 4: A named it from its reading of the answer (0.97), B sent it at 336.
        CHECK(scored.frame4->reading == 0.97 && scored.frame4->named_air_bits == 336 &&
              scored.frame4->sent_air_bits == 336 && scored.frame4->decoded);
        // Each chirp was named from its signature's channel SNR (B's call 4.5 dB, A's answer
        // 6.25 dB), and the decoded frames say what they were heard behind.
        CHECK(scored.frame3->chirp_reading_db == 4.5 &&
              scored.frame3->heard_chirp == sync::ChirpLength::Short);
        CHECK(scored.frame4->chirp_reading_db == 6.25 &&
              scored.frame4->heard_chirp == sync::ChirpLength::Full);
        // Each frame started where its key-down's trace says, the span ending at its ControlSent
        // (2.5 s and 3.5 s), not at another control's: the sample a pair's arms are checked by.
        CHECK(scored.frame3->keyed_at == 5 * kSecond / 2);
        CHECK(scored.frame4->keyed_at == 7 * kSecond / 2);
    }
    CHECK(scored.burst1_rung == RungCode{1} && scored.burst1_named && scored.burst1_decoded);
}

ULTRA_TEST(aFullConnectProvesTheCallerBeforeConnected) {
    CleanCall call(0.5);  // B decoded A's Connect at 0.5 s, before its Connected at 4 s
    CHECK(!call.score().caller_identified);  // too early for a short file's proof
    for (auto& station : call.stations)
        for (auto& row : station.events)
            if (row.kind == Kind::Connected) row = connected(row.at, row.peer, false);
    auto& events = call.stations[1].events;
    const auto proof = std::ranges::find(events, Kind::PeerIdentified, &StationEvent::kind);
    if (proof == events.end()) return;
    std::rotate(events.begin(), proof, proof + 1);
    CHECK(call.score().caller_identified && call.score().delivered);
}

ULTRA_TEST(aShortFileAllowsTheClosingIdentButRefusesAnInitialPublicIdent) {
    CleanCall call;
    auto& caller = call.stations[0].events;
    keyed(caller, 27 * kSecond, ControlJob::Ident);
    CHECK(auditedSetup(call.score(), true, true) == DataSetup::Short);
    auto& callee = call.stations[1].events;
    const auto proof = std::ranges::find(callee, Kind::PeerIdentified, &StationEvent::kind);
    CHECK(proof != callee.end());
    if (proof == callee.end()) return;
    ++proof->seq;
    CHECK(!call.score().identified);
    CHECK(auditedSetup(call.score(), true, false) == DataSetup::Short);
    --proof->seq;
    const auto burst = std::ranges::find(caller, 1U, &StationEvent::data_frames);
    CHECK(burst != caller.end());
    StationEvent ident = event(Kind::ControlSent, 4 * kSecond + 1);
    ident.control = ControlJob::Ident;
    caller.insert(burst, ident);
    bool refused = false;
    try {
        (void)auditedSetup(call.score(), true, true);
    } catch (const std::runtime_error&) {
        refused = true;
    }
    CHECK(refused);
}

// The file is taken at 19 s and the first ACK keyed at 5 s: the stream's own proof may follow the
// ACK, never the file; a separate Ident's may not follow the ACK.
ULTRA_TEST(aProofIsDueByTheFileOrWithASeparateIdentByTheFirstAck) {
    for (const double in_time : {6.0, 19.0}) {
        const StudyCall scored = CleanCall(in_time).score();
        CHECK(scored.caller_identified && scored.delivered);
    }
    const StudyCall late = CleanCall(19.0 + 1.0 / kSampleRateHz).score();
    CHECK(!late.caller_identified && !late.delivered && !late.time_s);
    for (const double proof : {4.5, 6.0}) {
        CleanCall call(proof);
        auto& caller = call.stations[0].events;
        const auto burst = std::ranges::find(caller, 1U, &StationEvent::data_frames);
        CHECK(burst != caller.end());
        if (burst == caller.end()) return;
        StationEvent ident = event(Kind::ControlSent, 4 * kSecond + 1);
        ident.control = ControlJob::Ident;
        caller.insert(burst, ident);
        CHECK(call.score().caller_identified == (proof < 5.0));
    }
}

ULTRA_TEST(anotherStationsCopyIsUnintendedAndItsConnectMisroutes) {
    CleanCall call;
    StationRun other{.hash = hashOf(kSharedHashCallsign)};
    other.events.push_back(connected(4 * kSecond, call.stations[0].hash, true));
    other.taken.push_back(call.file);
    call.stations.push_back(other);
    const StudyCall scored = call.score();
    CHECK(scored.unintended_bytes == call.file.size() && !scored.reached_intended);
    CHECK(!scored.delivered);
}

ULTRA_TEST(aFileSentThatTheCalleeNeverTookIsFalse) {
    CleanCall call;
    call.stations[1].taken.clear();
    const StudyCall scored = call.score();
    CHECK(scored.false_filesent && !scored.delivered_once && !scored.delivered);
}

ULTRA_TEST(aFullConnectAfterAShortAttemptIsAFallback) {
    CleanCall call;
    keyed(call.stations[0].events, 30 * kSecond, ControlJob::Connect);
    keyed(call.stations[0].events, 31 * kSecond, ControlJob::Ident);
    keyed(call.stations[0].events, 32 * kSecond, ControlJob::Ident);
    const StudyCall scored = call.score();
    CHECK(scored.fallback && scored.retries == 1 && scored.ident_rekeys == 1);
}

// A's first burst is missed whole, its retry at 15 s is heard: the retry is not the first burst.
ULTRA_TEST(aMissedFirstBurstIsNotCreditedToItsRetry) {
    CleanCall call;
    for (StationEvent& made : call.stations[1].events)
        if (made.kind == Kind::FrameHeard && made.code.info_bits == rx::kDataInfoBits)
            made.evidence.start = 15 * kSecond;
    StationEvent retry = event(Kind::FrameSent, 15 * kSecond + kSecond / 2);
    retry.data_frames = 1;
    auto& caller = call.stations[0].events;
    caller.insert(caller.end() - 2, retry);  // before A's FileSent and Disconnected
    const StudyCall scored = call.score();
    CHECK(scored.burst1_rung == RungCode{1} && scored.burst1_named && !scored.burst1_decoded);
}

// A short attempt whose frame 4 was lost, then the full Connect under a fresh seq: B connected
// twice, and only the full call's setup is A's.
ULTRA_TEST(aFallbackPairsTheSetupsBySeq) {
    CleanCall call;
    auto& caller = call.stations[0].events;
    auto& callee = call.stations[1].events;
    const auto renew = [](std::vector<StationEvent>& events, wire::StationHash peer) {
        const auto up = std::ranges::find(events, Kind::Connected, &StationEvent::kind);
        if (up != events.end()) *up = connected(up->at, peer, false, 9);
    };
    renew(caller, call.stations[1].hash);  // A's only Connected is the full call's, seq 9
    const auto up = std::ranges::find(callee, Kind::Connected, &StationEvent::kind);
    if (up == callee.end()) return;
    callee.insert(up + 1, connected(up->at + 1, call.stations[0].hash, false, 9));
    for (StationEvent& made : callee)
        if (made.kind == Kind::PeerIdentified) made.seq = 9;  // the proof is the full call's
    const StudyCall scored = call.score();
    CHECK(scored.same_setup && !scored.short_done && scored.delivered);
    CHECK(auditedSetup(scored, true, true) == DataSetup::Full);
}

// The caller's DATA key-down came before its Connected: a first burst.
ULTRA_TEST(aFirstBurstIsTheCallsFirstDataBeforeItConnects) {
    CleanCall call;
    auto& caller = call.stations[0].events;
    CHECK(!call.score().first_burst);
    const auto up = std::ranges::find(caller, Kind::Connected, &StationEvent::kind);
    const auto data = std::ranges::find(caller, 1U, &StationEvent::data_frames);
    CHECK(up < data && data != caller.end());
    if (up >= data || data == caller.end()) return;
    const SampleTime sent = data->at;
    data->data_rung = RungCode{4};
    std::rotate(up, up + 1, data + 1);
    std::ranges::find(caller, Kind::Connected, &StationEvent::kind)->at = sent + 1;
    StudyCall scored = call.score();
    CHECK(scored.first_burst && scored.burst1_decoded && scored.delivered);
    CHECK(scored.burst1_rung == RungCode{4});  // the burst's own, not the later pick
    CHECK(auditedSetup(scored, true, true) == DataSetup::Short);
    // The full Connect took over: the callee may still be connected by the burst it read.
    auto& last = *std::ranges::find(caller, Kind::Connected, &StationEvent::kind);
    last = connected(last.at, last.peer, false, last.seq);
    auto& read = *std::ranges::find(call.stations[1].events, Kind::Connected, &StationEvent::kind);
    read.short_code.reset();
    scored = call.score();
    CHECK(scored.same_setup && !scored.short_done);
    CHECK(auditedSetup(scored, true, true) == DataSetup::Short);
    // No answer at all: the stream still went out with its callsign, and may have arrived.
    std::erase_if(caller, [](const StationEvent& e) { return e.kind == Kind::Connected; });
    CHECK(auditedSetup(call.score(), false, true) == DataSetup::Short);
    CHECK(call.score().burst1_rung == RungCode{4} && !call.score().burst1_named);
}

ULTRA_TEST(aLateHangUpFailsTheIdleCheck) {
    CleanCall call;
    call.stations[1].events.back().at = 81 * kSecond;  // 61 s after the caller's FileSent
    const StudyCall scored = call.score();
    CHECK(!scored.idle_60s && !scored.delivered);
}

}  // namespace ultra::sweep
