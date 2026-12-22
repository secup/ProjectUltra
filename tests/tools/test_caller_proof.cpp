// How a callee knew its caller: by a full Connect's callsign or by DATA's first item.

#include <vector>

#include "check.hpp"
#include "session/call_control.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "transfer_sweep/caller_proof.hpp"

namespace ultra::sweep {

namespace {

using Kind = engine::StationEventKind;

constexpr SampleTime kKeyed = 48'000;
constexpr SampleTime kConnectEnd = 480'000;
constexpr SampleTime kLatency = 960;
constexpr SampleTime kLeadIn = 1'628;  // a key-down's first sample to its chirp's start
constexpr SampleTime kDecided = 490'000;

// The caller keys one Connect; the callee decodes a frame that began with it.
struct Fallback {
    StationRun caller{};
    StationRun callee{};

    Fallback() {
        engine::StationEvent sent{};
        sent.kind = Kind::ControlSent;
        sent.control = session::ControlJob::Connect;
        sent.at = kConnectEnd;
        caller.events.push_back(sent);
        engine::CallTrace span{};
        span.begin = kKeyed;
        span.at = kConnectEnd;
        caller.control_spans.push_back(span);
        callee.input_latency = kLatency;
        engine::StationEvent heard{};
        heard.kind = Kind::FrameHeard;
        heard.frame_kind = rx::RxEventKind::FrameDecoded;
        heard.evidence.start = kKeyed + kLeadIn + kLatency;
        heard.at = kDecided;
        callee.events.push_back(heard);
    }

    bool named(SampleTime at = kDecided) const { return namedByConnect(caller, callee, at); }
};

}  // namespace

ULTRA_TEST(aDecodedConnectNamesTheCallerWhenItIsDecided) {
    CHECK(Fallback{}.named());
    CHECK(!Fallback{}.named(kDecided - 1));
    Fallback failed;
    failed.callee.events[0].frame_kind = rx::RxEventKind::FrameFailed;
    CHECK(!failed.named());
    Fallback other_frame;  // one that began before the Connect or as it ended
    other_frame.callee.events[0].evidence.start = kKeyed + kLatency - 1;
    CHECK(!other_frame.named());
    other_frame.callee.events[0].evidence.start = kConnectEnd + kLatency;
    CHECK(!other_frame.named());
    Fallback other_job;  // an Ident carries a callsign too, but opens no call
    other_job.caller.events[0].control = session::ControlJob::Ident;
    CHECK(!other_job.named());
}

ULTRA_TEST(theTwoStationsAreComparedOnTheAir) {
    // 200 s into the run, a card 100 ppm fast counts 960 samples more than the air's 48 kHz.
    Fallback call;
    constexpr SampleTime kLate = 9'600'000;
    call.caller.control_spans[0].begin = kLate;
    call.caller.events[0].at = call.caller.control_spans[0].at = kLate + 100'000;
    call.callee.events[0].evidence.start = kLate + 100'000 + 480 + kLatency;
    CHECK(!call.named());
    call.callee.clock_ppm = 100.0;
    CHECK(call.named());
}

ULTRA_TEST(theAuditTakesAConnectsNameWithoutTheItemsBytes) {
    AuditCall call{{}, {}, rawStream(24, DataSetup::Short), 1.0};
    CHECK(!checkAcks(call, {}).false_ack_s);
    call.identified = CallerProof{60, false};
    CHECK(checkAcks(call, {}).false_ack_s.has_value());
    call.identified = CallerProof{60, true};
    CHECK(!checkAcks(call, {}).false_ack_s);
}

}  // namespace ultra::sweep
