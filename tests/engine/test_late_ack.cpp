// An ACK that can no longer start within the answer envelope is not sent (link.md).

#include <cstddef>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/receiver_gate.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

// The answers a station keyed to a call's first burst, given a second one due `later` than the
// first: each one's first frame sample on the air. The second waits for the first to end.
struct Answers {
    SampleTime second_due = 0;
    std::vector<SampleTime> starts;
};

Answers answerTwice(const StationSettings& answerer, SampleTime later) {
    Station a(settingsFor("W1AW", 1));
    StationSettings traced = answerer;
    traced.trace_capacity = 4096;
    Station b(traced);
    Air air{0, 11, 22};
    const auto step = [&] {
        a.capture(b, air.at, air.noise_a, kQuiet);
        b.capture(a, air.at, air.noise_b, kQuiet);
        playCaptured(a, b, air);
    };
    CHECK(a.core.sendFile(fileOf(400, 6)) && a.core.call(callsignOf("VE2ABC")));
    std::optional<SampleTime> due;
    while (!due && air.at < samplesFromMs(200'000)) {
        step();
        due = ReceiverGate::answerAgain(b.core, later);
    }
    // Both could have been sent by then, and no answer to the caller's second burst.
    const SampleTime until = air.at + samplesFromMs(5'000);
    while (due && air.at < until)
        step();
    std::vector<CallTrace> rows(4096);
    rows.resize(b.core.takeTraces(rows));
    Answers answers{.second_due = due.value_or(0), .starts = {}};
    for (const CallTrace& row : rows)
        if (row.kind == TraceKind::KeyedSpan && row.key == TraceKey::Ack)
            answers.starts.push_back(row.begin);
    return answers;
}

// Where a second answer can start at the earliest, then one due so that this is its last legal
// start, then one due a sample sooner.
void checkEnvelope(const StationSettings& answerer) {
    const SampleTime soon = samplesFromMs(500);
    const Answers free = answerTwice(answerer, soon);
    CHECK(free.starts.size() == 2);
    if (free.starts.size() != 2) return;
    const SampleTime latest = soon + free.starts[1] - free.second_due - wire::kMaxAnswerLateness;
    const Answers last = answerTwice(answerer, latest);
    CHECK(last.starts == free.starts);
    const Answers late = answerTwice(answerer, latest - 1);
    CHECK(late.starts.size() == 1 && late.starts[0] == free.starts[0]);
}

}  // namespace

ULTRA_TEST(anAckKeysOnlyIfItsFramesStartWithinTheEnvelope) {
    // Rendering takes longer than the key-up, so the frames wait for it past the keying.
    StationSettings ptt = settingsFor("VE2ABC", 2);
    ptt.render_bound = 720;
    checkEnvelope(ptt);
    StationSettings vox = ptt;
    vox.keying = audio::KeyingTiming{};
    vox.keying.method = audio::KeyingMethod::Vox;
    vox.keying.input_latency = kPeriod;
    vox.keying.vox_attack = 240;
    vox.keying.vox_hang = 2400;
    vox.keying.rx_recovery = 960;
    checkEnvelope(vox);
}

}  // namespace ultra::engine
