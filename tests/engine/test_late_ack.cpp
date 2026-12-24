// An ACK whose turn has passed is not sent (link.md, the closing call; the answer envelope).

#include <algorithm>
#include <cstddef>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/receiver_gate.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

ULTRA_TEST(anAckThatWaitedPastItsEnvelopeIsDropped) {
    // The second answer is due while the first is on the air: it could only follow it, over the
    // caller's next burst.
    Station a(settingsFor("W1AW", 1));
    StationSettings traced = settingsFor("VE2ABC", 2);
    traced.trace_capacity = 4096;
    Station b(traced);
    Air air{0, 11, 22};
    const SampleTime limit = samplesFromMs(400'000);
    const auto step = [&] {
        a.capture(b, air.at, air.noise_a, kQuiet);
        b.capture(a, air.at, air.noise_b, kQuiet);
        playCaptured(a, b, air);
    };
    CHECK(a.core.sendFile(fileOf(400, 6)) && a.core.call(callsignOf("VE2ABC")));
    while (!ReceiverGate::answerAgain(b.core, 491) && air.at < limit)
        step();
    while (!a.saw(StationEventKind::FileSent) && a.items.empty() && air.at < limit)
        step();
    CHECK(air.at < limit && a.failed_why.empty());
    std::vector<CallTrace> rows(4096);
    rows.resize(b.core.takeTraces(rows));
    const auto first = std::ranges::count_if(rows, [](const CallTrace& row) {
        return row.kind == TraceKind::AckSent && row.rx_burst == 1;
    });
    CHECK(first == 1);
}

}  // namespace ultra::engine
