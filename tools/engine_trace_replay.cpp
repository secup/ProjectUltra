// Replays an engine trace (ultra_gui --engine-trace FILE) through a fresh ProtocolEngine and
// reports whether this build reproduces it record for record (N2, src/protocol/engine_trace.hpp).
//   engine_trace_replay FILE [--dump | --decisions]
// --observations prints what the receiver knew at each tone ACK (engine_trace_observations.hpp).
// --decisions prints the trace's rate and waveform decisions (engine_trace_decisions.hpp) and
// nothing else: the command that regenerates tests/data/l7_decisions/<fixture>.txt.
// Exit 0: identical; 1: a divergence (the first one is printed); 2: the file cannot be read.

#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_decisions.hpp"
#include "protocol/engine_trace_observations.hpp"
#include "protocol/engine_trace_replay.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace ultra::protocol::trace;


int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s TRACE_FILE [--dump | --decisions]\n", argv[0]);
        return 2;
    }
    std::vector<Record> records;
    std::string error;
    if (!readTraceFile(argv[1], records, &error)) {
        std::fprintf(stderr, "%s: %s\n", argv[1], error.c_str());
        return 2;
    }
    if (argc > 2 && std::strcmp(argv[2], "--decisions") == 0) {
        for (const std::string& line : extractDecisions(records)) std::printf("%s\n", line.c_str());
        return 0;
    }
    if (argc > 2 && std::strcmp(argv[2], "--observations") == 0) {
        // What the receiver knew at each tone ACK (L7 shadow design D1).
        for (const auto& o : extractObservations(records)) {
            std::printf("%s\n", describeObservation(o).c_str());
        }
        return 0;
    }
    if (argc > 2 && std::strcmp(argv[2], "--dump") == 0) {
        for (size_t i = 0; i < records.size(); ++i) {
            std::printf("%6zu %10llu ms  %-24s %zu bytes\n", i,
                        static_cast<unsigned long long>(records[i].t_ms), kindName(records[i].kind),
                        records[i].body.size());
        }
    }
    const std::string env = applyRecordedEnvironment(records);
    std::printf("environment: %s\n", env.empty() ? "(defaults)" : env.c_str());
    const ReplayResult r = replayTrace(records);
    std::printf("records %zu, matched %zu, outputs %zu%s\n", r.records, r.matched, r.outputs,
                r.environment_differs ? " (recorded under other environment switches)" : "");
    if (!r.ok) {
        std::printf("DIVERGED: %s\n", r.divergence.c_str());
        return 1;
    }
    std::printf("IDENTICAL\n");
    return 0;
}
