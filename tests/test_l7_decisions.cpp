// L7 slice 1 (docs/L7_RATE_CONTROL_DESIGN.md §4): today's rate and waveform decisions, pinned per
// recorded GUI session.
//
//   test_l7_decisions FIXTURE.uetr GOLDEN.txt
//
// 1. The fixture must replay record for record through this build's ProtocolEngine: then the
//    recording's decisions are the decisions this build makes on its inputs.
// 2. Those decisions (engine_trace_decisions.hpp) must equal GOLDEN. On a difference the test names
//    the first decision that moved, with the lines around it.
//
// A fixture re-recorded on purpose (a new corpus) changes its decisions: regenerate the golden with
//   build/engine_trace_replay tests/fixtures/engine_trace/X.uetr --decisions > tests/data/l7_decisions/X.txt
// and review the diff - that diff IS the behaviour change.
//
// Without argument: the extractor's own checks (rung-word naming against the rung catalog).

#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_decisions.hpp"
#include "protocol/engine_trace_replay.hpp"
#include "protocol/rung_catalog.hpp"

#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace ultra::protocol;
using namespace ultra::protocol::trace;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) {
        std::cerr << "FAIL: " << what << "\n";
        ++g_failures;
    }
}

int selfTest() {
    check(describeRungWord(0) == "none", "word 0 names no rung");
    for (const rung::OfdmRung& r : rung::kOfdm) {
        const std::string want = std::string("ofdm:") + ultra::modulationToString(r.mod) + " " +
                                 ultra::codeRateToString(r.rate);
        check(describeRungWord(r.id) == want, "OFDM rung word " + std::to_string(r.id) + " names " + want);
        // The startup-probe flag (bit 4) is not part of the rung.
        check(describeRungWord(static_cast<uint8_t>(r.id | 0x10)) == want,
              "the probe flag leaves rung " + std::to_string(r.id) + " named");
    }
    for (const rung::McDpskRung& r : rung::kMcDpsk) {
        check(describeRungWord(r.word) == std::string("mcdpsk:") + ultra::modulationToString(r.mod),
              "MC-DPSK word " + std::to_string(r.word));
    }
    // A tone ACK record decodes to its word, the probe flag and the advisory.
    Record rec;
    rec.t_ms = 1234;
    rec.kind = Kind::OutToneAck;
    BodyWriter w;
    // group 7, mask 0xFFFF, rate_hint 3, ACK, advisory 3, epoch 0, rung_cmd 2: word 0x13 = rung 3 + probe
    w.u8(7).u16(0xFFFF).u8(3).u8(0).u8(3).u8(0).u8(2).boolean(true);
    rec.body = w.take();
    const auto lines = extractDecisions({rec});
    check(lines.size() == 1 && lines[0].find("1234 ack g=7 ACK word=19 ") == 0 &&
              lines[0].find("probe=1 advisory=3 complete=1") != std::string::npos,
          "a tone ACK record reads back as its decision line (got: " +
              (lines.empty() ? std::string("nothing") : lines[0]) + ")");
    if (g_failures == 0) std::cout << "L7Decisions self-test: PASS\n";
    return g_failures == 0 ? 0 : 1;
}

std::vector<std::string> readLines(const std::string& path, bool& ok) {
    std::vector<std::string> out;
    std::ifstream in(path);
    ok = static_cast<bool>(in);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) out.push_back(line);
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) return selfTest();
    const std::string fixture = argv[1];
    const std::string golden_path = argv[2];
    std::vector<Record> records;
    std::string error;
    if (!readTraceFile(fixture, records, &error)) {
        std::cerr << "FAIL: " << fixture << ": " << error << "\n";
        return 1;
    }
    applyRecordedEnvironment(records);
    const ReplayResult replay = replayTrace(records);
    if (!replay.ok) {
        std::cerr << "FAIL: " << fixture << " no longer replays, so its decisions are not this build's: "
                  << replay.divergence << "\n";
        return 1;
    }
    const std::vector<std::string> got = extractDecisions(records);
    bool golden_ok = false;
    const std::vector<std::string> want = readLines(golden_path, golden_ok);
    if (!golden_ok) {
        std::cerr << "FAIL: no golden " << golden_path << " (regenerate: engine_trace_replay " << fixture
                  << " --decisions > " << golden_path << ")\n";
        return 1;
    }
    size_t i = 0;
    while (i < got.size() && i < want.size() && got[i] == want[i]) ++i;
    if (i == got.size() && i == want.size()) {
        std::cout << "L7Decisions " << fixture << ": " << got.size() << " decisions, IDENTICAL\n";
        return 0;
    }
    std::cerr << "FAIL: decision " << i << " moved (" << got.size() << " now, " << want.size()
              << " pinned)\n";
    const size_t from = i >= 3 ? i - 3 : 0;
    for (size_t k = from; k < i + 3 && (k < got.size() || k < want.size()); ++k) {
        std::cerr << "  pinned: " << (k < want.size() ? want[k] : "(none)") << "\n"
                  << "  now:    " << (k < got.size() ? got[k] : "(none)") << "\n";
    }
    return 1;
}
