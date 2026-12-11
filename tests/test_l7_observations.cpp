// L7 slice 7, step D1 (docs/L7_SHADOW_MODE_DESIGN.md): what the receiver knew at each tone ACK,
// extracted from a recorded GUI session.
//
//   test_l7_observations FIXTURE.uetr DECISIONS.txt OBSERVATIONS.txt
//
// 1. One observation per tone ACK: the observations' times and words equal the `ack` lines of the
//    fixture's slice-1 decision golden (tests/data/l7_decisions/), in order.
// 2. The observations equal OBSERVATIONS (tests/data/l7_observations/). Regenerate on purpose with
//      build/engine_trace_replay tests/fixtures/engine_trace/X.uetr --observations > tests/data/l7_observations/X.txt
//    and review the diff.

#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_observations.hpp"

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace ultra::protocol::trace;

namespace {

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
    if (argc < 4) {
        std::cerr << "usage: test_l7_observations FIXTURE DECISIONS OBSERVATIONS\n";
        return 2;
    }
    std::vector<Record> records;
    std::string error;
    if (!readTraceFile(argv[1], records, &error)) {
        std::cerr << "FAIL: " << argv[1] << ": " << error << "\n";
        return 1;
    }
    const auto obs = extractObservations(records);

    bool ok = false;
    std::vector<std::pair<unsigned long long, unsigned>> acks;  // (t, word) of each ack line
    for (const std::string& line : readLines(argv[2], ok)) {
        std::istringstream in(line);
        unsigned long long t = 0;
        std::string what;
        in >> t >> what;
        if (what != "ack") continue;
        const size_t w = line.find(" word=");
        acks.emplace_back(t, static_cast<unsigned>(std::stoul(line.substr(w + 6))));
    }
    if (!ok) {
        std::cerr << "FAIL: no decision golden " << argv[2] << "\n";
        return 1;
    }
    int failures = 0;
    if (obs.size() != acks.size()) {
        std::cerr << "FAIL: " << obs.size() << " observations for " << acks.size() << " tone ACKs\n";
        ++failures;
    }
    for (size_t i = 0; i < obs.size() && i < acks.size(); ++i) {
        if (obs[i].t_ms != acks[i].first || obs[i].ack_word != acks[i].second) {
            std::cerr << "FAIL: observation " << i << " at " << obs[i].t_ms << " word " << unsigned(obs[i].ack_word)
                      << " pairs with no ack (golden: " << acks[i].first << " word " << acks[i].second << ")\n";
            ++failures;
            break;
        }
    }

    const auto want = readLines(argv[3], ok);
    if (!ok) {
        std::cerr << "FAIL: no observation golden " << argv[3] << " (regenerate: engine_trace_replay "
                  << argv[1] << " --observations > " << argv[3] << ")\n";
        return 1;
    }
    size_t i = 0;
    while (i < obs.size() && i < want.size() && describeObservation(obs[i]) == want[i]) ++i;
    if (i != obs.size() || i != want.size()) {
        std::cerr << "FAIL: observation " << i << " moved\n  pinned: " << (i < want.size() ? want[i] : "(none)")
                  << "\n  now:    " << (i < obs.size() ? describeObservation(obs[i]) : "(none)") << "\n";
        ++failures;
    }
    if (failures == 0) {
        std::cout << "L7Observations " << argv[1] << ": " << obs.size() << " observations, one per tone ACK, IDENTICAL\n";
    }
    return failures == 0 ? 0 : 1;
}
