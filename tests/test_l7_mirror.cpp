// L7 slice 7, step D2 (docs/L7_SHADOW_MODE_DESIGN.md §4): the production mirror.
//
//   test_l7_mirror FIXTURE.uetr REPORT.txt
//
// Runs production's own OFDM rung decision (OfdmRateAuthority, the code Connection calls) on the
// observations extracted from a recorded session (engine_trace_observations.hpp) - no Connection, no
// replay - and compares each tone ACK's rung with the one production sent. Where they differ the
// observation lacks an input production read (MISSING_INPUT) or the word came from a decider the
// mirror does not run (NOT_MODELLED: the waveform follow, the ACK composer's overwrites, MC-DPSK).
//
// One input is not in today's traces: the latent controller's seed rung (the connect pick before its
// first-group cap). The mirror runs every seed and reports which reproduce production.
//
// The report is pinned (tests/data/l7_mirror/): a coverage change is a reviewed diff. Regenerate with
//   test_l7_mirror FIXTURE.uetr --print > tests/data/l7_mirror/X.txt

#include "protocol/connection_policy.hpp"
#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_decisions.hpp"
#include "protocol/engine_trace_observations.hpp"
#include "protocol/ofdm_rate_authority.hpp"
#include "protocol/rung_catalog.hpp"
#include "protocol/waveform_selection.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <iostream>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::protocol;
using namespace ultra::protocol::trace;

namespace {

enum class Verdict { Match, Diff, NotModelled };

struct Step {
    Verdict verdict = Verdict::NotModelled;
    uint8_t mirror_cmd = kRungIdxNone;
    std::string why;
};

// One run of the mirror over a session's observations with the given latent seed rung.
std::vector<Step> runMirror(const std::vector<LinkObservation>& obs, uint8_t seed) {
    OfdmRateAuthority auth_storage;
    OfdmRateAuthority* authp = &auth_storage;
    uint8_t cmd = kRungIdxNone;
    bool steady = false;
    uint8_t bootstrap = seed;
    bool waiting = false, spent = false, rollback = false, failed = false;
    int clean_groups = 0, pending_base = 0;
    OfdmRateShared sh{cmd, steady, bootstrap, waiting, spent, clean_groups, pending_base, rollback, failed};
    bool measured = false;

    std::vector<Step> out;
    std::vector<std::unique_ptr<OfdmRateAuthority>> restarted;
    for (const LinkObservation& o : obs) {
        Step step;
        if (o.crossed_to_ofdm) {
            // The follow's crossing to OFDM: resetAdaptiveDecisionState + resetOfdmLadderState.
            restarted.push_back(std::make_unique<OfdmRateAuthority>());
            authp = restarted.back().get();
            cmd = kRungIdxNone;
            waiting = spent = rollback = failed = false;
            clean_groups = pending_base = 0;
            measured = false;
        }
        if (o.channel_measured) measured = true;
        const bool ofdm = o.waveform == WaveformMode::OFDM_CHIRP || o.waveform == WaveformMode::OFDM_NARROW;
        const uint8_t cur = coherentRungIndexFor(o.mod, o.rate);
        OfdmRateSession s;
        s.cur = cur;
        s.narrow = o.waveform == WaveformMode::OFDM_NARROW;
        s.data_mod = o.mod;
        s.data_frame_cw = o.cw;
        s.rate_adaptation_active = ofdm;  // no operator pin in these recordings
        s.probe_allowed = true;
        const auto now = std::chrono::steady_clock::time_point(std::chrono::milliseconds(o.t_ms));

        auto decide = [&](bool all_ok, uint8_t k, uint8_t m, bool proven) {
            if (!ofdm) { cmd = kRungIdxNone; return; }
            if (proven && m > 0) measured = true;
            if (!measured) { cmd = kRungIdxNone; return; }
            const OfdmRateObservation ro{all_ok, k, m, proven, o.frame_evm_db, o.frame_carriers,
                                         o.frame_tcv, now};
            authp->decide(ro, s, sh);
        };
        if (!ofdm) {
            step.why = (o.ack_word & 0x0F) >= rung::kMcDpskWordBase
                           ? "MC-DPSK rung (McDpskRateAuthority)"
                           : "an up-crossing to OFDM (WaveformFollowPolicy)";
            out.push_back(step);
            continue;
        }
        if (o.event == ObservationEvent::OfdmGroup) {
            const uint8_t k = static_cast<uint8_t>(std::min<unsigned>(o.delivered_k, o.frames_m));
            decide(o.all_ok, k, o.frames_m, o.geometry_proven);
        } else if (o.event == ObservationEvent::AnchoredNoGroup) {
            OfdmRateAuthority::failClosedStartupProbe(cur, sh, "anchored no-group backstop");
            if (connection_policy::shouldGradeAnchoredBackstopAsCrater(o.payload_seen)) {
                decide(false, 0, 0, false);
            }
        }
        step.mirror_cmd = cmd;
        const uint8_t sent = o.ack_word & 0x0F;
        if (sent >= rung::kMcDpskWordBase) {
            step.verdict = Verdict::NotModelled;
            step.why = "a crossing to MC-DPSK (WaveformFollowPolicy)";
        } else if (sent == cmd) {
            step.verdict = Verdict::Match;
        } else if (o.content_complete && sent == cur) {
            step.verdict = Verdict::NotModelled;
            step.why = "the composer's FINAL hold (mirror commands " + describeRungWord(cmd) + ")";
        } else {
            step.verdict = Verdict::Diff;
            step.why = "mirror commands " + describeRungWord(cmd);
        }
        out.push_back(step);
    }
    return out;
}

std::vector<std::string> report(const std::vector<LinkObservation>& obs) {
    std::vector<std::string> lines;
    // Which seeds reproduce every modelled decision.
    std::vector<uint8_t> seeds = {kRungIdxNone};
    for (const rung::OfdmRung& r : rung::kOfdm) seeds.push_back(r.id);
    std::string consistent;
    size_t best_matches = 0;
    uint8_t best_seed = kRungIdxNone;
    for (uint8_t seed : seeds) {
        const auto steps = runMirror(obs, seed);
        size_t matches = 0, diffs = 0;
        for (const auto& st : steps) {
            if (st.verdict == Verdict::Match) ++matches;
            if (st.verdict == Verdict::Diff) ++diffs;
        }
        if (diffs == 0) consistent += (consistent.empty() ? "" : ",") + std::to_string(seed);
        if (matches > best_matches) { best_matches = matches; best_seed = seed; }
    }
    lines.push_back("seeds reproducing every modelled decision (MISSING_INPUT: the seed rung): " +
                    (consistent.empty() ? std::string("none") : consistent));
    const auto steps = runMirror(obs, best_seed);
    size_t m = 0, d = 0, n = 0;
    for (size_t i = 0; i < steps.size(); ++i) {
        const auto& st = steps[i];
        const char* v = st.verdict == Verdict::Match ? "MATCH" : st.verdict == Verdict::Diff ? "DIFF" : "NOT_MODELLED";
        (st.verdict == Verdict::Match ? m : st.verdict == Verdict::Diff ? d : n)++;
        char line[256];
        std::snprintf(line, sizeof line, "%llu sent=%s %s%s%s",
                      static_cast<unsigned long long>(obs[i].t_ms),
                      describeRungWord(obs[i].ack_word).c_str(), v, st.why.empty() ? "" : ": ",
                      st.why.c_str());
        lines.push_back(line);
    }
    char sum[160];
    std::snprintf(sum, sizeof sum, "seed %u: %zu match, %zu diff, %zu not modelled", best_seed, m, d, n);
    lines.push_back(sum);
    return lines;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: test_l7_mirror FIXTURE (REPORT.txt | --print)\n";
        return 2;
    }
    std::vector<Record> records;
    std::string error;
    if (!readTraceFile(argv[1], records, &error)) {
        std::cerr << "FAIL: " << argv[1] << ": " << error << "\n";
        return 1;
    }
    const auto lines = report(extractObservations(records));
    if (std::string(argv[2]) == "--print") {
        for (const auto& l : lines) std::printf("%s\n", l.c_str());
        return 0;
    }
    std::ifstream in(argv[2]);
    if (!in) {
        std::cerr << "FAIL: no report " << argv[2] << "\n";
        return 1;
    }
    std::vector<std::string> want;
    std::string l;
    while (std::getline(in, l)) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty()) want.push_back(l);
    }
    size_t i = 0;
    while (i < lines.size() && i < want.size() && lines[i] == want[i]) ++i;
    if (i == lines.size() && i == want.size()) {
        std::cout << "L7Mirror " << argv[1] << ": " << lines.back() << "\n";
        return 0;
    }
    std::cerr << "FAIL: mirror report line " << i << " moved\n  pinned: " << (i < want.size() ? want[i] : "(none)")
              << "\n  now:    " << (i < lines.size() ? lines[i] : "(none)") << "\n";
    return 1;
}
