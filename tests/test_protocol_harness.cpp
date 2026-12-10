// N3: the protocol trace harness (docs/ARCHITECTURE_PLAN.md Step 1, tests/protocol_harness.hpp).
//
// Each scenario runs two real ProtocolEngines through a whole session - CONNECT, negotiation, a
// file transfer, DISCONNECT - over the harness's frame channel (airtime, half-duplex, VOX, loss),
// checks what must hold on any correct protocol (the file arrives intact, both stations end
// disconnected, the run is deterministic) and pins the event trace against a golden file in
// tests/fixtures/protocol_trace/. A neutral slice reproduces every golden trace exactly; a
// behaviour or rebuild slice that moves one explains it and re-records with --update.
//
//   test_protocol_harness                 check every scenario
//   test_protocol_harness --update        re-record the golden traces
//   test_protocol_harness --print NAME    print one scenario's trace
//   test_protocol_harness --phy           print the PHY model (EVM reading, decode probability per rung)

#include "protocol_harness.hpp"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

using namespace ultra;
using namespace ultra::protocol_harness;
namespace fs = std::filesystem;

namespace {

struct Scenario {
    const char* name;
    ChannelSetup channel;
    int vox_hang_ms = 0;
    size_t file_bytes = 4096;
    uint64_t limit_ms = 900000;
};

struct Outcome {
    std::string trace;
    bool file_ok = false;
    bool sent_ok = false;
    bool both_disconnected = false;
    uint64_t transfer_ms = 0;
    std::string speed;
};

fs::path writeFile(size_t n) {
    const fs::path p = fs::temp_directory_path() / ("ultra_n3_payload_" + std::to_string(n) + ".bin");
    std::ofstream o(p, std::ios::binary);
    uint32_t x = 0x9e3779b9u;
    for (size_t i = 0; i < n; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        o.put(static_cast<char>(x & 0xff));
    }
    return p;
}

Outcome runScenario(const Scenario& sc) {
    Harness h({"TEST1A", sc.vox_hang_ms}, {"TEST2B", sc.vox_hang_ms}, sc.channel);
    auto& a = h.A().engine();
    auto& b = h.B().engine();
    b.setAutoAccept(true);
    b.setAnswerCalls(true);
    Outcome out;
    bool received = false, sent = false;
    b.setFileReceivedCallback([&](const std::string&, bool ok, const std::string&) {
        received = true;
        out.file_ok = ok;
        h.log('B', std::string("file-received ") + (ok ? "ok" : "FAIL"));
    });
    a.setFileSentCallback([&](bool ok, const std::string&) {
        sent = true;
        out.sent_ok = ok;
        h.log('A', std::string("file-sent ") + (ok ? "ok" : "FAIL"));
    });

    h.run(1000);
    a.connect("TEST2B");
    const bool connected = h.runUntil(
        [&] { return a.isConnected() && b.isConnected() && a.isReadyToSend(); }, 180000);
    if (connected) {
        const fs::path file = writeFile(sc.file_bytes);
        const uint64_t t0 = h.nowMs();
        h.log('A', "send file " + std::to_string(sc.file_bytes) + " bytes");
        a.sendFile(file.string());
        h.runUntil([&] { return received && sent; }, sc.limit_ms);
        out.transfer_ms = h.nowMs() - t0;
        out.speed = h.speedSummary(0, t0);
        h.run(2000);
        h.log('A', "disconnect");
        a.disconnect();
    }
    out.both_disconnected = h.runUntil(
        [&] {
            return a.getState() == protocol::ConnectionState::DISCONNECTED &&
                   b.getState() == protocol::ConnectionState::DISCONNECTED;
        },
        180000);
    h.log('-', "end");
    out.trace = h.traceText();
    return out;
}

std::vector<Scenario> scenarios() {
    std::vector<Scenario> v;
    {
        Scenario s{"awgn20_file"};
        s.channel.snr_db = 20.0f;
        v.push_back(s);
    }
    {
        Scenario s{"awgn0_mcdpsk"};
        s.channel.snr_db = 0.0f;
        s.file_bytes = 1024;
        v.push_back(s);
    }
    {
        Scenario s{"loss20_file"};
        s.channel.snr_db = 15.0f;
        s.channel.frame_loss = 0.20f;
        s.file_bytes = 8192;
        s.channel.seed = 7;
        v.push_back(s);
    }
    {
        Scenario s{"vox500_file"};
        s.channel.snr_db = 20.0f;
        s.vox_hang_ms = 500;
        s.file_bytes = 2048;
        v.push_back(s);
    }
    {
        Scenario s{"outage_file"};
        s.channel.snr_db = 15.0f;
        s.channel.outages = {{25000, 45000}};
        s.file_bytes = 8192;
        v.push_back(s);
    }
    return v;
}

fs::path goldenPath(const char* name) {
    return fs::path(ULTRA_SOURCE_DIR) / "tests" / "fixtures" / "protocol_trace" /
           (std::string(name) + ".txt");
}

std::string readText(const fs::path& p) {
    std::ifstream i(p, std::ios::binary);
    std::stringstream ss;
    ss << i.rdbuf();
    return ss.str();
}

// The first line two traces disagree on.
std::string firstDifference(const std::string& want, const std::string& got) {
    std::istringstream w(want), g(got);
    std::string lw, lg;
    int line = 0;
    while (true) {
        ++line;
        const bool hw = static_cast<bool>(std::getline(w, lw));
        const bool hg = static_cast<bool>(std::getline(g, lg));
        if (!hw && !hg) return "";
        if (!hw || !hg || lw != lg) {
            return "line " + std::to_string(line) + ":\n      golden: " + (hw ? lw : "<end>") +
                   "\n      now:    " + (hg ? lg : "<end>");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    const bool update = argc > 1 && std::strcmp(argv[1], "--update") == 0;
    if (argc > 1 && std::strcmp(argv[1], "--phy") == 0) {
        // The PHY model's table: each rung's EVM reading and decode probability at a true SNR.
        for (float x = 10.0f; x <= 22.0f; x += 1.0f) {
            std::printf("true %4.1f:", x);
            for (uint8_t r = protocol::kRungIdxQpskR14; r < protocol::kRungIdxCount; ++r) {
                const auto p = protocol::coherentRungFromIndex(r);
                const double e = dd_evm::expectedReadingDb(p.mod, x);
                const float eta = protocol::evmDecodeThresholdDb(r);
                const double ps = 1.0 / (1.0 + std::exp(-3.0 * (e - eta)));
                std::printf(" %u:%.1f/%.2f", static_cast<unsigned>(r), e, ps);
            }
            std::printf("  | 64QAM R3/4 eta on QPSK frames %.2f\n",
                        protocol::evmThresholdOnFramesDb(protocol::kRungIdxQam64R34, Modulation::QPSK));
        }
        return 0;
    }
    if (argc > 2 && std::strcmp(argv[1], "--print") == 0) {
        for (const auto& sc : scenarios())
            if (std::strcmp(sc.name, argv[2]) == 0) std::cout << runScenario(sc).trace;
        return 0;
    }
    int failed = 0;
    for (const auto& sc : scenarios()) {
        std::cout << "  " << sc.name << ": ";
        const Outcome o = runScenario(sc);
        std::string why;
        if (!o.file_ok || !o.sent_ok) why = "the file did not arrive intact";
        else if (!o.both_disconnected) why = "the stations did not both disconnect";
        else if (runScenario(sc).trace != o.trace) why = "two runs differ (not deterministic)";
        if (why.empty()) {
            const fs::path g = goldenPath(sc.name);
            if (update) {
                fs::create_directories(g.parent_path());
                std::ofstream(g, std::ios::binary) << o.trace;
            } else if (!fs::exists(g)) {
                why = "no golden trace (run with --update)";
            } else {
                const std::string d = firstDifference(readText(g), o.trace);
                if (!d.empty()) why = "the trace moved at " + d;
            }
        }
        if (why.empty()) {
            std::cout << "PASS (" << o.transfer_ms / 1000.0 << " s transfer"
                      << (update ? ", recorded" : "") << ")\n      " << o.speed << "\n";
        } else {
            std::cout << "FAIL: " << why << "\n";
            ++failed;
        }
    }
    std::cout << (failed ? "FAILED" : "all passed") << "\n";
    return failed ? 1 : 0;
}
