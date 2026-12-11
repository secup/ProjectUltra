// N2: a ProtocolEngine traced through a whole session replays to the same trace (engine_trace_replay):
// two engines connect, the caller sends a file and a message, then closes; each station's recorded
// trace re-drives a fresh engine whose own trace must equal it record for record. A trace that lacks
// an input must diverge, and the file written by TraceWriter must replay as well.
//
// The method scan: every public ProtocolEngine method is classified. A mutator must record (its
// body calls traceRecord or noteSlotLocked); a const query must be declared const; the few that
// do neither say why below. A new public method fails the scan until it is classified, so a new
// input cannot silently escape the trace.

#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_replay.hpp"
#include "protocol/protocol_engine.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::protocol;
using namespace ultra::protocol::trace;
namespace fs = std::filesystem;

namespace {

int g_failures = 0;
#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (!(cond)) {                                           \
            std::cerr << "FAIL: " << msg << "\n";                \
            ++g_failures;                                        \
        } else {                                                 \
            std::cout << "ok: " << msg << "\n";                  \
        }                                                        \
    } while (0)

struct Station {
    explicit Station(const std::string& call) {
        tap = std::make_shared<EngineTap>([this](uint64_t t_ms, Kind kind, const Bytes& body) {
            records.push_back(Record{t_ms, kind, body});
        });
        engine.attachTrace(tap);  // first: the trace starts from a pristine engine
        engine.setLocalCallsign(call);
        engine.setAutoAccept(true);
    }
    ProtocolEngine engine;
    std::shared_ptr<EngineTap> tap;
    std::vector<Record> records;
    std::vector<Bytes> outbox;
    // Data ACKs go as tone bursts, as every production station sends them.
    std::vector<waveform::tone_burst_ack::ToneBurstAckPayload> tone_outbox;
};

// A tone ACK reaches the peer's ACK monitor: the plausibility predicate, then the decode.
void deliverTones(Station& from, ProtocolEngine& to) {
    for (const auto& payload : std::exchange(from.tone_outbox, {})) {
        if (!to.isToneBurstAckCandidatePlausible(payload)) continue;
        waveform::tone_burst_ack::ToneBurstAckDetection d;
        d.payload = payload;
        d.symbol_ms_used = 25;
        d.noise_ratio = 10.0f;
        to.onToneBurstAck(d);
    }
}

// Every slot a front end fills, so the trace carries their outputs and the replay installs them.
void wireFrontEnd(Station& s, const fs::path& rx_dir, uint32_t& clock_ms) {
    ProtocolEngine& e = s.engine;
    e.setTxDataCallback([&s](const Bytes& data, bool) { s.outbox.push_back(data); });
    e.setTransmitToneBurstAckCallback(
        [&s](const waveform::tone_burst_ack::ToneBurstAckPayload& p, bool) {
            s.tone_outbox.push_back(p);
        });
    e.setReceiveDirectory(rx_dir.string());
    // Providers whose answers move: the replay must take them from the trace.
    e.setTxActiveProvider([&clock_ms] { return (clock_ms / 700) % 5 == 0; });
    e.setChannelBusyQuery([&clock_ms] { return (clock_ms / 1100) % 7 == 0; });
    e.setRxActivityQuery([&clock_ms](uint32_t within) { return (clock_ms + within) % 1300 < 200; });
    e.setStationIdLeadCallback([](const Bytes& ident) { return static_cast<uint32_t>(ident.size() * 10); });
    e.setTransmitConnectAckToneCallback(
        [](const waveform::tone_burst_ack::ToneBurstAckPayload&, uint16_t, uint32_t, uint32_t, bool) {
            return false;  // the CONNECT_ACK goes as a frame
        });
    e.setExpectConnectAckToneCallback([](uint16_t, uint32_t, bool) {});
    e.setDataModeChangedCallback([](Modulation, CodeRate, int, float, float, int, int, bool) {});
    e.setModeNegotiatedCallback([](WaveformMode) {});
    e.setConnectWaveformChangedCallback([](WaveformMode) {});
    e.setSessionAddressesCallback([](uint32_t, uint32_t) {});
    e.setHandshakeConfirmedCallback([] {});
    e.setFileProgressCallback([](const FileTransferProgress&) {});
    e.setFileReceivedCallback([](const std::string&, bool, const std::string&) {});
    e.setFileSentCallback([](bool, const std::string&) {});
    e.setOutboundCallStartCallback([] {});
}

struct Session {
    std::vector<Record> alpha;
    std::vector<Record> bravo;
    bool connected = false;
    bool file_sent = false;
};

Session recordSession(const fs::path& dir) {
    Session out;
    uint32_t clock_ms = 0;
    Station a("TEST1A");
    Station b("TEST2B");
    fs::create_directories(dir / "rx_a");
    fs::create_directories(dir / "rx_b");
    wireFrontEnd(a, dir / "rx_a", clock_ms);
    wireFrontEnd(b, dir / "rx_b", clock_ms);
    bool sent_ok = false;
    a.engine.setFileSentCallback([&sent_ok](bool ok, const std::string&) { sent_ok = ok; });

    // An incompressible file: the replay's stand-in must take the same frames.
    const fs::path file = dir / "payload.bin";
    {
        std::mt19937 rng(7);
        std::ofstream f(file, std::ios::binary);
        for (int i = 0; i < 3000; ++i) f.put(static_cast<char>(rng() & 0xFF));
    }
    b.engine.setChannelQuality(18.0f, 0.05f, SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
    {
        snr_scale::ChannelSnr c;
        c.db = 17.3f;
        c.lo_db = -6.0f;
        c.hi_db = 34.0f;
        c.status = snr_scale::ChannelStatus::Measured;
        b.engine.addChannelSnr(c, ReadingLevel::McDpskControl);
    }

    auto step = [&](int n) {
        for (int i = 0; i < n; ++i) {
            for (auto& f : std::exchange(a.outbox, {})) b.engine.onRxData(f);
            for (auto& f : std::exchange(b.outbox, {})) a.engine.onRxData(f);
            deliverTones(a, b.engine);
            deliverTones(b, a.engine);
            clock_ms += 100;
            a.engine.tick(100);
            b.engine.tick(100);
        }
    };
    a.engine.connect("TEST2B");
    for (int i = 0; i < 100 && !(a.engine.isConnected() && b.engine.isConnected()); ++i) step(1);
    out.connected = a.engine.isConnected() && b.engine.isConnected();
    a.engine.sendFile(file.string());
    for (int i = 0; i < 1200 && !sent_ok; ++i) step(1);
    out.file_sent = sent_ok;
    a.engine.sendMessage("a short text the trace never holds");
    step(100);
    a.engine.disconnect();
    step(300);
    a.tap->flush();
    b.tap->flush();
    out.alpha = a.records;
    out.bravo = b.records;
    return out;
}

void expectReplays(const std::vector<Record>& records, const char* who) {
    const ReplayResult r = replayTrace(records);
    if (!r.ok) std::cerr << "  " << who << " divergence: " << r.divergence << "\n";
    CHECK(r.ok, std::string(who) + ": the replay reproduces the recorded trace (" +
                    std::to_string(r.matched) + "/" + std::to_string(r.records) + " records, " +
                    std::to_string(r.outputs) + " outputs)");
    CHECK(!r.environment_differs, std::string(who) + ": recorded under this process's switches");
    CHECK(r.outputs > 20, std::string(who) + ": the session produced outputs to compare");
}

bool hasKind(const std::vector<Record>& records, Kind kind) {
    for (const auto& r : records) {
        if (r.kind == kind) return true;
    }
    return false;
}

std::string slurp(const fs::path& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

// Public methods that neither record nor are const, and why that keeps the trace complete.
const std::set<std::string> kUntracedByDesign = {
    // Its output is recorded where it fires (handleTxFrame's OutTxData).
    "setTxDataCallback",
    // Fired from the engine's own constructor lambdas, which record the outputs.
    "setMessageReceivedCallback", "setMessageTxStatusCallback", "setConnectionChangedCallback",
    "setStationConnectionChangedCallback", "setDisconnectTeardownCallback", "setIncomingCallCallback",
    "setPeerClosedCallback", "setLocalCloseCallback", "setDataReceivedCallback",
    // The trace's own plumbing.
    "attachTrace", "setSteadyClock", "setLockFreeInputSources",
    // Written lock-free from other threads: recorded where Connection reads them
    // (QueryTxPaprOffset, QueryIdLeadUnsent), the only point in the engine's sequence they have.
    "setTxPaprOffsetDb", "noteStationIdLeadUnsent",
    // Ticks are recorded by the tap (coalesced runs), not through traceRecord.
    "tick",
    // The HARQ buffer the decoder fills; the engine only hands its pointer out.
    "softCombineBuffer",
};

void scanPublicMethods() {
    const fs::path src = fs::path(ULTRA_SOURCE_DIR) / "src" / "protocol";
    const std::string hpp = slurp(src / "protocol_engine.hpp");
    const std::string cpp = slurp(src / "protocol_engine.cpp");
    CHECK(!hpp.empty() && !cpp.empty(), "the scan reads protocol_engine.hpp/.cpp");
    const size_t cls = hpp.find("class ProtocolEngine {");
    const size_t pub = hpp.find("public:", cls);
    const size_t priv = hpp.find("\nprivate:", pub);
    CHECK(cls != std::string::npos && pub != std::string::npos && priv != std::string::npos,
          "the scan finds ProtocolEngine's public section");
    if (cls == std::string::npos || pub == std::string::npos || priv == std::string::npos) return;
    std::string decl = hpp.substr(pub, priv - pub);
    // Drop comments so a method named in prose is not read as one.
    decl = std::regex_replace(decl, std::regex("//[^\n]*"), "");
    // A declaration: a return type, a name, a parameter list (possibly multi-line), its qualifiers.
    const std::regex method(R"((?:^|\n)\s*(?:virtual\s+|static\s+|explicit\s+)?[\w:<>,\s\*&]+?[\s\*&](\w+)\s*\(([^;{]*?)\)\s*(const)?\s*(?:noexcept)?\s*(?:override)?\s*[;{])");
    std::set<std::string> seen;
    int classified = 0;
    for (auto it = std::sregex_iterator(decl.begin(), decl.end(), method); it != std::sregex_iterator(); ++it) {
        const std::string name = (*it)[1];
        const bool is_const = (*it)[3].matched;
        if (name == "ProtocolEngine" || name == "operator" || name == "lock" || name == "unlock") continue;
        if (!seen.insert(name + (is_const ? " const" : "")).second) continue;
        if (is_const) {
            ++classified;
            continue;
        }
        if (kUntracedByDesign.count(name)) {
            ++classified;
            continue;
        }
        // Every definition of the name in the .cpp (overloads included) must record.
        const std::regex def("ProtocolEngine::" + name + "\\(");
        bool found = false;
        bool records = true;
        for (auto d = std::sregex_iterator(cpp.begin(), cpp.end(), def); d != std::sregex_iterator(); ++d) {
            found = true;
            const size_t from = static_cast<size_t>(d->position());
            const size_t body = cpp.find('{', from);
            const size_t end = cpp.find("\n}\n", body);
            const std::string text = cpp.substr(from, end - from);
            // The legacy tone-ACK overload forwards to the recording one.
            records = records && (text.find("traceRecord(") != std::string::npos ||
                                  text.find("noteSlotLocked(") != std::string::npos ||
                                  text.find("setTransmitToneBurstAckCallback(TransmitToneBurstAckCallback(") !=
                                      std::string::npos);
        }
        CHECK(found && records, "public method " + name + " records its call or is classified");
        ++classified;
    }
    std::cout << "  scanned " << seen.size() << " public methods\n";
    CHECK(seen.size() > 100, "the scan sees the whole public interface");
    CHECK(seen.count("onRxData") && seen.count("isConnected const") && seen.count("setChannelQuality"),
          "the scan reads multi-line and const declarations");
}

}  // namespace

// Fixture mode: replay one recorded trace (tests/fixtures/engine_trace/*.uetr, from the GUI gate's
// --engine-trace) under its recorded switches. One process per fixture: the switches are global.
int replayFixture(const char* path) {
    std::vector<Record> records;
    std::string error;
    if (!readTraceFile(path, records, &error)) {
        std::cerr << "FAIL: " << path << ": " << error << "\n";
        return 1;
    }
    const std::string env = applyRecordedEnvironment(records);
    std::cout << "environment: " << (env.empty() ? "(defaults)" : env) << "\n";
    const ReplayResult r = replayTrace(records);
    std::cout << "records " << r.records << ", matched " << r.matched << ", outputs " << r.outputs << "\n";
    if (!r.ok || r.environment_differs) {
        std::cerr << "FAIL: " << path << " diverged: " << r.divergence << "\n";
        return 1;
    }
    std::cout << "EngineTraceReplay fixture: IDENTICAL\n";
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1) return replayFixture(argv[1]);
    scanPublicMethods();

    const fs::path dir = fs::temp_directory_path() /
                         ("ultra_engine_trace_replay_" + std::to_string(std::random_device{}()));
    fs::create_directories(dir);

    const Session s = recordSession(dir);
    CHECK(s.connected, "the two engines connect");
    CHECK(s.file_sent, "the file transfer completes");
    CHECK(hasKind(s.alpha, Kind::QuerySteadyClock), "the steady clock's readings are recorded");
    CHECK(hasKind(s.alpha, Kind::QueryTxActive) && hasKind(s.alpha, Kind::QueryChannelBusy),
          "the providers' answers are recorded");
    CHECK(hasKind(s.bravo, Kind::RxData) && hasKind(s.bravo, Kind::ChannelQuality) &&
              hasKind(s.bravo, Kind::ChannelSnr),
          "the receive path's inputs are recorded");

    expectReplays(s.alpha, "ALPHA (sender)");
    expectReplays(s.bravo, "BRAVO (receiver)");

    // A trace that lacks an input diverges: drop BRAVO's channel-quality reading.
    {
        std::vector<Record> cut;
        bool dropped = false;
        for (const auto& r : s.bravo) {
            if (!dropped && r.kind == Kind::ChannelQuality) {
                dropped = true;
                continue;
            }
            cut.push_back(r);
        }
        const ReplayResult r = replayTrace(cut);
        std::cout << "  without the channel-quality input: " << r.divergence << "\n";
        CHECK(dropped && !r.ok, "a trace without one of its inputs diverges");
    }
    // ... and so does one whose provider answered otherwise.
    {
        std::vector<Record> flipped = s.alpha;
        for (auto& r : flipped) {
            if (r.kind == Kind::QueryChannelBusy && !r.body.empty() && r.body[0] == 1) {
                r.body[0] = 0;
                break;
            }
        }
        const ReplayResult r = replayTrace(flipped);
        std::cout << "  with one carrier-sense answer flipped: " << r.divergence << "\n";
        CHECK(!r.ok, "a trace whose provider answered otherwise diverges");
    }

    // The file TraceWriter writes replays too, and holds no content.
    {
        const fs::path path = dir / "bravo.uetr";
        {
            TraceWriter writer;
            CHECK(writer.open(path.string()), "the trace file opens");
            for (const auto& r : s.bravo) writer.append(r.t_ms, r.kind, r.body);
            writer.close();
        }
        std::vector<Record> back;
        std::string error;
        CHECK(readTraceFile(path.string(), back, &error), "the trace file reads back: " + error);
        const ReplayResult r = replayTrace(back);
        CHECK(r.ok, "the trace file replays: " + r.divergence);
        std::ifstream f(path, std::ios::binary);
        const std::string bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        CHECK(bytes.find("short text") == std::string::npos, "the message text is not in the trace");
        CHECK(bytes.find("payload.bin") == std::string::npos, "the file name is not in the trace");
        std::cout << "  trace file: " << bytes.size() << " bytes for " << s.bravo.size() << " records\n";
    }

    std::error_code ec;
    fs::remove_all(dir, ec);
    if (g_failures) {
        std::cerr << g_failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "EngineTraceReplay: all checks passed\n";
    return 0;
}
