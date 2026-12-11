#include "tnc/tnc_session.hpp"
#include "tnc/tnc_monitor.hpp"

#include "protocol/compression.hpp"
#include "ultra/version.hpp"

#include <filesystem>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iostream>
#include <initializer_list>
#include <stdexcept>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <string_view>
#include <vector>

// Two-station behaviour is covered by two real ultra_tnc stations over ota_simulator:
// tools/tnc_scenario.py (reconnect, short, pingpong, abort, ...) and CTest UltraTncSimAudio.

using ultra::tnc::ModemAdapter;
using ultra::tnc::ModemStats;
using ultra::tnc::State;
using ultra::tnc::TNCSession;

namespace {

std::string versionLine() {
    return std::string("VERSION ") + ultra::kProjectUltraVersion + "\r";
}

// The host's data is staged and flushed once the port has been quiet for
// TNCSession::kDataTxBulkQuietMs (1500 ms, flush-batching is the default); tick past it.
constexpr uint32_t kBulkQuietFlushMs = 1600;

struct FakeModemAdapter : ModemAdapter {
    struct ConnectCall {
        std::string src;
        std::string dst;
    };

    std::vector<std::vector<std::string>> set_mycall_calls;
    std::vector<int> set_bandwidth_calls;
    std::vector<bool> set_listen_calls;
    std::vector<ConnectCall> start_connect_calls;
    int disconnect_calls = 0;
    int abort_calls = 0;
    std::vector<std::vector<uint8_t>> send_binary_calls;

    int backlog_bytes = 0;
    int snr_db = 0;
    int bitrate_bps = 0;
    State state = State::IDLE;
    ModemStats stats {};

    void setMyCall(const std::vector<std::string>& calls) override {
        set_mycall_calls.push_back(calls);
    }

    void setBandwidth(int hz) override {
        set_bandwidth_calls.push_back(hz);
    }

    void setListen(bool on) override {
        set_listen_calls.push_back(on);
    }

    // LISTEN ASK: the modem parks calls for the host (Connection::acceptCall / rejectCall).
    bool listen_ask_supported = true;
    int set_listen_ask_calls = 0;
    bool setListenAsk() override {
        ++set_listen_ask_calls;
        return listen_ask_supported;
    }
    bool accept_result = true;
    int accept_calls = 0;
    bool acceptCall() override {
        ++accept_calls;
        return accept_result;
    }
    bool reject_result = true;
    int reject_calls = 0;
    bool rejectCall() override {
        ++reject_calls;
        return reject_result;
    }

    void startConnect(const std::string& src, const std::string& dst) override {
        start_connect_calls.push_back({src, dst});
    }

    void disconnect() override {
        ++disconnect_calls;
    }

    void abort() override {
        ++abort_calls;
    }

    int cancel_calls = 0;
    void cancelCall() override {
        ++cancel_calls;
    }

    bool send_binary_should_fail = false;
    bool sendBinary(const std::vector<uint8_t>& bytes) override {
        send_binary_calls.push_back(bytes);
        return !send_binary_should_fail;
    }

    std::vector<std::string> send_file_calls;
    bool sendFile(const std::string& path) override {
        send_file_calls.push_back(path);
        return !send_binary_should_fail;
    }

    std::vector<std::string> send_message_calls;
    int sendMessage(const std::string& text) override {
        send_message_calls.push_back(text);
        return send_binary_should_fail ? 0 : static_cast<int>(send_message_calls.size());
    }

    std::vector<std::string> send_named_file_calls;
    bool sendNamedFile(const std::string& path) override {
        send_named_file_calls.push_back(path);
        return !send_binary_should_fail;
    }

    // MONITOR ON|OFF (TNC extension).
    std::vector<bool> set_monitor_calls;
    bool monitor_supported = true;
    bool setMonitor(bool on) override {
        set_monitor_calls.push_back(on);
        return monitor_supported || !on;
    }
    // MONITOR SAVE <dir>|OFF (TNC extension).
    std::vector<std::string> monitor_save_calls;
    bool setMonitorSaveDirectory(const std::string& dir) override {
        monitor_save_calls.push_back(dir);
        return monitor_supported || dir.empty();
    }

    int getTxBackloggBytes() const override {
        return backlog_bytes;
    }

    int getCurrentSNR_db() const override {
        return snr_db;
    }

    int getCurrentBitrate_bps() const override {
        return bitrate_bps;
    }

    State getState() const override {
        return state;
    }

    ModemStats getStats() const override {
        return stats;
    }
};

struct Harness {
    FakeModemAdapter modem;
    std::vector<std::string> lines;
    std::vector<std::vector<uint8_t>> data_out;
    // The operator-facing warnings (TNCSession::warnInertCommand), captured instead of logged.
    std::vector<std::string> warnings;
    TNCSession session;

    Harness()
        : session(
              modem,
              [this](std::string_view line) { lines.emplace_back(line); },
              [this](const std::vector<uint8_t>& bytes) { data_out.push_back(bytes); }) {
        session.setWarningSinkForTesting(
            [this](std::string_view line) { warnings.emplace_back(line); });
    }

    void clear() {
        lines.clear();
        data_out.clear();
        warnings.clear();
    }
};

struct Runner {
    int tests_run = 0;
    int tests_failed = 0;
    std::string current_group;

    void group(const std::string& name) {
        current_group = name;
        std::cout << "\n[" << name << "]\n";
    }

    void run(const std::string& name, const std::function<void()>& body) {
        ++tests_run;
        try {
            body();
            std::cout << "  PASS " << name << "\n";
        } catch (const std::exception& ex) {
            ++tests_failed;
            std::cout << "  FAIL " << name << ": " << ex.what() << "\n";
        }
    }
};

void expect(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void expectState(State actual, State expected, const std::string& message) {
    if (actual != expected) {
        throw std::runtime_error(message);
    }
}

void expectLines(const Harness& h, std::initializer_list<std::string> expected) {
    std::vector<std::string> want(expected);
    if (h.lines != want) {
        std::string msg = "line mismatch: got [";
        for (const auto& line : h.lines) {
            msg += line;
            msg += ",";
        }
        msg += "] expected [";
        for (const auto& line : want) {
            msg += line;
            msg += ",";
        }
        msg += "]";
        throw std::runtime_error(msg);
    }
}

void expectNoLines(const Harness& h) {
    expect(h.lines.empty(), "expected no emitted control lines");
}

void enterReady(Harness& h) {
    h.session.handleControlLine("MYCALL VK2XYZ");
    h.clear();
}

void enterListening(Harness& h) {
    enterReady(h);
    h.session.handleControlLine("LISTEN ON");
    h.clear();
}

void enterListeningAsk(Harness& h) {
    enterReady(h);
    h.session.handleControlLine("LISTEN ASK");
    h.clear();
}

// LISTEN ASK with VK2ABC's call offered (INCOMING VK2ABC already read).
void enterOffered(Harness& h) {
    enterListeningAsk(h);
    h.session.onModemIncomingCall("VK2ABC");
    h.clear();
}

void enterConnecting(Harness& h) {
    enterReady(h);
    h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
    h.clear();
}

void enterConnected(Harness& h) {
    enterConnecting(h);
    h.session.onModemConnected("VK2XYZ", "VK2ABC", 2300);
    h.clear();
}


} // namespace

int main() {
    Runner runner;

    runner.group("Parser");
    runner.run("empty line emits nothing", [] {
        Harness h;
        expect(!h.session.handleControlLine(""), "empty line should return false");
        expectNoLines(h);
    });
    runner.run("whitespace line emits nothing", [] {
        Harness h;
        expect(!h.session.handleControlLine("   \t  "), "whitespace line should return false");
        expectNoLines(h);
    });
    runner.run("CRLF residue emits WRONG once", [] {
        Harness h;
        expect(!h.session.handleControlLine("\r\n"), "CRLF residue should be invalid");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("trailing whitespace is trimmed", [] {
        Harness h;
        h.session.handleControlLine("VERSION   ");
        expectLines(h, {versionLine()});
    });
    runner.run("unknown command emits WRONG", [] {
        Harness h;
        h.session.handleControlLine("BOGUS");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("lowercase command parses", [] {
        Harness h;
        h.session.handleControlLine("version");
        expectLines(h, {versionLine()});
    });
    runner.run("leading whitespace is trimmed", [] {
        Harness h;
        h.session.handleControlLine("   VERSION");
        expectLines(h, {versionLine()});
    });
    runner.run("extra space between command and args is accepted", [] {
        Harness h;
        h.session.handleControlLine("MYCALL    VK2XYZ");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::READY, "MYCALL should enter READY");
    });
    runner.run("trailing comment is not supported", [] {
        Harness h;
        h.session.handleControlLine("VERSION # comment");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("embedded newline is invalid", [] {
        Harness h;
        h.session.handleControlLine("VERSION\n");
        expectLines(h, {"WRONG\r"});
    });

    runner.group("MYCALL");
    runner.run("MYCALL from IDLE enters READY", [] {
        Harness h;
        h.session.handleControlLine("MYCALL VK2XYZ");
        expectState(h.session.getState(), State::READY, "state should be READY");
        expect(h.session.getMyCall() == "VK2XYZ", "primary callsign should be stored");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_mycall_calls.size() == 1, "modem setMyCall should be called");
        expect(h.modem.set_mycall_calls[0] == std::vector<std::string>{"VK2XYZ"}, "setMyCall args mismatch");
    });
    runner.run("MYCALL normalizes lowercase callsigns", [] {
        Harness h;
        h.session.handleControlLine("MYCALL vk2xyz");
        expect(h.session.getMyCall() == "VK2XYZ", "callsign should be uppercased");
        expect(h.modem.set_mycall_calls[0][0] == "VK2XYZ", "modem callsign should be uppercased");
    });
    runner.run("MYCALL accepts primary plus four secondaries", [] {
        Harness h;
        h.session.handleControlLine("MYCALL VK2XYZ VK2-1 VK2-2 VK2-3 VK2-4");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_mycall_calls[0].size() == 5, "expected five calls");
        expect(h.modem.set_mycall_calls[0][4] == "VK2-4", "secondary callsign missing");
    });
    runner.run("MYCALL without args is WRONG", [] {
        Harness h;
        h.session.handleControlLine("MYCALL");
        expectLines(h, {"WRONG\r"});
        expectState(h.session.getState(), State::IDLE, "state should remain IDLE");
    });
    runner.run("MYCALL rejects six calls", [] {
        Harness h;
        h.session.handleControlLine("MYCALL VK2XYZ VK2-1 VK2-2 VK2-3 VK2-4 VK2-5");
        expectLines(h, {"WRONG\r"});
        expect(h.modem.set_mycall_calls.empty(), "modem should not be called");
    });
    runner.run("MYCALL rejects invalid punctuation", [] {
        Harness h;
        h.session.handleControlLine("MYCALL invalid_call");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("MYCALL and CONNECT take a portable call's '/'", [] {
        // BUG-TNC-PORTABLE-CALL-REFUSED: the wire carries '/' (packCallsign48, the GUI, the
        // callbook), the TNC answered WRONG.
        Harness h;
        h.session.handleControlLine("MYCALL VE3ABC/P");
        expectLines(h, {"OK\r"});
        expect(!h.modem.set_mycall_calls.empty() && h.modem.set_mycall_calls[0][0] == "VE3ABC/P",
               "the modem must get the portable call");
        h.clear();
        h.session.handleControlLine("CONNECT VE3ABC/P VE3/W1AW");
        expectLines(h, {"OK\r"});
        {
            // The longest the protocol carries, exactly (INV-CALLSIGN-CODEC-001).
            Harness l;
            l.session.handleControlLine("MYCALL VP2V/VE2ABC-15");
            expectLines(l, {"OK\r"});
            expect(!l.modem.set_mycall_calls.empty() && l.modem.set_mycall_calls[0][0] == "VP2V/VE2ABC-15",
                   "the modem must get the 11-character call and its SSID uncut");
        }
        // Refused, never cut: a 12-character base, an SSID with a leading zero, a '-' in the base.
        for (const char* bad : {"MYCALL /VE3ABC", "MYCALL VE3ABC/", "MYCALL VE3//ABC", "MYCALL VP2V/VE2ABCD",
                                "MYCALL W1AW-07", "MYCALL K1-A"}) {
            Harness b;
            b.session.handleControlLine(bad);
            expectLines(b, {"WRONG\r"});
        }
    });
    runner.run("a portable call's bulk unit stages to a real file", [] {
        // The staged unit's name carries MYCALL; a '/' in it named a directory that does not exist.
        Harness h;
        h.session.handleControlLine("MYCALL VE3ABC/P");
        h.session.handleControlLine("LISTEN ON");
        h.session.handleControlLine("CONNECT VE3ABC/P VK2ABC");
        h.session.onModemConnected("VE3ABC/P", "VK2ABC", 2300);
        h.clear();
        h.session.handleDataBytes(std::vector<uint8_t>(5000, 'A'));
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_file_calls.size() == 1, "the bulk write should stage one unit");
        expect(!h.modem.send_file_calls.empty() && std::filesystem::exists(h.modem.send_file_calls[0]),
               "the staged unit must exist on disk");
        h.session.onModemDisconnected();
    });
    runner.run("MYCALL rejects invalid SSID", [] {
        Harness h;
        h.session.handleControlLine("MYCALL VK2XYZ-99");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("MYCALL while connected is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("MYCALL VK2NEW");
        expectLines(h, {"WRONG\r"});
        expectState(h.session.getState(), State::CONNECTED, "state should remain CONNECTED");
    });

    runner.group("State Transitions");
    runner.run("LISTEN ON from IDLE is WRONG", [] {
        Harness h;
        h.session.handleControlLine("LISTEN ON");
        expectLines(h, {"WRONG\r"});
        expectState(h.session.getState(), State::IDLE, "state should remain IDLE");
    });
    runner.run("LISTEN ON from READY enters LISTENING", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("LISTEN ON");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::LISTENING, "state should be LISTENING");
        expect(h.modem.set_listen_calls == std::vector<bool>{true}, "listen true not sent");
    });
    runner.run("LISTEN CQ behaves like LISTEN ON", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("LISTEN CQ");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::LISTENING, "state should be LISTENING");
    });
    runner.run("LISTEN OFF from LISTENING returns READY", [] {
        Harness h;
        enterListening(h);
        h.session.handleControlLine("LISTEN OFF");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::READY, "state should be READY");
        expect(h.modem.set_listen_calls == std::vector<bool>{true, false}, "listen false not sent");
    });
    runner.run("LISTEN OFF from READY is an OK no-op", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("LISTEN OFF");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::READY, "state should stay READY");
        expect(h.modem.set_listen_calls.empty(), "READY LISTEN OFF should not call modem");
    });
    runner.run("LISTEN ON survives the end of an inbound session", [] {
        // BUG-TNC-LISTEN-LOST-AFTER-SESSION: the modem still accepts calls after a session ends;
        // the host must still be told about the next one.
        Harness h;
        enterListening(h);
        h.session.onModemConnected("VK2ABC", "VK2XYZ", 2300);
        h.session.onModemDisconnected();
        expectState(h.session.getState(), State::LISTENING, "a standing LISTEN ON must resume");
        h.clear();
        h.session.onModemConnected("VK2DEF", "VK2XYZ", 2300);
        expectState(h.session.getState(), State::CONNECTED, "the second call must reach the host");
    });
    runner.run("LISTEN ON resumes after an outbound session", [] {
        Harness h;
        enterListening(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        h.session.onModemConnected("VK2XYZ", "VK2ABC", 2300);
        h.session.onModemDisconnected();
        expectState(h.session.getState(), State::LISTENING, "listening must resume after the call");
        expect(!h.modem.set_listen_calls.empty() && h.modem.set_listen_calls.back(),
               "the modem must accept calls again");
    });
    runner.run("MYCALL keeps a standing LISTEN ON", [] {
        Harness h;
        enterListening(h);
        h.session.handleControlLine("MYCALL VK2XYZ");
        expectState(h.session.getState(), State::LISTENING, "MYCALL must not end listening");
    });
    runner.run("LISTEN OFF while CONNECTED is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("LISTEN OFF");
        expectLines(h, {"WRONG\r"});
        expectState(h.session.getState(), State::CONNECTED, "state should remain CONNECTED");
    });
    runner.run("CONNECT from READY starts CONNECTING", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::CONNECTING, "state should be CONNECTING");
        expect(h.modem.start_connect_calls.size() == 1, "startConnect should be called");
        expect(h.modem.start_connect_calls[0].src == "VK2XYZ", "source call mismatch");
        expect(h.modem.start_connect_calls[0].dst == "VK2ABC", "dest call mismatch");
    });
    runner.run("CONNECT from IDLE is WRONG", [] {
        Harness h;
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("CONNECT while CONNECTED is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("CONNECT from LISTENING disables listen and starts CONNECTING", [] {
        Harness h;
        enterListening(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::CONNECTING, "state should be CONNECTING");
        expect(h.modem.set_listen_calls == std::vector<bool>{true, false}, "listen should be disabled");
    });
    runner.run("CONNECT without args is WRONG", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("CONNECT");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("CONNECT rejects invalid callsigns", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("CONNECT VK2XYZ bad_call");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("DISCONNECT from CONNECTED enters DISCONNECTING", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("DISCONNECT");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::DISCONNECTING, "state should be DISCONNECTING");
        expect(h.modem.disconnect_calls == 1, "disconnect should be called");
    });
    runner.run("DISCONNECT from READY is WRONG", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("DISCONNECT");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("repeated DISCONNECT while DISCONNECTING is OK no-op", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("DISCONNECT");
        h.clear();
        h.session.handleControlLine("DISCONNECT");
        expectLines(h, {"OK\r"});
        expect(h.modem.disconnect_calls == 1, "disconnect should not be called twice");
    });
    runner.run("DISCONNECT from CONNECTING cancels the call, not ABORT", [] {
        Harness h;
        enterConnecting(h);
        h.session.handleControlLine("DISCONNECT");
        expectLines(h, {"OK\r", "DISCONNECTED\r"});
        expectState(h.session.getState(), State::READY, "state should be READY");
        expect(h.modem.cancel_calls == 1, "the call should be cancelled");
        expect(h.modem.abort_calls == 0, "a cancel is not an ABORT (INV-CALL-CANCEL-001)");
    });
    runner.run("ABORT from CONNECTING returns READY", [] {
        Harness h;
        enterConnecting(h);
        h.session.handleControlLine("ABORT");
        expectLines(h, {"OK\r", "DISCONNECTED\r"});  // BUG-TNC-ABORT-NO-DISCONNECTED
        expectState(h.session.getState(), State::READY, "state should be READY");
        expect(h.modem.abort_calls == 1, "abort should be called");
    });
    runner.run("ABORT from CONNECTED returns READY", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("ABORT");
        expectLines(h, {"OK\r", "DISCONNECTED\r"});  // BUG-TNC-ABORT-NO-DISCONNECTED
        expectState(h.session.getState(), State::READY, "state should be READY");
        expect(h.modem.abort_calls == 1, "abort should be called");
    });
    runner.run("ABORT from READY is WRONG", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("ABORT");
        expectLines(h, {"WRONG\r"});
    });

    runner.group("Modem Events");
    runner.run("connected event from CONNECTING emits CONNECTED", [] {
        Harness h;
        enterConnecting(h);
        h.session.onModemConnected("VK2XYZ", "VK2ABC", 2300);
        expectLines(h, {"CONNECTED VK2XYZ VK2ABC 2300\r"});
        expectState(h.session.getState(), State::CONNECTED, "state should be CONNECTED");
    });
    runner.run("connected event from LISTENING emits PENDING then CONNECTED", [] {
        Harness h;
        enterListening(h);
        h.session.onModemConnected("VK2A", "VK2B", 2300);
        expectLines(h, {"PENDING\r", "CONNECTED VK2A VK2B 2300\r"});
        expectState(h.session.getState(), State::CONNECTED, "state should be CONNECTED");
    });
    runner.run("incoming call while LISTENING emits PENDING", [] {
        Harness h;
        enterListening(h);
        h.session.onModemIncomingCall("VK2ABC");
        expectLines(h, {"PENDING\r"});
    });
    runner.run("pending incoming disconnect emits CANCELPENDING", [] {
        Harness h;
        enterListening(h);
        h.session.onModemIncomingCall("VK2ABC");
        h.clear();
        h.session.onModemDisconnected();
        expectLines(h, {"CANCELPENDING\r"});
        expectState(h.session.getState(), State::LISTENING, "state should remain LISTENING");
    });
    runner.run("incoming call then connected does not duplicate PENDING", [] {
        Harness h;
        enterListening(h);
        h.session.onModemIncomingCall("VK2ABC");
        h.session.onModemConnected("VK2ABC", "VK2XYZ", 500);
        expectLines(h, {"PENDING\r", "CONNECTED VK2ABC VK2XYZ 500\r"});
    });
    runner.run("disconnect event from CONNECTED emits DISCONNECTED", [] {
        Harness h;
        enterConnected(h);
        h.session.onModemDisconnected();
        expectLines(h, {"DISCONNECTED\r"});
        expectState(h.session.getState(), State::READY, "state should be READY");
    });
    runner.run("disconnect event from DISCONNECTING emits DISCONNECTED", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("DISCONNECT");
        h.clear();
        h.session.onModemDisconnected();
        expectLines(h, {"DISCONNECTED\r"});
        expectState(h.session.getState(), State::READY, "state should be READY");
    });
    runner.run("disconnect event from READY is ignored", [] {
        Harness h;
        enterReady(h);
        h.session.onModemDisconnected();
        expectNoLines(h);
    });
    runner.run("PTT ON event emits exact line", [] {
        Harness h;
        h.session.onModemPTT(true);
        expectLines(h, {"PTT ON\r"});
    });
    runner.run("PTT OFF event emits exact line", [] {
        Harness h;
        h.session.onModemPTT(false);
        expectLines(h, {"PTT OFF\r"});
    });
    runner.run("buffer level emits on first change", [] {
        Harness h;
        h.session.onModemBufferLevel(1024);
        expectLines(h, {"BUFFER 1024\r"});
    });
    runner.run("same buffer level is suppressed", [] {
        Harness h;
        h.session.onModemBufferLevel(1024);
        h.clear();
        h.session.onModemBufferLevel(1024);
        expectNoLines(h);
    });
    runner.run("changed buffer level is rate limited to one second", [] {
        Harness h;
        h.session.onModemBufferLevel(1024);
        h.clear();
        h.session.onModemBufferLevel(2048);
        expectNoLines(h);
        h.session.tick(999);
        expectNoLines(h);
        h.session.tick(1);
        expectLines(h, {"BUFFER 2048\r"});
    });
    runner.run("negative buffer level is clamped to zero", [] {
        Harness h;
        h.session.onModemBufferLevel(-4);
        expectLines(h, {"BUFFER 0\r"});
    });
    runner.run("onModemBufferLevel(0) reports staging bytes when present", [] {
        // When the modem engine drains to 0 but
        // local TCP staging (data_tx_buffer_) still holds bytes,
        // BUFFER 0 must NOT fire — Pat would believe transmission
        // completed and close the session before staged bytes go
        // out. The level reported must include staging.
        Harness h;
        enterConnected(h);
        h.modem.backlog_bytes = 0;       // engine has nothing
        std::vector<uint8_t> staging(50, 'A');
        h.session.handleDataBytes(staging);  // stages locally, not yet flushed
        h.clear();
        // Engine reports zero; staging holds 50. Level must be 50.
        // Staging was already reported as 50 when it arrived; the engine draining to 0 must not
        // lower the reported level to 0 while those bytes are still staged.
        h.session.onModemBufferLevel(0);
        expectNoLines(h);
        h.session.handleControlLine("BUFFER");
        expectLines(h, {"BUFFER 50\r"});
    });
    runner.run("BUFFER counts the host's bytes, not the unit's wire bytes", [] {
        // BUG-TNC-BUFFER-WIRE-BYTES: a 50-byte write went out as a 51-byte unit (raw marker)
        // and the host saw BUFFER 51.
        Harness h;
        enterConnected(h);
        h.session.handleDataBytes(std::vector<uint8_t>(50, 'A'));
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "the write should be flushed as one unit");
        const int wire = static_cast<int>(h.modem.send_binary_calls[0].size());
        h.clear();
        h.modem.backlog_bytes = wire;
        h.session.onModemBufferLevel(wire);
        h.session.handleControlLine("BUFFER");
        std::string got = h.lines.empty() ? "none" : h.lines.back();
        expect(!h.lines.empty() && h.lines.back() == "BUFFER 50\r",
               "got " + got + " (wire " + std::to_string(wire) + "): the whole unit outstanding must read as the host's 50 bytes");
        h.modem.backlog_bytes = 0;
        h.session.onModemBufferLevel(0);
        h.session.handleControlLine("BUFFER");
        expect(!h.lines.empty() && h.lines.back() == "BUFFER 0\r", "delivered must read 0");
    });
    runner.run("a staged bulk unit stays on disk until its transfer can start", [] {
        // BUG-TNC-STAGED-UNIT-DELETED-EARLY: the next flush deleted the previous unit's file while
        // the modem still held it queued behind the peer's DATA turn; it failed to start and the
        // 4096-byte half of a 5000-byte write was lost.
        Harness h;
        enterConnected(h);
        std::vector<uint8_t> body(5000);
        for (size_t i = 0; i < body.size(); ++i) body[i] = static_cast<uint8_t>(i * 131 + 7);
        h.session.handleDataBytes(body);
        h.session.tick(kBulkQuietFlushMs);
        h.session.handleDataBytes(body);
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_file_calls.size() == 2, "two bulk writes should stage two units");
        expect(std::filesystem::exists(h.modem.send_file_calls[0]),
               "the first unit must survive the second flush");
        h.session.onModemDisconnected();
        expect(!std::filesystem::exists(h.modem.send_file_calls[0]) &&
                   !std::filesystem::exists(h.modem.send_file_calls[1]),
               "the session's end removes every staged unit");
    });
    runner.run("a bulk unit whose staging write fails is kept and goes out later", [] {
        // BUG-TNC-STAGING-WRITE-LOSES-UNIT: a failed temp-file write still handed the modem the
        // (missing) file and cleared the staging: the unit was lost.
        const auto dir = std::filesystem::temp_directory_path() /
                         ("ultra_tnc_staging_test_" + std::to_string(std::random_device{}()));
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);  // absent: every write into it fails
        Harness h;
        h.session.setTxStagingDirForTesting(dir.string());
        enterConnected(h);
        std::vector<uint8_t> body(5000);
        for (size_t i = 0; i < body.size(); ++i) body[i] = static_cast<uint8_t>(i * 131 + 7);
        h.session.handleDataBytes(body);
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_file_calls.empty(), "a unit that could not be staged must not be handed over");
        expect(h.session.stagedDataBytes() == body.size(), "the unit must stay staged for retry");
        std::filesystem::create_directories(dir, ec);  // the write can succeed now
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_file_calls.size() == 1, "the kept unit must go out once it can be staged");
        expect(h.session.stagedDataBytes() == 0, "the unit is handed over");
        if (!h.modem.send_file_calls.empty()) {
            std::ifstream in(h.modem.send_file_calls[0], std::ios::binary);
            const std::vector<uint8_t> got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            expect(!got.empty(), "the staged unit must hold the bytes");
        }
        h.session.onModemDisconnected();
        std::filesystem::remove_all(dir, ec);
    });
    runner.run("BUFFER 0 transition bypasses rate limit", [] {
        // Pat's Flush() blocks on BUFFER 0. If we let the 1 s rate
        // limit hold the zero transition, Flush() stalls for up to
        // a second after the modem is genuinely idle.
        Harness h;
        h.session.onModemBufferLevel(1024);
        h.clear();
        // Backlog drains immediately on the same tick — must emit
        // BUFFER 0 right away even though only milliseconds have
        // elapsed since the previous emission.
        h.session.onModemBufferLevel(0);
        expectLines(h, {"BUFFER 0\r"});
    });
    runner.run("SNR event is ignored outside a session", [] {
        Harness h;
        h.session.onModemSNR(7.5f);
        expectNoLines(h);
    });
    // BUG-TNC-SN-NEVER-POSTED: SN waited for CHAT ON, which the mail client never sends.
    runner.run("SNR event emits while CONNECTED without CHAT ON", [] {
        Harness h;
        enterConnected(h);
        h.clear();
        h.session.onModemSNR(7.5f);
        expectLines(h, {"SN 7.5\r"});
    });
    runner.run("SNR event emits with CHAT ON while CONNECTED", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("CHAT ON");
        h.clear();
        h.session.onModemSNR(7.5f);
        expectLines(h, {"SN 7.5\r"});
    });
    runner.run("bitrate event emits VARA-style line", [] {
        Harness h;
        h.session.onModemBitrate(1200);
        expectLines(h, {"BITRATE (0) 1200 BPS\r"});
    });

    runner.group("Data Flow");
    runner.run("data input while CONNECTED calls modem sendBinary after quiet timer", [] {
        Harness h;
        enterConnected(h);
        h.session.handleDataBytes({1, 2, 3});
        expect(h.modem.send_binary_calls.empty(), "sendBinary should not fire immediately");
        h.session.tick(kBulkQuietFlushMs);  // past the 1.5 s bulk quiet flush
        // 0x00 prefix = raw payload (compression OFF by default).
        expect(h.modem.send_binary_calls ==
                   std::vector<std::vector<uint8_t>>{{0x00, 1, 2, 3}},
               "sendBinary bytes mismatch after flush");
    });
    runner.run("multiple TCP chunks coalesce into one sendBinary", [] {
        Harness h;
        enterConnected(h);
        // TCP delivers 50KB in many chunks; TNC must batch into one
        // sendBinary call so Connection::sendPayload doesn't strand
        // mid-transfer fragments.
        h.session.handleDataBytes({1, 2, 3});
        h.session.tick(50);
        h.session.handleDataBytes({4, 5, 6});
        h.session.tick(50);
        h.session.handleDataBytes({7, 8, 9});
        expect(h.modem.send_binary_calls.empty(), "should batch, not fire per chunk");
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "expected exactly one batched sendBinary");
        expect(h.modem.send_binary_calls.front() ==
                   std::vector<uint8_t>{0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9},
               "batched bytes mismatch");
    });
    runner.run("data input while READY is discarded", [] {
        Harness h;
        enterReady(h);
        h.session.handleDataBytes({1, 2, 3});
        expect(h.modem.send_binary_calls.empty(), "sendBinary should not be called");
    });
    runner.run("empty data input while CONNECTED is ignored", [] {
        Harness h;
        enterConnected(h);
        h.session.handleDataBytes({});
        expect(h.modem.send_binary_calls.empty(), "empty send should not call modem");
    });
    runner.run("modem data while CONNECTED goes to data_out", [] {
        Harness h;
        enterConnected(h);
        // 0x00 prefix = raw payload — receiver strips marker, forwards rest.
        h.session.onModemDataReceived({0x00, 9, 8, 7});
        expect(h.data_out == std::vector<std::vector<uint8_t>>{{9, 8, 7}}, "data_out mismatch");
    });
    runner.run("modem data while READY is discarded", [] {
        Harness h;
        enterReady(h);
        h.session.onModemDataReceived({0x00, 9, 8, 7});
        expect(h.data_out.empty(), "data_out should not be called");
    });
    runner.run("empty modem data while CONNECTED is ignored", [] {
        Harness h;
        enterConnected(h);
        h.session.onModemDataReceived({});
        expect(h.data_out.empty(), "empty data_out should not be called");
    });
    runner.run("modem data with unknown marker passes through unchanged", [] {
        Harness h;
        enterConnected(h);
        // Pre-compression peers send raw bytes with no marker. Pass them
        // through so old/new combinations stay roughly compatible.
        h.session.onModemDataReceived({0x42, 9, 8, 7});
        expect(h.data_out == std::vector<std::vector<uint8_t>>{{0x42, 9, 8, 7}},
               "unknown-marker passthrough mismatch");
    });

    runner.group("Compression");
    runner.run("COMPRESSION OFF sends raw with 0x00 marker", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("COMPRESSION OFF");
        h.clear();
        // Highly compressible payload (long run of repeated bytes)
        std::vector<uint8_t> payload(256, 'A');
        h.session.handleDataBytes(payload);
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "expected one sendBinary");
        expect(h.modem.send_binary_calls.front().front() == 0x00,
               "expected raw marker when compression disabled");
        expect(h.modem.send_binary_calls.front().size() == payload.size() + 1,
               "raw payload should be uncompressed plus marker");
    });
    runner.run("COMPRESSION ON shrinks compressible payload", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("COMPRESSION TEXT");
        h.clear();
        std::vector<uint8_t> payload(1024, 'A');  // 1KB of repeated 'A'
        h.session.handleDataBytes(payload);
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "expected one sendBinary");
        const auto& wire = h.modem.send_binary_calls.front();
        expect(wire.front() == 0x01, "expected deflate marker");
        expect(wire.size() < payload.size() / 4,
               "deflated 1KB of repeated bytes should shrink to <256 bytes");
    });
    runner.run("COMPRESSION ON keeps small payloads raw", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("COMPRESSION TEXT");
        h.clear();
        // Below MIN_COMPRESS_SIZE — marker stays 0x00.
        h.session.handleDataBytes({1, 2, 3, 4, 5});
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "expected one sendBinary");
        expect(h.modem.send_binary_calls.front().front() == 0x00,
               "small payloads should stay raw");
    });
    runner.run("COMPRESSION ON falls back to raw if compress doesn't help", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("COMPRESSION TEXT");
        h.clear();
        // Pseudo-random bytes — deflate adds overhead, can't shrink.
        std::vector<uint8_t> payload;
        payload.reserve(256);
        for (int i = 0; i < 256; ++i) {
            payload.push_back(static_cast<uint8_t>((i * 31 + 7) & 0xFF));
        }
        h.session.handleDataBytes(payload);
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 1, "expected one sendBinary");
        // Uncompressible input should ship raw, not as inflated deflate.
        expect(h.modem.send_binary_calls.front().front() == 0x00,
               "uncompressible input should fall back to raw marker");
    });
    runner.run("RX corrupt deflate payload is silently dropped", [] {
        // 0x01 marker says "deflate-compressed payload follows" but
        // garbage bytes follow. The RX path must drop instead of
        // forwarding garbage to the data port.
        Harness h;
        enterConnected(h);
        std::vector<uint8_t> wire = {0x01, 0xFF, 0xFE, 0xFD, 0xFC, 0xFB};
        h.session.onModemDataReceived(wire);
        expect(h.data_out.empty(),
               "corrupt deflate must NOT forward to data port");
    });
    runner.run("encodePayloadForWire: raw marker when compression disabled", [] {
        std::vector<uint8_t> payload(512, 'Z');
        auto wire = TNCSession::encodePayloadForWire(payload, /*compression*/ false);
        expect(wire.size() == payload.size() + 1, "wire is payload + 1-byte marker");
        expect(wire.front() == 0x00, "raw marker when compression disabled");
        expect(std::equal(payload.begin(), payload.end(), wire.begin() + 1),
               "payload bytes must be preserved verbatim");
    });
    runner.run("encodePayloadForWire: raw marker below MIN_COMPRESS_SIZE", [] {
        // 8 bytes < MIN_COMPRESS_SIZE (32) — even with compression on,
        // we must skip deflate and stay raw to avoid the marker overhead.
        std::vector<uint8_t> payload = {'h','e','l','l','o','!','!','!'};
        auto wire = TNCSession::encodePayloadForWire(payload, /*compression*/ true);
        expect(wire.front() == 0x00, "small payload stays raw");
        expect(wire.size() == payload.size() + 1, "no compression for small payload");
    });
    runner.run("encodePayloadForWire: deflate marker when compression saves bytes", [] {
        // 1024 'Z' bytes is highly compressible — deflate should
        // beat raw-plus-marker easily.
        std::vector<uint8_t> payload(1024, 'Z');
        auto wire = TNCSession::encodePayloadForWire(payload, /*compression*/ true);
        expect(wire.front() == 0x01, "compressible payload gets deflate marker");
        expect(wire.size() < payload.size() + 1,
               "deflate output must be smaller than raw+marker");
    });
    runner.run("encodePayloadForWire: falls back to raw when deflate would expand", [] {
        // Pseudo-random uncompressible payload above MIN_COMPRESS_SIZE.
        // Compression should be attempted but rejected, falling back
        // to raw so we never ship MORE bytes than the input.
        std::vector<uint8_t> payload;
        for (int i = 0; i < 256; ++i) {
            payload.push_back(static_cast<uint8_t>((i * 31 + 7) & 0xFF));
        }
        auto wire = TNCSession::encodePayloadForWire(payload, /*compression*/ true);
        expect(wire.front() == 0x00, "uncompressible payload falls back to raw");
        expect(wire.size() == payload.size() + 1,
               "raw fallback is payload + 1-byte marker");
    });
    runner.run("flushDataTxBuffer keeps staging on engine reject", [] {
        // ModemAdapter::sendBinary returns bool.
        // When the engine refuses (queue full, not CONNECTED, etc.)
        // staged TCP bytes must NOT be silently dropped — Pat trusts
        // BUFFER N to count them. The session keeps data_tx_buffer_
        // intact so the next quiet-period flush retries.
        Harness h;
        enterConnected(h);
        h.modem.send_binary_should_fail = true;
        std::vector<uint8_t> staged(64, 'X');
        h.session.handleDataBytes(staged);
        h.session.tick(kBulkQuietFlushMs);  // past the 1.5 s bulk quiet flush
        expect(h.modem.send_binary_calls.size() == 1,
               "flush attempt was made");
        // BUFFER snapshot should still report the staged bytes.
        h.clear();
        h.session.handleControlLine("BUFFER");
        expectLines(h, {"BUFFER 64\r"});
        // Now allow success on retry.
        h.modem.send_binary_should_fail = false;
        h.session.tick(kBulkQuietFlushMs);
        expect(h.modem.send_binary_calls.size() == 2,
               "retry attempt should fire after next quiet period");
        h.clear();
        h.session.handleControlLine("BUFFER");
        expectLines(h, {"BUFFER 0\r"});
    });
    runner.run("encodePayloadForWire: empty payload produces single marker byte", [] {
        std::vector<uint8_t> payload;
        auto wire = TNCSession::encodePayloadForWire(payload, /*compression*/ true);
        expect(wire.size() == 1, "empty payload encodes as just the marker");
        expect(wire.front() == 0x00, "empty payload uses raw marker");
    });
    runner.run("RX deflate marker is decompressed", [] {
        Harness h;
        enterConnected(h);
        // Encode a known plaintext via the same path the peer would use.
        const std::vector<uint8_t> plaintext(512, 'Z');
        auto compressed = ultra::protocol::Compression::compress(plaintext);
        expect(static_cast<bool>(compressed), "compression helper should succeed");
        std::vector<uint8_t> wire;
        wire.push_back(0x01);
        wire.insert(wire.end(), compressed->begin(), compressed->end());
        h.session.onModemDataReceived(wire);
        expect(h.data_out.size() == 1, "expected one data_out call");
        expect(h.data_out.front() == plaintext, "decompressed bytes mismatch");
    });


    runner.group("Tick");
    runner.run("30 seconds does not emit IAMALIVE", [] {
        Harness h;
        h.session.tick(30000);
        expectNoLines(h);
    });
    runner.run("60 seconds emits IAMALIVE", [] {
        Harness h;
        h.session.tick(60000);
        expectLines(h, {"IAMALIVE\r"});
    });
    runner.run("two 30 second ticks emit once", [] {
        Harness h;
        h.session.tick(30000);
        h.session.tick(30000);
        expectLines(h, {"IAMALIVE\r"});
    });
    runner.run("120 seconds emits two keepalives", [] {
        Harness h;
        h.session.tick(120000);
        expectLines(h, {"IAMALIVE\r", "IAMALIVE\r"});
    });

    runner.group("Bandwidth");
    runner.run("BW2300 is accepted", [] {
        Harness h;
        h.session.handleControlLine("BW2300");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_bandwidth_calls == std::vector<int>{2300}, "BW2300 not sent");
    });
    runner.run("BW500 is accepted", [] {
        Harness h;
        h.session.handleControlLine("BW500");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_bandwidth_calls == std::vector<int>{500}, "BW500 not sent");
    });
    runner.run("BW2750 is accepted", [] {
        Harness h;
        h.session.handleControlLine("BW2750");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_bandwidth_calls == std::vector<int>{2750}, "BW2750 not sent");
    });
    runner.run("BW1234 is WRONG", [] {
        Harness h;
        h.session.handleControlLine("BW1234");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("BW with args is WRONG", [] {
        Harness h;
        h.session.handleControlLine("BW2300 EXTRA");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("lowercase bandwidth command parses", [] {
        Harness h;
        h.session.handleControlLine("bw2300");
        expectLines(h, {"OK\r"});
    });
    runner.run("bandwidth while CONNECTED is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("BW500");
        expectLines(h, {"WRONG\r"});
    });

    runner.group("Queries And No-Ops");
    runner.run("VERSION emits project version string", [] {
        Harness h;
        h.session.handleControlLine("VERSION");
        expectLines(h, {versionLine()});
    });
    runner.run("BUFFER command emits snapshot", [] {
        Harness h;
        h.modem.backlog_bytes = 321;
        h.session.handleControlLine("BUFFER");
        expectLines(h, {"BUFFER 321\r"});
    });
    runner.run("BUFFER includes data_tx_buffer staging bytes", [] {
        // Pat's Flush() blocks on BUFFER 0. If our 200 ms staging
        // buffer (data_tx_buffer_) is invisible to BUFFER reports,
        // Pat can see "all done" while bytes are still in staging.
        // Regression guard for commit 6679641.
        Harness h;
        enterConnected(h);
        h.modem.backlog_bytes = 100;
        // Push bytes into the session's TX staging buffer (handleDataBytes
        // accumulates without flushing until tick).
        h.session.handleDataBytes({1, 2, 3, 4, 5, 6, 7, 8, 9, 10});
        h.clear();
        h.session.handleControlLine("BUFFER");
        expectLines(h, {"BUFFER 110\r"});  // 100 engine + 10 staging
    });
    runner.run("SN command emits snapshot with one decimal", [] {
        Harness h;
        h.modem.snr_db = 8;
        h.session.handleControlLine("SN");
        expectLines(h, {"SN 8.0\r"});
    });
    runner.run("BITRATE command emits snapshot", [] {
        Harness h;
        h.modem.bitrate_bps = 1800;
        h.session.handleControlLine("BITRATE");
        expectLines(h, {"BITRATE (0) 1800 BPS\r"});
    });
    runner.run("STATS command emits ARQ + PHY snapshot", [] {
        Harness h;
        h.modem.stats.frames_sent = 42;
        h.modem.stats.frames_received = 38;
        h.modem.stats.retransmissions = 5;
        h.modem.stats.timeouts = 2;
        h.modem.stats.failed = 0;
        h.modem.stats.out_of_order = 1;
        h.modem.stats.code_rate = "R1_2";
        h.modem.stats.modulation = "DQPSK";
        h.modem.stats.waveform = "OFDM_CHIRP";
        h.modem.stats.snr_db = 15;
        h.modem.stats.snr_source = "ofdm_broadband";
        h.modem.stats.bitrate_bps = 2300;
        h.modem.stats.tx_backlog_bytes = 128;
        enterConnected(h);  // rate/mod/mode/bps describe a session; idle STATS reports none
        h.clear();
        h.session.handleControlLine("STATS");
        expectLines(h, {"STATS frames_sent=42 frames_recv=38 retx=5 timeouts=2 "
                        "failed=0 out_of_order=1 rate=R1_2 mod=DQPSK "
                        "mode=OFDM_CHIRP snr=15 snr_source=ofdm_broadband "
                        "bps=2300 backlog=128\r"});
    });
    runner.run("STATS with arguments is WRONG", [] {
        Harness h;
        h.session.handleControlLine("STATS extra");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("STATS outside a session reports no link and no SNR", [] {
        Harness h;
        h.session.handleControlLine("STATS");
        expectLines(h, {"STATS frames_sent=0 frames_recv=0 retx=0 timeouts=0 "
                        "failed=0 out_of_order=0 rate=none mod=none mode=none snr=none "
                        "snr_source=none bps=0 backlog=0\r"});
    });
    runner.run("STATS in a session with unknown fields reports placeholders", [] {
        Harness h;
        enterConnected(h);
        h.clear();
        h.session.handleControlLine("STATS");
        expectLines(h, {"STATS frames_sent=0 frames_recv=0 retx=0 timeouts=0 "
                        "failed=0 out_of_order=0 rate=? mod=? mode=? snr=none "
                        "snr_source=none bps=0 backlog=0\r"});
    });
    runner.run("COMPRESSION TEXT is OK", [] {
        Harness h;
        h.session.handleControlLine("COMPRESSION TEXT");
        expectLines(h, {"OK\r"});
    });
    runner.run("COMPRESSION invalid mode is WRONG", [] {
        Harness h;
        h.session.handleControlLine("COMPRESSION BAD");
        expectLines(h, {"WRONG\r"});
    });
    // Accepted commands with no effect here still answer OK (mail clients send them at startup)
    // and each says so in one warning line; live commands and refused ones warn nothing.
    runner.run("every inert command is OK and warns once, naming itself", [] {
        const std::vector<std::pair<std::string, std::string>> inert = {
            {"CHAT ON", "CHAT ON"},           {"CHAT OFF", "CHAT OFF"},
            {"CWID ON", "CWID ON"},           {"CWID OFF", "CWID OFF"},
            {"PUBLIC ON", "PUBLIC ON"},       {"PUBLIC OFF", "PUBLIC OFF"},
            {"P2P", "P2P"},                   {"P2P SESSION", "P2P"},
            {"WINLINK", "WINLINK"},           {"WINLINK SESSION", "WINLINK"},
            {"IGNOREKISSDCD", "IGNOREKISSDCD"}, {"IGNOREKISSDCD X Y", "IGNOREKISSDCD"},
            {"RETRIES 10", "RETRIES"},        {"CALLINT 0", "CALLINT"},
        };
        for (const auto& [command, name] : inert) {
            Harness h;
            h.session.handleControlLine(command);
            expectLines(h, {"OK\r"});
            expect(h.warnings.size() == 1, command + ": one warning");
            expect(h.warnings[0].rfind(name + " accepted, no effect: ", 0) == 0,
                   command + ": warning names the command: " + h.warnings[0]);
        }
    });
    runner.run("refused inert commands warn nothing", [] {
        for (const char* command : {"CHAT MAYBE", "CWID MAYBE", "PUBLIC", "P2P OTHER",
                                    "WINLINK OTHER", "RETRIES nope", "CALLINT -1"}) {
            Harness h;
            h.session.handleControlLine(command);
            expectLines(h, {"WRONG\r"});
            expect(h.warnings.empty(), std::string(command) + ": no warning");
        }
    });
    runner.run("live commands warn nothing", [] {
        Harness h;
        for (const char* command : {"VERSION", "MYCALL N0CALL", "LISTEN ON", "LISTEN OFF",
                                    "COMPRESSION TEXT", "COMPRESSION OFF", "BW500", "BW2300",
                                    "BUFFER", "SN", "BITRATE", "STATS", "MONITOR OFF"}) {
            h.session.handleControlLine(command);
        }
        expect(h.warnings.empty(), "no warning from a live command");
    });
    runner.run("CHAT ON is OK", [] {
        Harness h;
        h.session.handleControlLine("CHAT ON");
        expectLines(h, {"OK\r"});
    });
    runner.run("CHAT OFF leaves SNR events on (CHAT is no SN gate)", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("CHAT ON");
        h.session.handleControlLine("CHAT OFF");
        h.clear();
        h.session.onModemSNR(9.5f);
        expectLines(h, {"SN 9.5\r"});
    });
    runner.run("P2P SESSION is OK", [] {
        Harness h;
        h.session.handleControlLine("P2P SESSION");
        expectLines(h, {"OK\r"});
    });
    runner.run("P2P without args is OK", [] {
        Harness h;
        h.session.handleControlLine("P2P");
        expectLines(h, {"OK\r"});
    });
    runner.run("WINLINK SESSION is OK", [] {
        Harness h;
        h.session.handleControlLine("WINLINK SESSION");
        expectLines(h, {"OK\r"});
    });
    runner.run("PUBLIC ON is OK", [] {
        Harness h;
        h.session.handleControlLine("PUBLIC ON");
        expectLines(h, {"OK\r"});
    });
    runner.run("IGNOREKISSDCD accepts any args", [] {
        Harness h;
        h.session.handleControlLine("IGNOREKISSDCD ANYTHING HERE");
        expectLines(h, {"OK\r"});
    });
    runner.run("RETRIES accepts non-negative integer", [] {
        Harness h;
        h.session.handleControlLine("RETRIES 10");
        expectLines(h, {"OK\r"});
    });
    runner.run("RETRIES rejects invalid integer", [] {
        Harness h;
        h.session.handleControlLine("RETRIES nope");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("CALLINT accepts zero", [] {
        Harness h;
        h.session.handleControlLine("CALLINT 0");
        expectLines(h, {"OK\r"});
    });
    runner.run("CWID ON is OK", [] {
        Harness h;
        h.session.handleControlLine("CWID ON");
        expectLines(h, {"OK\r"});
    });
    runner.run("CWID invalid mode is WRONG", [] {
        Harness h;
        h.session.handleControlLine("CWID MAYBE");
        expectLines(h, {"WRONG\r"});
    });

    // TNC extensions (SENDMSG / SENDFILE / modem notices).
    runner.run("SENDMSG outside a session is WRONG", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("SENDMSG hello");
        expectLines(h, {"WRONG\r"});
        expect(h.modem.send_message_calls.empty(), "no message may reach the modem");
    });
    runner.run("SENDMSG keeps the text and answers MSG QUEUED", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("SENDMSG hello there, 73");
        expectLines(h, {"MSG QUEUED 1\r"});
        expect(h.modem.send_message_calls.size() == 1 &&
                   h.modem.send_message_calls[0] == "hello there, 73",
               "the whole text reaches the modem");
    });
    runner.run("SENDMSG refused by the modem is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.modem.send_binary_should_fail = true;
        h.session.handleControlLine("SENDMSG x");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("SENDFILE of a missing file is WRONG", [] {
        Harness h;
        enterConnected(h);
        h.session.handleControlLine("SENDFILE /nonexistent/nope.bin");
        expectLines(h, {"WRONG\r"});
        expect(h.modem.send_named_file_calls.empty(), "nothing may reach the modem");
    });
    runner.run("SENDFILE answers FILE QUEUED with size and name", [] {
        Harness h;
        enterConnected(h);
        const auto path = std::filesystem::temp_directory_path() / "tnc session test file.bin";
        {
            std::ofstream out(path, std::ios::binary);
            out << std::string(1234, 'x');
        }
        h.session.handleControlLine("SENDFILE \"" + path.string() + "\"");
        expectLines(h, {"FILE QUEUED 1234 tnc session test file.bin\r"});
        expect(h.modem.send_named_file_calls.size() == 1 &&
                   h.modem.send_named_file_calls[0] == path.string(),
               "the quoted path reaches the modem unquoted");
        std::error_code ec;
        std::filesystem::remove(path, ec);
    });
    runner.run("a modem notice is one command-port line", [] {
        Harness h;
        enterConnected(h);
        h.session.onModemNotice("MSG DELIVERED 1");
        expectLines(h, {"MSG DELIVERED 1\r"});
    });

    runner.group("LISTEN ASK (manual accept)");
    runner.run("LISTEN ASK from READY enters LISTENING with manual accept", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("LISTEN ASK");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::LISTENING, "state should be LISTENING");
        expect(h.modem.set_listen_ask_calls == 1, "the modem must be told to ask");
        expect(h.modem.set_listen_calls.empty(), "LISTEN ASK must not turn auto-accept on");
    });
    runner.run("LISTEN ASK on a modem without manual accept is WRONG", [] {
        Harness h;
        enterReady(h);
        h.modem.listen_ask_supported = false;
        h.session.handleControlLine("LISTEN ASK");
        expectLines(h, {"WRONG\r"});
        expectState(h.session.getState(), State::READY, "state should stay READY");
    });
    runner.run("a parked call is offered as INCOMING, once", [] {
        Harness h;
        enterListeningAsk(h);
        h.session.onModemIncomingCall("VK2ABC");
        expectLines(h, {"INCOMING VK2ABC\r"});
        h.clear();
        h.session.onModemIncomingCall("VK2DEF");  // the modem parks one call at a time
        expectNoLines(h);
    });
    runner.run("a hash-only call is offered by its hash", [] {
        Harness h;
        enterListeningAsk(h);
        h.session.onModemIncomingCall("0x1A2B3C");
        expectLines(h, {"INCOMING 0x1A2B3C\r"});
    });
    runner.run("ACCEPT answers the offer: OK, PENDING, then CONNECTED", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("ACCEPT");
        expectLines(h, {"OK\r", "PENDING\r"});
        expect(h.modem.accept_calls == 1, "the modem must accept the call");
        h.clear();
        h.session.onModemConnected("VK2ABC", "VK2XYZ", 2300);
        h.session.onModemIncomingCall("");  // the modem's withdrawal after it answered
        expectLines(h, {"CONNECTED VK2ABC VK2XYZ 2300\r"});
        expectState(h.session.getState(), State::CONNECTED, "state should be CONNECTED");
    });
    runner.run("REJECT refuses the offer", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("REJECT");
        expectLines(h, {"OK\r"});
        expect(h.modem.reject_calls == 1, "the modem must reject the call");
        h.clear();
        h.session.onModemIncomingCall("");
        expectNoLines(h);
        expectState(h.session.getState(), State::LISTENING, "state should stay LISTENING");
    });
    runner.run("ACCEPT and REJECT with nothing offered are WRONG", [] {
        Harness h;
        enterListeningAsk(h);
        h.session.handleControlLine("ACCEPT");
        h.session.handleControlLine("REJECT");
        expectLines(h, {"WRONG\r", "WRONG\r"});
        expect(h.modem.accept_calls == 0 && h.modem.reject_calls == 0,
               "nothing offered: the modem must not be asked");
        Harness ready;
        enterReady(ready);
        ready.session.handleControlLine("ACCEPT");
        expectLines(ready, {"WRONG\r"});
    });
    runner.run("ACCEPT with an argument is WRONG", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("ACCEPT VK2ABC");
        expectLines(h, {"WRONG\r"});
        expect(h.modem.accept_calls == 0, "a malformed ACCEPT must not accept");
    });
    runner.run("a withdrawn offer posts CANCELINCOMING", [] {
        Harness h;
        enterOffered(h);
        h.session.onModemIncomingCall("");  // the caller stopped calling
        expectLines(h, {"CANCELINCOMING VK2ABC\r"});
        h.clear();
        h.session.handleControlLine("ACCEPT");
        expectLines(h, {"WRONG\r"});
    });
    runner.run("an ACCEPT the modem cannot honour is WRONG; CANCELINCOMING follows", [] {
        Harness h;
        enterOffered(h);
        h.modem.accept_result = false;  // withdrawn a moment before the host's ACCEPT
        h.session.handleControlLine("ACCEPT");
        h.session.onModemIncomingCall("");
        expectLines(h, {"WRONG\r", "CANCELINCOMING VK2ABC\r"});
    });
    runner.run("an accepted call whose caller gives up posts CANCELPENDING", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("ACCEPT");
        h.clear();
        h.session.onModemIncomingCall("");
        expectLines(h, {"CANCELPENDING\r"});
        expectState(h.session.getState(), State::LISTENING, "state should stay LISTENING");
    });
    runner.run("LISTEN ON ends LISTEN ASK and voids the offer", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("LISTEN ON");
        expectLines(h, {"OK\r", "CANCELINCOMING VK2ABC\r"});
        expect(h.modem.set_listen_calls == std::vector<bool>{true},
               "LISTEN ON after ASK must turn auto-accept back on");
        h.clear();
        h.session.onModemIncomingCall("VK2DEF");
        expectLines(h, {"PENDING\r"});  // LISTEN ON's own behaviour
    });
    runner.run("LISTEN OFF ends LISTEN ASK and voids the offer", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("LISTEN OFF");
        expectLines(h, {"OK\r", "CANCELINCOMING VK2ABC\r"});
        expect(h.modem.set_listen_calls == std::vector<bool>{false}, "listen false not sent");
        expectState(h.session.getState(), State::READY, "state should be READY");
    });
    runner.run("CONNECT while a call is offered voids the offer", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2DEF");
        expectLines(h, {"OK\r", "CANCELINCOMING VK2ABC\r"});
        expectState(h.session.getState(), State::CONNECTING, "state should be CONNECTING");
    });
    runner.run("LISTEN ASK resumes after a session", [] {
        Harness h;
        enterListeningAsk(h);
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        h.session.onModemConnected("VK2XYZ", "VK2ABC", 2300);
        h.session.onModemDisconnected();
        expectState(h.session.getState(), State::LISTENING, "listening must resume");
        expect(h.modem.set_listen_ask_calls == 2, "the modem must ask again after the session");
        h.clear();
        h.session.onModemIncomingCall("VK2DEF");
        expectLines(h, {"INCOMING VK2DEF\r"});
    });


    runner.group("MONITOR (listen to every station, answer none)");
    runner.run("MONITOR ON from READY: OK, the modem monitors, no listening", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("MONITOR ON");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_monitor_calls == std::vector<bool>{true}, "the modem must monitor");
        expect(h.session.monitoring(), "the session must be monitoring");
        expectState(h.session.getState(), State::READY, "a monitor is READY, not LISTENING");
    });
    runner.run("MONITOR ON needs no MYCALL (a monitor has no callsign)", [] {
        Harness h;
        h.session.handleControlLine("MONITOR ON");
        expectLines(h, {"OK\r"});
        expect(h.session.monitoring(), "MONITOR ON from IDLE");
    });
    runner.run("MONITOR ON is WRONG while connected, calling or disconnecting", [] {
        Harness connected;
        enterConnected(connected);
        connected.session.handleControlLine("MONITOR ON");
        expectLines(connected, {"WRONG\r"});
        expect(connected.modem.set_monitor_calls.empty(), "no monitor while connected");
        Harness calling;
        enterConnecting(calling);
        calling.session.handleControlLine("MONITOR ON");
        expectLines(calling, {"WRONG\r"});
        expect(calling.modem.set_monitor_calls.empty(), "no monitor while calling");
        Harness closing;
        enterConnected(closing);
        closing.session.handleControlLine("DISCONNECT");
        closing.clear();
        closing.session.handleControlLine("MONITOR ON");
        expectLines(closing, {"WRONG\r"});
    });
    runner.run("while monitoring, LISTEN ON/ASK/CQ and CONNECT are WRONG; LISTEN OFF is OK", [] {
        Harness h;
        enterReady(h);
        h.session.handleControlLine("MONITOR ON");
        h.clear();
        h.session.handleControlLine("LISTEN ON");
        h.session.handleControlLine("LISTEN ASK");
        h.session.handleControlLine("LISTEN CQ");
        h.session.handleControlLine("CONNECT VK2XYZ VK2ABC");
        expectLines(h, {"WRONG\r", "WRONG\r", "WRONG\r", "WRONG\r"});
        expect(h.modem.start_connect_calls.empty(), "a monitor places no call");
        expect(h.modem.set_listen_ask_calls == 0, "a monitor does not listen");
        for (bool on : h.modem.set_listen_calls) expect(!on, "a monitor does not listen");
        h.clear();
        h.session.handleControlLine("LISTEN OFF");
        expectLines(h, {"OK\r"});
        expectState(h.session.getState(), State::READY, "still READY");
    });
    runner.run("MONITOR OFF restores the standing LISTEN ON / ASK", [] {
        Harness on;
        enterListening(on);
        on.session.handleControlLine("MONITOR ON");
        expectState(on.session.getState(), State::READY, "monitoring suspends listening");
        on.modem.set_listen_calls.clear();
        on.clear();
        on.session.handleControlLine("MONITOR OFF");
        expectLines(on, {"OK\r"});
        expect(on.modem.set_monitor_calls == std::vector<bool>{true, false}, "monitor off");
        expect(on.modem.set_listen_calls == std::vector<bool>{true}, "LISTEN ON again");
        expectState(on.session.getState(), State::LISTENING, "listening again");
        expect(!on.session.monitoring(), "no longer monitoring");

        Harness ask;
        enterListeningAsk(ask);
        ask.session.handleControlLine("MONITOR ON");
        ask.session.handleControlLine("MONITOR OFF");
        expect(ask.modem.set_listen_ask_calls == 2, "LISTEN ASK again after MONITOR OFF");
        expectState(ask.session.getState(), State::LISTENING, "listening again");

        Harness off;
        enterReady(off);
        off.session.handleControlLine("MONITOR ON");
        off.session.handleControlLine("MONITOR OFF");
        expect(off.modem.set_listen_calls.empty(), "no LISTEN was standing: none restored");
        expectState(off.session.getState(), State::READY, "READY");
    });
    runner.run("MONITOR SAVE <dir>: the rest of the line, case and spaces kept; OFF clears it", [] {
        Harness h;
        h.session.handleControlLine("MONITOR SAVE /tmp/My Intercepts");
        h.session.handleControlLine("monitor save \"C:\\Radio Files\\heard\"");
        h.session.handleControlLine("MONITOR SAVE off");
        expectLines(h, {"OK\r", "OK\r", "OK\r"});
        expect(h.modem.monitor_save_calls ==
                   std::vector<std::string>{"/tmp/My Intercepts", "C:\\Radio Files\\heard", ""},
               "directory as typed (quotes removed), then OFF");
        expect(!h.session.monitoring(), "MONITOR SAVE does not turn the monitor on");
        h.clear();
        h.session.handleControlLine("MONITOR SAVE");
        h.session.handleControlLine("MONITOR SAVE   ");
        expectLines(h, {"WRONG\r", "WRONG\r"});
        h.modem.monitor_supported = false;
        h.clear();
        h.session.handleControlLine("MONITOR SAVE /tmp/x");
        h.session.handleControlLine("MONITOR SAVE OFF");
        expectLines(h, {"WRONG\r", "OK\r"});
    });
    runner.run("MONITOR SAVE is accepted while connected (it only names a directory)", [] {
        Harness h;
        enterConnected(h);
        h.clear();
        h.session.handleControlLine("MONITOR SAVE /tmp/x");
        expectLines(h, {"OK\r"});
        expect(h.modem.set_monitor_calls.empty(), "the monitor is not started");
    });
    runner.run("MONITOR ON voids an offered call", [] {
        Harness h;
        enterOffered(h);
        h.session.handleControlLine("MONITOR ON");
        expectLines(h, {"OK\r", "CANCELINCOMING VK2ABC\r"});
        h.clear();
        h.session.handleControlLine("ACCEPT");
        expectLines(h, {"WRONG\r"});
        expect(h.modem.accept_calls == 0, "nothing to accept");
    });
    runner.run("MYCALL while monitoring keeps the station READY", [] {
        Harness h;
        enterListening(h);
        h.session.handleControlLine("MONITOR ON");
        h.session.handleControlLine("MYCALL VK2DEF");
        expectState(h.session.getState(), State::READY, "a monitor takes no calls");
    });
    runner.run("MONITOR lines reach the host only while it has MONITOR ON", [] {
        Harness h;
        h.session.onModemMonitor("MONITOR START 19:33:51Z VK2XYZ VK2ABC");
        expectNoLines(h);
        h.session.handleControlLine("MONITOR ON");
        h.clear();
        h.session.onModemMonitor("MONITOR START 19:33:52Z VK2XYZ VK2ABC");
        expectLines(h, {"MONITOR START 19:33:52Z VK2XYZ VK2ABC\r"});
        h.clear();
        h.session.handleControlLine("MONITOR OFF");
        h.clear();
        h.session.onModemMonitor("MONITOR END 19:33:53Z VK2XYZ VK2ABC copied=3 missed=0 dur=1 late");
        expectNoLines(h);
    });
    runner.run("MONITOR refused by the modem, or with a bad argument, is WRONG", [] {
        Harness h;
        enterReady(h);
        h.modem.monitor_supported = false;
        h.session.handleControlLine("MONITOR ON");
        expectLines(h, {"WRONG\r"});
        expect(!h.session.monitoring(), "not monitoring");
        h.clear();
        h.session.handleControlLine("MONITOR");
        h.session.handleControlLine("MONITOR MAYBE");
        h.session.handleControlLine("MONITOR ON OFF");
        expectLines(h, {"WRONG\r", "WRONG\r", "WRONG\r"});
        h.clear();
        h.session.handleControlLine("monitor off");
        expectLines(h, {"OK\r"});
    });

    runner.group("MONITOR lines (tnc_monitor.hpp)");
    runner.run("each event kind formats to its documented line", [] {
        using ultra::gui::MonitorEvent;
        using ultra::tnc::formatMonitorLine;
        auto line = [](const std::string& got, const std::string& want) {
            expect(got == want, "got '" + got + "' want '" + want + "'");
        };
        // Every line carries the UTC its audio was heard, HH:MM:SSZ (monitor_utc.hpp).
        const int64_t kUtcBase = 1765136030000;  // 2025-12-07 19:33:50.000Z
        MonitorEvent start;
        start.kind = MonitorEvent::Kind::SessionStart;
        start.utc_ms = kUtcBase + 5000;
        start.from = "VK2XYZ";
        start.to = "VK2ABC";
        line(formatMonitorLine(start), "MONITOR START 19:33:55Z VK2XYZ VK2ABC");
        // A session joined mid-QSO (INV-MONITOR-SEED-001): none of its handshake was heard.
        start.joined = true;
        line(formatMonitorLine(start), "MONITOR START 19:33:55Z VK2XYZ VK2ABC JOINED");

        // A direction followed by its CRC seed alone, under placeholder addresses, identified.
        MonitorEvent ident;
        ident.kind = MonitorEvent::Kind::Identified;
        ident.utc_ms = kUtcBase + 6000;
        ident.alias_from = "?1";
        ident.alias_from_hash = 0x5A5A5A;
        ident.alias_to = "?2";
        ident.alias_to_hash = 0x3C3C3C;
        ident.from = "#ABCDEF";
        ident.from_hash = 0xABCDEF;
        ident.to = "VK2ABC";
        line(formatMonitorLine(ident), "MONITOR IDENT 19:33:56Z ?1 ?2 0xABCDEF VK2ABC");
        // Only "?" and digits is the monitor's placeholder; anything else is escaped like a callsign.
        ident.alias_from = "?1 X";
        ident.alias_to = "?";
        line(formatMonitorLine(ident), "MONITOR IDENT 19:33:56Z \\x3F1\\x20X \\x3F 0xABCDEF VK2ABC");
        // A callsign remembered from an earlier run (callbook, INV-CALLBOOK-001; MonitorStation
        // writes "~CALL"): 0x, the hash heard, then ~ and the callsign - never the bare callsign
        // of one named on the air.
        ident.alias_from = "?1";
        ident.alias_to = "?2";
        ident.from = "~VK2XYZ";
        line(formatMonitorLine(ident), "MONITOR IDENT 19:33:56Z ?1 ?2 0xABCDEF~VK2XYZ VK2ABC");
        ident.from = "~VK2 \x1B[2J";  // a remembered name is escaped like any callsign
        line(formatMonitorLine(ident),
             "MONITOR IDENT 19:33:56Z ?1 ?2 0xABCDEF~VK2\\x20\\x1B\\x5B2J VK2ABC");
        ident.from = "#ABCDEF";

        MonitorEvent end;
        end.kind = MonitorEvent::Kind::SessionEnd;
        end.utc_ms = kUtcBase + 7500;
        end.from = "#ABCDEF";  // never named: its hash
        end.from_hash = 0xABCDEF;
        end.to = "VK2ABC";
        end.text = "close\r\nheard";
        // One line: a CR / LF in the text is escaped (INV-OFFAIR-001), never a line break.
        line(formatMonitorLine(end), "MONITOR END 19:33:57Z 0xABCDEF VK2ABC copied=- missed=- dur=- close\\x0D\\x0Aheard");
        // The session's copy (MonitorCopyTally): frames decoded, DATA seqs proven sent and missed,
        // seconds (rounded).
        end.has_copy = true;
        end.copy_frames = 14;
        end.copy_missed = 2;
        end.session_ms = 22600;
        line(formatMonitorLine(end),
             "MONITOR END 19:33:57Z 0xABCDEF VK2ABC copied=14 missed=2 dur=23 close\\x0D\\x0Aheard");

        MonitorEvent frame;
        frame.kind = MonitorEvent::Kind::Frame;
        frame.utc_ms = kUtcBase + 2000;
        frame.from = "VK2XYZ";
        frame.to = "VK2ABC";
        frame.has_frame_type = true;
        frame.frame_type = ultra::protocol::v2::FrameType::DATA;
        frame.seq = 3;
        frame.frame_bytes = 120;
        frame.has_mode = true;
        frame.waveform = ultra::protocol::WaveformMode::OFDM_CHIRP;
        frame.modulation = ultra::Modulation::QPSK;
        frame.code_rate = ultra::CodeRate::R1_2;
        frame.snr_db = 12.0f;
        frame.cfo_hz = NAN;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC DATA seq=3 bytes=120 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");
        // DISCONNECT and its ACK carry the 0xFFFF sentinel: no sequence number. A DATA frame's
        // seq 65535 is one (the 16-bit sequence wraps).
        frame.seq = ultra::protocol::v2::DISCONNECT_SEQ;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC DATA seq=65535 bytes=120 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");
        frame.frame_type = ultra::protocol::v2::FrameType::DISCONNECT;
        frame.frame_bytes = 20;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC DISCONNECT seq=- bytes=20 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");
        // TURN_REQUEST / TURNOVER: their builders write seq 0 - no sequence number to show; an ACK's
        // is the frame it acknowledges (gui::monitorFrameSeqMeaningful).
        frame.frame_type = ultra::protocol::v2::FrameType::TURN_REQUEST;
        frame.seq = 0;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC TURN_REQUEST seq=- bytes=20 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");
        frame.frame_type = ultra::protocol::v2::FrameType::TURNOVER;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC TURNOVER seq=- bytes=20 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");
        frame.frame_type = ultra::protocol::v2::FrameType::ACK;
        frame.seq = 0;
        line(formatMonitorLine(frame),
             "MONITOR FRAME 19:33:52Z VK2XYZ VK2ABC ACK seq=0 bytes=20 mode=OFDM-CHIRP mod=QPSK "
             "rate=R1/2 snr=12.0 cfo=-");

        MonitorEvent msg;
        msg.kind = MonitorEvent::Kind::Message;
        msg.utc_ms = kUtcBase + 3000;
        msg.from = "VK2ABC";
        msg.to = "VK2XYZ";
        msg.text = "hello\r\nthere";
        line(formatMonitorLine(msg), "MONITOR MSG 19:33:53Z VK2ABC VK2XYZ hello  there");
        // Off the air: an ESC sequence or a bidi override in a message is escaped (INV-OFFAIR-001).
        msg.text = "a\x1B[2Jb\xE2\x80\xAE" "c";
        line(formatMonitorLine(msg), "MONITOR MSG 19:33:53Z VK2ABC VK2XYZ a\\x1B[2Jb\\u202Ec");
        msg.text = "hello\r\nthere";

        MonitorEvent data;
        data.kind = MonitorEvent::Kind::Binary;
        data.utc_ms = kUtcBase + 4000;
        data.from = "VK2XYZ";
        data.to = "VK2ABC";
        data.payload_bytes = 42;
        line(formatMonitorLine(data), "MONITOR DATA 19:33:54Z VK2XYZ VK2ABC 42");

        MonitorEvent file;
        file.kind = MonitorEvent::Kind::FileProgress;
        file.utc_ms = kUtcBase + 9000;
        file.from = "VK2XYZ";
        file.to = "VK2ABC";
        file.file_name = "photo test.jpg";
        file.file_size = 200;
        file.file_received = 100;
        file.file_wire_size = 200;
        file.file_holes = 2;
        line(formatMonitorLine(file),
             "MONITOR FILE 19:33:59Z VK2XYZ VK2ABC receiving heard=100/200 holes=2 size=200 photo test.jpg");
        file.file_compressed = true;
        file.file_wire_size = 0;  // compressed: its length on the air is known at its last chunk
        file.file_holes = 0;
        line(formatMonitorLine(file),
             "MONITOR FILE 19:33:59Z VK2XYZ VK2ABC receiving heard=100/? holes=0 size=200 photo test.jpg");
        file.file_received = 150;
        file.file_wire_size = 150;
        file.file_complete = true;
        file.file_state = MonitorEvent::FileState::Verified;
        line(formatMonitorLine(file),
             "MONITOR FILE 19:33:59Z VK2XYZ VK2ABC complete crc=ok size=200 photo test.jpg");
        file.file_state = MonitorEvent::FileState::Failed;
        file.file_error = "CRC32 mismatch";
        line(formatMonitorLine(file),
             "MONITOR FILE 19:33:59Z VK2XYZ VK2ABC complete crc=fail size=200 photo test.jpg");
        file.file_complete = false;
        file.file_state = MonitorEvent::FileState::Incomplete;
        file.file_received = 120;
        file.file_holes = 1;
        file.file_name = "evil\r\nMONITOR FILE x";  // one line, whatever the sender named it
        line(formatMonitorLine(file),
             "MONITOR FILE 19:33:59Z VK2XYZ VK2ABC incomplete heard=120/150 holes=1 size=200 evil\\x0D\\x0AMONITOR FILE x");
        ultra::gui::InterceptedSave saved;
        saved.ok = true;
        saved.path = "/tmp/heard/20251207_193359Z_VK2XYZ-VK2ABC_photo_test.jpg";
        line(ultra::tnc::formatMonitorSaveLine(file, saved),
             "MONITOR SAVED 19:33:59Z VK2XYZ VK2ABC /tmp/heard/20251207_193359Z_VK2XYZ-VK2ABC_photo_test.jpg");
        saved.ok = false;
        saved.error = "Permission denied";
        line(ultra::tnc::formatMonitorSaveLine(file, saved),
             "MONITOR SAVEFAIL 19:33:59Z VK2XYZ VK2ABC Permission denied "
             "(/tmp/heard/20251207_193359Z_VK2XYZ-VK2ABC_photo_test.jpg)");

        line(ultra::tnc::formatMonitorLostLine(kUtcBase + 61000, 3, 960),
             "MONITOR LOST 19:34:51Z events=3 samples=960");
    });

    std::cout << "\nTNCSession unit cases run: " << runner.tests_run << "\n";
    if (runner.tests_failed != 0) {
        std::cout << "TNCSession unit cases failed: " << runner.tests_failed << "\n";
        return 1;
    }

    std::cout << "All TNCSession unit cases passed\n";
    return 0;
}
