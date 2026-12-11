#include "gui/audio_engine.hpp"
#include "tnc/tnc_bridge.hpp"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using ultra::Bytes;
using ultra::CodeRate;
using ultra::Modulation;
using ultra::SNRSource;
using ultra::protocol::ConnectionState;
using ultra::protocol::WaveformMode;
using ultra::tnc::ProtocolEnginePort;
using ultra::tnc::State;
using ultra::tnc::TNCBridge;
using ultra::tnc::TNCBridgeEventSink;

namespace {

void expect(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

struct FakeProtocolEngine : ProtocolEnginePort {
    std::string local_call;
    std::string remote_call;
    bool auto_accept = true;     // the real engine's default
    bool answer_calls = true;   // the real engine's default
    bool connect_result = true;
    int set_local_calls = 0;
    int connect_calls = 0;
    int disconnect_calls = 0;
    int abort_calls = 0;
    int set_preferred_calls = 0;
    std::vector<Bytes> sent_binary;
    std::vector<std::string> sent_files;
    size_t backlog_bytes = 0;
    ConnectionState state = ConnectionState::DISCONNECTED;
    WaveformMode preferred_mode = WaveformMode::AUTO;
    WaveformMode negotiated_mode = WaveformMode::OFDM_CHIRP;

    ConnectionChangedCallback connection_cb;
    IncomingCallCallback incoming_cb;
    DataReceivedCallback data_cb;
    FileReceivedCallback file_cb;

    void setLocalCallsign(const std::string& call) override {
        ++set_local_calls;
        local_call = call;
    }

    std::string getLocalCallsign() const override {
        return local_call;
    }

    void setAnswerCalls(bool answer) override {
        answer_calls = answer;
    }

    void setAutoAccept(bool enabled) override {
        auto_accept = enabled;
    }

    int accept_calls = 0;
    int reject_calls = 0;
    int drop_parked_calls = 0;
    bool acceptCall() override {
        ++accept_calls;
        return true;
    }
    bool rejectCall() override {
        ++reject_calls;
        return true;
    }
    void dropParkedCall() override { ++drop_parked_calls; }

    bool connect(const std::string& remote) override {
        ++connect_calls;
        remote_call = remote;
        if (connect_result) {
            state = ConnectionState::CONNECTING;
        }
        return connect_result;
    }

    void disconnect() override {
        ++disconnect_calls;
        state = ConnectionState::DISCONNECTING;
    }

    void abortTxNow() override {
        ++abort_calls;
    }

    bool sendBinary(const Bytes& data) override {
        sent_binary.push_back(data);
        return true;
    }

    // Runs inside sendMessage / sendNamedFile before they refuse: what another thread can do while
    // the bridge's caller waits for the protocol mutex (the session ends).
    std::function<void()> during_send_ext;
    bool sendMessage(const std::string&) override {
        if (during_send_ext) during_send_ext();
        return false;
    }
    bool sendNamedFile(const std::string&) override {
        if (during_send_ext) during_send_ext();
        return false;
    }

    bool sendFile(const std::string& path) override {
        sent_files.push_back(path);
        return true;
    }

    size_t getTxBacklogBytes() const override {
        return backlog_bytes;
    }

    ConnectionState getState() const override {
        return state;
    }

    std::string getRemoteCallsign() const override {
        return remote_call;
    }

    WaveformMode getNegotiatedMode() const override {
        return negotiated_mode;
    }

    void setPreferredMode(WaveformMode mode) override {
        ++set_preferred_calls;
        preferred_mode = mode;
    }

    ultra::protocol::ConnectionStats stats {};
    Modulation data_modulation = Modulation::DQPSK;
    CodeRate data_code_rate = CodeRate::R1_2;

    ultra::protocol::ConnectionStats getStats() const override {
        return stats;
    }

    Modulation getDataModulation() const override {
        return data_modulation;
    }

    CodeRate getDataCodeRate() const override {
        return data_code_rate;
    }

    void setConnectionChangedCallback(ConnectionChangedCallback cb) override {
        connection_cb = std::move(cb);
    }

    void setIncomingCallCallback(IncomingCallCallback cb) override {
        incoming_cb = std::move(cb);
    }

    void setDataReceivedCallback(DataReceivedCallback cb) override {
        data_cb = std::move(cb);
    }

    void setFileReceivedCallback(FileReceivedCallback cb) override {
        file_cb = std::move(cb);
    }

    void emitConnection(ConnectionState next, const std::string& info) {
        state = next;
        if (connection_cb) {
            connection_cb(next, info);
        }
    }

    void emitData(const Bytes& bytes, bool more = false) {
        if (data_cb) {
            data_cb(bytes, more);
        }
    }

    void emitIncoming(const std::string& peer) {
        if (incoming_cb) {
            incoming_cb(peer);
        }
    }

    // The peer's DISCONNECT: the real engine stays CONNECTED for its re-ACK grace.
    std::function<void()> peer_closed_cb;
    bool peer_closed_grace = false;
    int abort_session_calls = 0;
    void setPeerClosedCallback(std::function<void()> cb) override { peer_closed_cb = std::move(cb); }
    bool peerClosedGraceActive() const override { return peer_closed_grace; }
    void abortSession() override {
        if (!peer_closed_grace) {  // the port's default: stop TX, then disconnect
            abortTxNow();
            disconnect();
            return;
        }
        ++abort_session_calls;
        peer_closed_grace = false;
        emitConnection(ConnectionState::DISCONNECTED, "Aborted");
    }
    std::function<void(const std::string&)> send_failed_cb;
    void setSendFailedCallback(std::function<void(const std::string&)> cb) override {
        send_failed_cb = std::move(cb);
    }
    void emitPeerClosed() {
        peer_closed_grace = true;
        if (peer_closed_cb) peer_closed_cb();
    }
};

struct FakeSink : TNCBridgeEventSink {
    struct Connected {
        std::string src;
        std::string dst;
        int bw = 0;
    };

    std::vector<Connected> connected;
    int disconnected = 0;
    std::vector<bool> ptt;
    std::vector<Bytes> data;
    std::vector<int> buffer_levels;
    std::vector<float> snr;
    std::vector<int> bitrate;
    std::vector<std::string> incoming;

    void postModemConnected(const std::string& src, const std::string& dst, int bw) override {
        connected.push_back({src, dst, bw});
    }

    void postModemDisconnected() override {
        ++disconnected;
    }

    void postModemPTT(bool on) override {
        ptt.push_back(on);
    }

    void postModemDataReceived(std::vector<uint8_t> bytes) override {
        data.push_back(std::move(bytes));
    }

    void postModemBufferLevel(int bytes) override {
        buffer_levels.push_back(bytes);
    }

    void postModemSNR(float db) override {
        snr.push_back(db);
    }

    void postModemBitrate(int bps) override {
        bitrate.push_back(bps);
    }

    void postModemIncomingCall(std::string peer) override {
        incoming.push_back(std::move(peer));
    }

    std::vector<std::string> notices;
    void postModemNotice(std::string line) override { notices.push_back(std::move(line)); }

    std::vector<std::string> monitor_lines;
    void postModemMonitor(std::string line) override {
        monitor_lines.push_back(std::move(line));
    }
};

struct Harness {
    FakeProtocolEngine engine;
    ultra::gui::AudioEngine audio;
    FakeSink sink;
    TNCBridge bridge;

    Harness()
        : bridge(engine, audio) {
        bridge.attachEventSink(&sink);
    }
};

struct Runner {
    int tests_run = 0;
    int tests_failed = 0;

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

} // namespace

int main() {
    Runner runner;

    runner.run("setMyCall forwards primary callsign", [] {
        Harness h;
        h.bridge.setMyCall({"vk2xyz", "VK2A"});
        expect(h.engine.local_call == "VK2XYZ", "local callsign mismatch");
        expect(h.engine.set_local_calls == 1, "setLocalCallsign not called once");
        expect(h.bridge.getState() == State::READY, "bridge should be READY");
    });

    runner.run("the peer's DISCONNECT reaches the host at once, and only once", [] {
        // BUG-TNC-PEER-DISCONNECTED-LATE: the host heard DISCONNECTED ~26 s after its peer's.
        Harness h;
        h.bridge.setMyCall({"K2DEF"});
        h.bridge.setListen(true);
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTED, "W1ABC");
        expect(h.sink.connected.size() == 1, "the session should connect");
        h.engine.emitPeerClosed();
        expect(h.sink.disconnected == 1, "the peer's close must be reported when it arrives");
        h.engine.peer_closed_grace = false;
        h.engine.emitConnection(ConnectionState::DISCONNECTED, "Remote disconnected");
        expect(h.sink.disconnected == 1, "the grace's end must not report DISCONNECTED again");
    });

    runner.run("a CONNECT during the peer-close grace dials at once", [] {
        Harness h;
        h.bridge.setMyCall({"K2DEF"});
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTED, "W1ABC");
        h.engine.emitPeerClosed();
        h.bridge.startConnect("K2DEF", "N0CALL");
        expect(h.engine.abort_session_calls == 1, "the grace must end before the new call");
        expect(h.engine.connect_calls == 1, "the new call must go out");
        expect(h.sink.disconnected == 1, "ending the grace must not report DISCONNECTED again");
        expect(h.bridge.getState() == State::CONNECTING, "the bridge should be calling");
    });

    runner.run("outbound data the modem gave up on ends the session", [] {
        // BUG-TNC-SEND-FAILURE-SILENT: a staged unit whose transfer failed to start vanished while
        // the host's BUFFER fell as if it had been delivered.
        Harness h;
        h.bridge.setMyCall({"K2DEF"});
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTED, "W1ABC");
        expect(static_cast<bool>(h.engine.send_failed_cb), "the bridge must watch for send failures");
        h.engine.send_failed_cb("Queued file transfer failed to start");
        h.bridge.tick(10);
        expect(h.engine.disconnect_calls == 1, "a lost outbound piece must end the session");
    });

    runner.run("a DISCONNECT during the peer-close grace sends nothing", [] {
        Harness h;
        h.bridge.setMyCall({"K2DEF"});
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTED, "W1ABC");
        h.engine.emitPeerClosed();
        h.bridge.disconnect();
        expect(h.engine.disconnect_calls == 0, "no DISCONNECT handshake after the peer closed");
        expect(h.sink.disconnected == 1, "still one DISCONNECTED");
    });

    runner.run("empty setMyCall is ignored", [] {
        Harness h;
        h.bridge.setMyCall({});
        expect(h.engine.set_local_calls == 0, "empty MYCALL should not call engine");
    });

    runner.run("a new bridge takes no calls until LISTEN ON", [] {
        // BUG-TNC-ANSWERS-WHILE-NOT-LISTENING: the engine defaults to auto-accept and answering
        // calls; a TNC whose host never said LISTEN ON must do neither.
        Harness h;
        expect(!h.engine.auto_accept, "a new bridge must not auto-accept calls");
        expect(!h.engine.answer_calls, "a new bridge must not answer calls");
        h.bridge.setListen(true);
        expect(h.engine.auto_accept && h.engine.answer_calls,
               "LISTEN ON must accept calls and answer probes");
        h.bridge.setListen(false);
        expect(!h.engine.auto_accept && !h.engine.answer_calls,
               "LISTEN OFF must stop both");
    });

    runner.run("setListen toggles auto accept and state", [] {
        Harness h;
        h.bridge.setListen(true);
        expect(h.engine.auto_accept, "LISTEN ON should enable auto accept");
        expect(h.bridge.getState() == State::LISTENING, "bridge should be LISTENING");
        h.bridge.setListen(false);
        expect(!h.engine.auto_accept, "LISTEN OFF should disable auto accept");
        expect(h.bridge.getState() == State::READY, "bridge should be READY");
    });

    // BUG-TNC-BW-FORCES-OFDM: a wideband BW leaves the waveform to the SNR pick (AUTO), so a
    // TNC session below the OFDM floor starts in MC-DPSK like a GUI session.
    runner.run("BW2300 leaves the wideband waveform to the SNR pick", [] {
        Harness h;
        std::vector<WaveformMode> callback_modes;
        h.bridge.setPreferredWaveformChangedCallback(
            [&](WaveformMode mode) { callback_modes.push_back(mode); });
        h.bridge.setBandwidth(500);
        expect(h.engine.preferred_mode == WaveformMode::OFDM_NARROW, "BW500 mapping mismatch");
        h.bridge.setBandwidth(2300);
        expect(h.engine.preferred_mode == WaveformMode::AUTO,
               "BW2300 must not force a waveform (was OFDM_CHIRP)");
        expect(callback_modes == std::vector<WaveformMode>({WaveformMode::OFDM_NARROW,
                                                           WaveformMode::AUTO}),
               "preferred waveform callback mismatch");
    });

    runner.run("BW500 maps to OFDM_NARROW", [] {
        Harness h;
        h.bridge.setBandwidth(500);
        expect(h.engine.preferred_mode == WaveformMode::OFDM_NARROW, "BW500 mapping mismatch");
    });

    runner.run("BW2750 is accepted as an automatic wideband session", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.setBandwidth(500);
        h.bridge.setBandwidth(2750);
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        expect(h.engine.preferred_mode == WaveformMode::AUTO, "BW2750 mapping mismatch");
        expect(h.sink.bitrate == std::vector<int>({2208}),
               "BW2750 posts the wideband OFDM nominal bitrate");
        expect(h.sink.connected.size() == 1, "connected event missing");
        expect(h.sink.connected[0].bw == 2750, "connected bandwidth should preserve requested BW2750");
    });

    runner.run("startConnect sets source and calls engine connect with destination", [] {
        Harness h;
        h.bridge.startConnect("VK2A", "VK2B");
        expect(h.engine.local_call == "VK2A", "source callsign not applied");
        expect(h.engine.remote_call == "VK2B", "destination not passed to connect");
        expect(h.engine.connect_calls == 1, "connect not called once");
        expect(h.bridge.getState() == State::CONNECTING, "bridge should be CONNECTING");
    });

    runner.run("failed startConnect posts disconnected", [] {
        Harness h;
        h.engine.connect_result = false;
        h.bridge.startConnect("VK2A", "VK2B");
        expect(h.sink.disconnected == 1, "failed connect should post disconnected");
        expect(h.bridge.getState() == State::READY, "failed connect should return READY");
    });

    runner.run("sendBinary forwards payload", [] {
        Harness h;
        h.bridge.sendBinary({1, 2, 3, 4});
        expect(h.engine.sent_binary.size() == 1, "sendBinary not forwarded");
        expect(h.engine.sent_binary[0] == Bytes({1, 2, 3, 4}), "payload mismatch");
    });

    runner.run("getTxBacklogBytes returns engine backlog", [] {
        Harness h;
        h.engine.backlog_bytes = 321;
        expect(h.bridge.getTxBackloggBytes() == 321, "ABI backlog getter mismatch");
        expect(h.bridge.getTxBacklogBytes() == 321, "helper backlog getter mismatch");
    });

    runner.run("disconnect and abort forward control calls", [] {
        Harness h;
        h.bridge.disconnect();
        h.bridge.abort();
        expect(h.engine.disconnect_calls == 2, "disconnect should be called directly and by abort");
        expect(h.engine.abort_calls == 1, "abortTxNow not called");
    });

    // INV-CALL-CANCEL-001: DISCONNECT while calling unkeys like ABORT but reaches the engine as a
    // disconnect (the cancel that leaves the target a DISCONNECT), never as the silent hard abort.
    runner.run("cancelCall unkeys and disconnects, never aborts the engine", [] {
        Harness h;
        h.bridge.start();
        h.audio.queueTxSamples({0.1f, 0.2f, 0.3f});
        h.bridge.tick(0);
        expect(h.sink.ptt == std::vector<bool>({true}), "PTT ON missing");
        h.bridge.cancelCall();
        expect(h.audio.isTxQueueEmpty(), "the queued CONNECT audio was not dropped");
        expect(h.sink.ptt == std::vector<bool>({true, false}), "PTT not released at once");
        expect(h.engine.disconnect_calls == 1, "the engine was not told to disconnect");
        expect(h.engine.abort_calls == 0, "a cancel must not hard-abort the engine");
    });

    runner.run("Outbound CONNECTED line lists us first (initiator)", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.start();
        // Drive startConnect first so previous state is CONNECTING.
        h.bridge.startConnect("VK2A", "VK2B");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        expect(h.sink.connected.size() == 1, "connected event not posted");
        expect(h.sink.connected[0].src == "VK2A", "outbound: src should be us (initiator)");
        expect(h.sink.connected[0].dst == "VK2B", "outbound: dst should be peer (responder)");
        expect(h.sink.connected[0].bw == 2300, "connected bandwidth mismatch");
        expect(h.sink.bitrate == std::vector<int>({2208}), "bitrate event mismatch");
    });
    runner.run("Inbound CONNECTED line lists peer first (initiator)", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.start();
        // No startConnect — peer dialed us. State stays READY → CONNECTED.
        // pat-vara dispatches CONNECTED by parts[2] == myCall to detect
        // inbound, so the line must read "<peer> <us> <bw>".
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        expect(h.sink.connected.size() == 1, "connected event not posted");
        expect(h.sink.connected[0].src == "VK2B", "inbound: src should be peer (initiator)");
        expect(h.sink.connected[0].dst == "VK2A", "inbound: dst should be us (responder)");
    });

    // BUG-TNC-SN-NEVER-POSTED: the host never heard an SN line; a client averaged 0.0 dB.
    runner.run("operator SNR reaches the host as SN while CONNECTED, once per 0.1 dB change", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.start();
        h.bridge.reportOperatorSnr(9.0f);  // before the session: not the link's reading
        expect(h.sink.snr.empty(), "no SN before CONNECTED");
        expect(h.bridge.getCurrentSNR_db() == 0, "nothing heard: the query answers 0");
        h.bridge.noteHeardChannelSnr(9.0f);  // a frame heard before the session
        expect(h.sink.snr.empty() && h.bridge.getCurrentSNR_db() == 9,
               "a frame heard answers the query, never posts SN");
        h.bridge.startConnect("VK2A", "VK2B");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        h.bridge.reportOperatorSnr(14.26f);
        h.bridge.reportOperatorSnr(14.31f);  // same 0.1 dB step: no second line
        h.bridge.reportOperatorSnr(std::numeric_limits<float>::quiet_NaN());
        h.bridge.reportOperatorSnr(11.0f);
        expect(h.sink.snr.size() == 2, "one SN per change");
        expect(std::fabs(h.sink.snr[0] - 14.3f) < 1e-4f && std::fabs(h.sink.snr[1] - 11.0f) < 1e-4f,
               "SN carries the operator SNR at 0.1 dB");
        expect(h.bridge.getCurrentSNR_db() == 11, "the SN query answers the reported SNR");
        h.engine.emitConnection(ConnectionState::DISCONNECTED, "Remote disconnected");
        expect(h.bridge.getCurrentSNR_db() == 9, "after the session the query is the last frame heard");
        h.bridge.noteHeardChannelSnr(3.0f);
        expect(h.bridge.getCurrentSNR_db() == 3, "a newer frame heard answers it");
        h.bridge.reportOperatorSnr(11.0f);
        expect(h.sink.snr.size() == 2, "no SN after DISCONNECTED");
    });

    // Audit 2026-12-08 (threading): SENDMSG / SENDFILE push their pending entry, hand the request to
    // the engine, and pop it on refusal. The session can end in between on the decode thread
    // (failPendingExtensions swaps the deques out): the pop then ran on an empty deque (UB).
    runner.run("a session ending inside SENDMSG / SENDFILE leaves the pending lists sound", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.start();
        h.bridge.startConnect("VK2A", "VK2B");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        h.engine.during_send_ext = [&] {
            h.engine.during_send_ext = nullptr;
            h.engine.emitConnection(ConnectionState::DISCONNECTED, "peer closed");
        };
        const int id = h.bridge.sendMessage("hello");
        expect(id == 0, "a refused message gets no id");
        h.engine.during_send_ext = [&] {
            h.engine.during_send_ext = nullptr;
            h.engine.emitConnection(ConnectionState::DISCONNECTED, "peer closed");
        };
        h.bridge.startConnect("VK2A", "VK2B");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        expect(!h.bridge.sendNamedFile("dir/a.bin"), "a refused file is refused");
        // The lists must still be sound: a new session's end fails nothing that was refused.
        h.sink.notices.clear();
        h.bridge.startConnect("VK2A", "VK2B");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2B");
        h.engine.emitConnection(ConnectionState::DISCONNECTED, "done");
        for (const auto& n : h.sink.notices) std::cout << "    notice: " << n << "\n";
        expect(h.sink.notices.empty(), "nothing refused is reported failed later");
    });

    runner.run("ProtocolEngine disconnected callback posts modem disconnected", [] {
        Harness h;
        h.bridge.setMyCall({"VK2A"});
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTING, "VK2B");
        h.engine.emitConnection(ConnectionState::DISCONNECTED, "timeout");
        expect(h.sink.disconnected == 1, "disconnected event not posted");
    });

    runner.run("ProtocolEngine data callback posts data", [] {
        Harness h;
        h.engine.backlog_bytes = 77;
        h.bridge.start();
        h.engine.emitData({9, 8, 7});
        expect(h.sink.data.size() == 1, "data event not posted");
        expect(h.sink.data[0] == Bytes({9, 8, 7}), "data payload mismatch");
        // tick() polls TX backlog and emits BUFFER events; start() runs
        // an initial tick so the first reading goes out. We assert the
        // shape rather than emptiness now.
        expect(h.sink.buffer_levels == std::vector<int>({77}),
               "expected initial BUFFER 77 from start()'s tick");
    });
    runner.run("Backlog change emits BUFFER event on tick", [] {
        Harness h;
        h.engine.backlog_bytes = 100;
        h.bridge.start();
        h.sink.buffer_levels.clear();  // discard the start() tick reading
        h.engine.backlog_bytes = 0;
        h.bridge.tick(50);
        expect(h.sink.buffer_levels == std::vector<int>({0}),
               "expected BUFFER 0 after backlog drained");
        // No further emit if backlog stays the same
        h.bridge.tick(50);
        expect(h.sink.buffer_levels == std::vector<int>({0}),
               "no duplicate BUFFER emit when value unchanged");
    });

    runner.run("ProtocolEngine incoming call callback posts incoming call", [] {
        Harness h;
        h.bridge.start();
        h.engine.emitIncoming("VK2CALL");
        expect(h.sink.incoming == std::vector<std::string>({"VK2CALL"}), "incoming call mismatch");
    });

    runner.run("LISTEN ASK answers calls but parks them for the host", [] {
        Harness h;
        h.engine.state = ConnectionState::DISCONNECTED;
        expect(h.bridge.setListenAsk(), "the real bridge supports LISTEN ASK");
        expect(!h.engine.auto_accept, "LISTEN ASK must not auto-accept");
        expect(h.engine.answer_calls, "LISTEN ASK must answer calls (callers find us)");
        expect(h.bridge.getState() == ultra::tnc::State::LISTENING, "state should be LISTENING");
        expect(h.bridge.acceptCall() && h.engine.accept_calls == 1, "ACCEPT reaches the engine");
        expect(h.bridge.rejectCall() && h.engine.reject_calls == 1, "REJECT reaches the engine");
    });

    runner.run("LISTEN OFF drops a call parked under LISTEN ASK", [] {
        Harness h;
        const int before = h.engine.drop_parked_calls;
        h.bridge.setListenAsk();
        h.bridge.setListen(true);
        expect(h.engine.drop_parked_calls == before, "LISTEN ON keeps the call (answers it itself)");
        h.bridge.setListen(false);
        expect(h.engine.drop_parked_calls == before + 1, "LISTEN OFF must drop the parked call");
    });

    runner.run("a withdrawn parked call reaches the host without losing the peer", [] {
        Harness h;
        h.bridge.start();
        h.engine.emitIncoming("VK2CALL");
        h.engine.emitConnection(ConnectionState::CONNECTED, "VK2CALL");
        h.engine.emitIncoming("");  // the engine's withdrawal after it answered
        expect(h.sink.incoming == std::vector<std::string>({"VK2CALL", ""}),
               "the withdrawal must reach the session");
        expect(h.sink.connected.size() == 1 && h.sink.connected[0].src == "VK2CALL",
               "the inbound CONNECTED must name the caller first");
    });

    runner.run("AudioEngine queue transition posts PTT on and tail-delayed off", [] {
        Harness h;
        h.bridge.start();
        h.audio.queueTxSamples({0.1f, 0.2f, 0.3f});
        h.bridge.tick(0);
        expect(h.sink.ptt == std::vector<bool>({true}), "PTT ON missing");
        h.audio.clearTxQueue();
        h.bridge.tick(199);
        expect(h.sink.ptt == std::vector<bool>({true}), "PTT OFF emitted too early");
        h.bridge.tick(1);
        expect(h.sink.ptt == std::vector<bool>({true, false}), "PTT OFF missing after tail");
    });

    // GitHub #38 issue 3: PTT ON with no PTT OFF while retries went on. Audio that is queued but
    // never played (stalled output device) must not hold the transmitter keyed.
    runner.run("stalled TX audio is dropped and PTT unkeys", [] {
        Harness h;
        h.bridge.start();
        h.audio.queueTxSamples({0.1f, 0.2f, 0.3f});  // no device: never drains
        h.bridge.tick(0);
        expect(h.sink.ptt == std::vector<bool>({true}), "PTT ON missing");
        h.bridge.tick(500);
        expect(!h.audio.isTxQueueEmpty(), "queue dropped before the stall limit");
        h.bridge.tick(500);  // 1000 ms without a sample played
        expect(h.audio.isTxQueueEmpty(), "stalled queue not dropped at the stall limit");
        h.bridge.tick(200);  // PTT tail
        expect(h.sink.ptt == std::vector<bool>({true, false}), "PTT not released after a stall");
    });

    runner.run("setPttChangedCallback fires alongside event sink", [] {
        // Hardware-PTT hook in ultra_tnc relies on this callback. The
        // cmd-port PTT events still fire via the sink; the callback is
        // an additional path for driving a serial RTS/DTR line.
        Harness h;
        std::vector<bool> hardware_ptt;
        h.bridge.setPttChangedCallback([&](bool on) { hardware_ptt.push_back(on); });
        h.bridge.start();
        h.audio.queueTxSamples({0.1f});
        h.bridge.tick(0);
        expect(hardware_ptt == std::vector<bool>({true}),
               "hardware-PTT callback should fire on PTT ON transition");
        h.audio.clearTxQueue();
        h.bridge.tick(250);
        expect(hardware_ptt == std::vector<bool>({true, false}),
               "hardware-PTT callback should fire on PTT OFF after tail");
    });

    runner.run("setPttChangedCallback can be cleared safely", [] {
        Harness h;
        h.bridge.setPttChangedCallback([](bool) {});
        h.bridge.setPttChangedCallback({});  // clear
        h.bridge.start();
        h.audio.queueTxSamples({0.1f});
        h.bridge.tick(0);  // would have called the cleared cb
        // No assertion needed — surviving the tick without crash is the
        // assertion. Sink-side PTT still fires:
        expect(h.sink.ptt == std::vector<bool>({true}), "sink PTT still fires");
    });

    runner.run("setConnectionChangedCallback proxies to engine", [] {
        Harness h;
        bool fired = false;
        h.bridge.setConnectionChangedCallback(
            [&](ConnectionState, const std::string&) { fired = true; });
        // Bridge's wirePECallbacks() runs in start() and registers an
        // engine callback that in turn invokes the user callback.
        h.bridge.start();
        h.engine.emitConnection(ConnectionState::CONNECTING, "VK2B");
        expect(fired, "user callback should be invoked when engine emits");
    });

    runner.run("getCurrentSNR_db rounds to nearest int", [] {
        Harness h;
        h.bridge.noteHeardChannelSnr(12.4f);
        expect(h.bridge.getCurrentSNR_db() == 12, "12.4 → 12");
        h.bridge.noteHeardChannelSnr(12.6f);
        expect(h.bridge.getCurrentSNR_db() == 13, "12.6 → 13");
        h.bridge.noteHeardChannelSnr(std::numeric_limits<float>::quiet_NaN());
        expect(h.bridge.getCurrentSNR_db() == 13, "NaN is no reading: the last one stands");
        h.bridge.noteHeardChannelSnr(-8.6f);
        expect(h.bridge.getCurrentSNR_db() == -9, "a negative channel SNR rounds to nearest");
    });

    runner.run("getStats fills snapshot from engine + bridge", [] {
        Harness h;
        h.engine.backlog_bytes = 256;
        h.bridge.noteHeardChannelSnr(18.2f);
        h.engine.data_modulation = ultra::Modulation::DQPSK;
        h.engine.data_code_rate = ultra::CodeRate::R1_2;
        ultra::tnc::ModemStats s = h.bridge.getStats();
        expect(s.tx_backlog_bytes == 256, "tx_backlog_bytes mismatch");
        expect(s.snr_db == 18, "snr_db should be rounded engine value");
        expect(s.snr_source == "channel_heard", "snr_source names the channel SNR's origin");
        expect(s.modulation == "DQPSK", "modulation string");
        expect(s.code_rate == "R1/2", "code_rate string");
    });


    // MONITOR ON (TNC extension): a monitor answers nothing and never keys the transmitter.
    runner.run("MONITOR ON: engine answers nothing, the handler runs, refused while not idle", [] {
        Harness h;
        h.bridge.start();
        std::vector<bool> handler_calls;
        h.bridge.setMonitorHandler([&](bool on) {
            handler_calls.push_back(on);
            return true;
        });
        h.bridge.setListen(true);
        expect(h.engine.auto_accept && h.engine.answer_calls, "listening before");
        expect(h.bridge.setMonitor(true), "MONITOR ON from idle");
        expect(h.bridge.monitoring(), "monitoring");
        expect(!h.engine.auto_accept && !h.engine.answer_calls, "a monitor answers nothing");
        expect(h.engine.drop_parked_calls >= 1, "a parked call is dropped");
        expect(handler_calls == std::vector<bool>({true}), "the host binary's monitor starts");
        expect(h.bridge.setMonitor(false), "MONITOR OFF");
        expect(handler_calls == std::vector<bool>({true, false}), "the monitor stops");
        expect(!h.bridge.monitoring(), "not monitoring");

        Harness busy;
        busy.bridge.start();
        busy.engine.state = ConnectionState::CONNECTED;
        expect(!busy.bridge.setMonitor(true), "MONITOR ON refused while connected");
        expect(!busy.bridge.monitoring(), "not monitoring");
        busy.engine.state = ConnectionState::CONNECTING;
        expect(!busy.bridge.setMonitor(true), "MONITOR ON refused while calling");
    });

    runner.run("while monitoring: no call, no listening, and queued TX audio never keys", [] {
        Harness h;
        h.bridge.start();
        expect(h.bridge.setMonitor(true), "MONITOR ON");
        h.bridge.startConnect("VK2XYZ", "VK2ABC");
        expect(h.engine.connect_calls == 0, "a monitor places no call");
        expect(h.sink.disconnected == 1, "the refused call is reported over");
        h.bridge.setListen(true);
        expect(!h.engine.auto_accept && !h.engine.answer_calls, "a monitor does not listen");
        expect(!h.bridge.setListenAsk(), "a monitor does not listen (ASK)");
        // Audio that reached the TX queue anyway is dropped before it can key the radio.
        h.audio.queueTxSamples({0.1f, 0.2f, 0.3f});
        h.bridge.tick(20);
        expect(h.audio.isTxQueueEmpty(), "TX audio dropped while monitoring");
        expect(h.sink.ptt.empty(), "PTT never keyed while monitoring");
        h.bridge.tick(1000);
        expect(h.sink.ptt.empty(), "PTT never keyed while monitoring");
        // A MONITOR line reaches the server's queue as a Monitor event.
        h.bridge.postMonitor("MONITOR START 19:33:51Z VK2XYZ VK2ABC");
        expect(h.sink.monitor_lines == std::vector<std::string>({"MONITOR START 19:33:51Z VK2XYZ VK2ABC"}),
               "MONITOR line posted");
        // Off: the station transmits again as before.
        expect(h.bridge.setMonitor(false), "MONITOR OFF");
        h.audio.queueTxSamples({0.1f, 0.2f, 0.3f});
        h.bridge.tick(0);
        expect(h.sink.ptt == std::vector<bool>({true}), "PTT keys again after MONITOR OFF");
    });

    runner.run("MONITOR ON during the re-ACK grace ends it quietly", [] {
        Harness h;
        h.bridge.start();
        h.engine.state = ConnectionState::CONNECTED;
        h.engine.emitPeerClosed();
        expect(h.bridge.setMonitor(true), "MONITOR ON ends the grace");
        expect(h.engine.abort_session_calls == 1, "the grace ended");
        expect(h.bridge.monitoring(), "monitoring");
    });

    std::cout << "\nTNCBridge tests run: " << runner.tests_run
              << ", failed: " << runner.tests_failed << "\n";
    return runner.tests_failed == 0 ? 0 : 1;
}
