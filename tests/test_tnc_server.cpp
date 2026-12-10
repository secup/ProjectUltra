#include "tnc/socket_compat.hpp"
#include "tnc/tnc_server.hpp"
#include "ultra/version.hpp"

#include <chrono>
#include <csignal>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <string>
#include <atomic>
#include <thread>
#include <utility>
#include <vector>

using ultra::tnc::ModemAdapter;
using ultra::tnc::State;
using ultra::tnc::TNCServer;
using ultra::tnc::TNCServerConfig;
using ultra::tnc::WinsockInit;
using ultra::tnc::closeSocket;
using ultra::tnc::isInterruptedSocketError;
using ultra::tnc::isInvalidSocket;
using ultra::tnc::kInvalidSocket;
using ultra::tnc::pollSockets;
using ultra::tnc::readSocketPair;
using ultra::tnc::recvSocket;
using ultra::tnc::sendSocket;
using ultra::tnc::socketPair;
using ultra::tnc::socket_io_result_t;
using ultra::tnc::socket_len_t;
using ultra::tnc::socket_t;
using ultra::tnc::writeSocketPair;

namespace {

std::string versionLine() {
    return std::string("VERSION ") + ultra::kProjectUltraVersion + "\r";
}

int sendFlags() {
#ifdef MSG_NOSIGNAL
    return MSG_NOSIGNAL;
#else
    return 0;
#endif
}

void expect(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template <typename Predicate>
void waitUntil(Predicate predicate, int timeout_ms, const std::string& message) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    throw std::runtime_error(message);
}

struct FakeModemAdapter : ModemAdapter {
    struct ConnectCall {
        std::string src;
        std::string dst;
    };

    mutable std::mutex mutex;
    std::vector<std::vector<std::string>> set_mycall_calls;
    std::vector<int> set_bandwidth_calls;
    std::vector<bool> set_listen_calls;
    std::vector<ConnectCall> start_connect_calls;
    int disconnect_calls = 0;
    int abort_calls = 0;
    std::vector<std::vector<uint8_t>> send_binary_calls;
    std::vector<std::string> send_file_calls;
    int backlog_bytes = 0;
    int snr_db = 0;
    int bitrate_bps = 0;
    State state = State::IDLE;

    void setMyCall(const std::vector<std::string>& calls) override {
        std::lock_guard<std::mutex> lock(mutex);
        set_mycall_calls.push_back(calls);
    }

    void setBandwidth(int hz) override {
        std::lock_guard<std::mutex> lock(mutex);
        set_bandwidth_calls.push_back(hz);
    }

    void setListen(bool on) override {
        std::lock_guard<std::mutex> lock(mutex);
        set_listen_calls.push_back(on);
    }

    // The bandwidth the modem was last told (-1: never told).
    int lastBandwidth() {
        std::lock_guard<std::mutex> lock(mutex);
        return set_bandwidth_calls.empty() ? -1 : set_bandwidth_calls.back();
    }

    // The listening state the modem was last told (-1: never told).
    int lastListen() {
        std::lock_guard<std::mutex> lock(mutex);
        return set_listen_calls.empty() ? -1 : (set_listen_calls.back() ? 1 : 0);
    }

    void startConnect(const std::string& src, const std::string& dst) override {
        std::lock_guard<std::mutex> lock(mutex);
        start_connect_calls.push_back({src, dst});
    }

    void disconnect() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++disconnect_calls;
    }

    void abort() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++abort_calls;
    }

    bool sendBinary(const std::vector<uint8_t>& bytes) override {
        std::lock_guard<std::mutex> lock(mutex);
        send_binary_calls.push_back(bytes);
        accepted_units.push_back(bytes);
        return true;
    }

    bool sendFile(const std::string& path) override {
        std::lock_guard<std::mutex> lock(mutex);
        send_file_calls.push_back(path);
        if (busy) return false;  // the engine refuses a file while one is in transfer
        // Read the staged unit now: the session deletes it a few units later.
        std::ifstream in(path, std::ios::binary);
        accepted_units.emplace_back(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        return true;
    }

    // Every unit the modem accepted, in order, as wire bytes (a 1-byte marker + body).
    std::vector<std::vector<uint8_t>> accepted_units;
    std::vector<std::vector<uint8_t>> acceptedUnits() {
        std::lock_guard<std::mutex> lock(mutex);
        return accepted_units;
    }

    int getTxBackloggBytes() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return busy ? 1 : backlog_bytes;
    }

    // A transfer in progress: a non-zero backlog, and every sendFile refused.
    bool busy = false;
    void setBusy(bool on) {
        std::lock_guard<std::mutex> lock(mutex);
        busy = on;
    }

    int getCurrentSNR_db() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return snr_db;
    }

    int getCurrentBitrate_bps() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return bitrate_bps;
    }

    State getState() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return state;
    }

    size_t sendBinaryCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return send_binary_calls.size();
    }

    std::vector<uint8_t> lastBinary() const {
        std::lock_guard<std::mutex> lock(mutex);
        if (send_binary_calls.empty()) {
            return {};
        }
        return send_binary_calls.back();
    }

    size_t sendFileCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return send_file_calls.size();
    }

    // Reads the bytes staged into the last sendFile() temp path. The TNC bulk
    // data path ships accumulated data-port bytes as a file (burst transport),
    // not as an inline sendBinary message.
    std::vector<uint8_t> lastFileBytes() const {
        std::lock_guard<std::mutex> lock(mutex);
        if (send_file_calls.empty()) {
            return {};
        }
        std::ifstream in(send_file_calls.back(), std::ios::binary);
        return std::vector<uint8_t>(std::istreambuf_iterator<char>(in),
                                    std::istreambuf_iterator<char>());
    }

    size_t connectCallCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return start_connect_calls.size();
    }

    int abortCallCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return abort_calls;
    }

    int disconnectCallCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return disconnect_calls;
    }

    size_t myCallCount() const {
        std::lock_guard<std::mutex> lock(mutex);
        return set_mycall_calls.size();
    }
};

class TestClient {
public:
    TestClient() = default;
    explicit TestClient(uint16_t port) {
        connectTo(port);
    }

    ~TestClient() {
        close();
    }

    TestClient(const TestClient&) = delete;
    TestClient& operator=(const TestClient&) = delete;

    TestClient(TestClient&& other) noexcept
        : fd_(std::exchange(other.fd_, kInvalidSocket)),
          rx_(std::move(other.rx_)) {}

    TestClient& operator=(TestClient&& other) noexcept {
        if (this != &other) {
            close();
            fd_ = std::exchange(other.fd_, kInvalidSocket);
            rx_ = std::move(other.rx_);
        }
        return *this;
    }

    void connectTo(uint16_t port) {
        close();
        fd_ = socket(AF_INET, SOCK_STREAM, 0);
        expect(!isInvalidSocket(fd_), "socket() failed");

        const int one = 1;
        const auto* optval = reinterpret_cast<const char*>(&one);
        const socket_len_t optlen = static_cast<socket_len_t>(sizeof(one));
        (void)setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, optval, optlen);
#ifdef SO_NOSIGPIPE
        (void)setsockopt(fd_, SOL_SOCKET, SO_NOSIGPIPE, optval, optlen);
#endif

        sockaddr_in addr {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        expect(inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) == 1, "inet_pton failed");
        expect(::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0,
               "connect() failed");
    }

    void close() {
        if (!isInvalidSocket(fd_)) {
            closeSocket(fd_);
            fd_ = kInvalidSocket;
        }
        rx_.clear();
    }

    void writeString(const std::string& text) {
        writeBytes(std::vector<uint8_t>(text.begin(), text.end()));
    }

    void writeBytes(const std::vector<uint8_t>& bytes) {
        size_t sent = 0;
        while (sent < bytes.size()) {
            const socket_io_result_t n = sendSocket(fd_, bytes.data() + sent, bytes.size() - sent, sendFlags());
            if (n > 0) {
                sent += static_cast<size_t>(n);
                continue;
            }
            if (n < 0 && isInterruptedSocketError()) {
                continue;
            }
            throw std::runtime_error("send() failed");
        }
    }

    bool waitReadable(int timeout_ms) {
        pollfd pfd {fd_, static_cast<short>(POLLIN | POLLERR | POLLHUP | POLLNVAL), 0};
        const int rc = pollSockets(&pfd, 1, timeout_ms);
        if (rc < 0 && isInterruptedSocketError()) {
            return false;
        }
        return rc > 0 && pfd.revents != 0;
    }

    std::string readUntil(char delimiter, int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (true) {
            const size_t pos = rx_.find(delimiter);
            if (pos != std::string::npos) {
                std::string out = rx_.substr(0, pos + 1);
                rx_.erase(0, pos + 1);
                return out;
            }

            const int remaining = remainingMs(deadline);
            expect(remaining > 0, "timed out waiting for delimiter");
            expect(waitReadable(remaining), "timed out waiting for readable socket");
            readSome();
        }
    }

    std::vector<uint8_t> readBytes(size_t count, int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (rx_.size() < count) {
            const int remaining = remainingMs(deadline);
            expect(remaining > 0, "timed out waiting for bytes");
            expect(waitReadable(remaining), "timed out waiting for readable data socket");
            readSome();
        }

        std::vector<uint8_t> out(rx_.begin(), rx_.begin() + static_cast<std::ptrdiff_t>(count));
        rx_.erase(0, count);
        return out;
    }

    bool waitForClosed(int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        char byte = 0;
        while (std::chrono::steady_clock::now() < deadline) {
            pollfd pfd {fd_, static_cast<short>(POLLIN | POLLERR | POLLHUP | POLLNVAL), 0};
            const int rc = pollSockets(&pfd, 1, 20);
            if (rc <= 0) {
                continue;
            }
            const socket_io_result_t n = recvSocket(fd_, &byte, sizeof(byte), 0);
            if (n == 0) {
                return true;
            }
            if (n < 0 && isInterruptedSocketError()) {
                continue;
            }
            if (n < 0) {
                return true;
            }
        }
        return false;
    }

private:
    static int remainingMs(std::chrono::steady_clock::time_point deadline) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return 0;
        }
        return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    }

    void readSome() {
        char buffer[512];
        const socket_io_result_t n = recvSocket(fd_, buffer, sizeof(buffer), 0);
        if (n > 0) {
            rx_.append(buffer, static_cast<size_t>(n));
            return;
        }
        if (n == 0) {
            throw std::runtime_error("socket closed");
        }
        if (isInterruptedSocketError()) {
            return;
        }
        throw std::runtime_error("recv() failed");
    }

    socket_t fd_ = kInvalidSocket;
    std::string rx_;
};

struct ServerHarness {
    FakeModemAdapter modem;
    TNCServer server;

    explicit ServerHarness(TNCServerConfig config = makeConfig())
        : modem(),
          server(modem, std::move(config)) {
        expect(server.start(), "server failed to start");
        expect(server.getCmdPort() != 0, "cmd port was not assigned");
        expect(server.getDataPort() != 0, "data port was not assigned");
    }

    ~ServerHarness() {
        server.stop();
    }

    static TNCServerConfig makeConfig() {
        TNCServerConfig config;
        config.cmd_port = 0;
        config.data_port = 0;
        return config;
    }
};

struct Runner {
    int tests_run = 0;
    int tests_failed = 0;

    void group(const std::string& name) {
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

std::string command(TestClient& client, const std::string& line) {
    client.writeString(line + "\r");
    return client.readUntil('\r');
}

bool localhostTcpBindAvailable() {
    const socket_t fd = socket(AF_INET, SOCK_STREAM, 0);
    if (isInvalidSocket(fd)) {
        return false;
    }

    const int one = 1;
    const auto* optval = reinterpret_cast<const char*>(&one);
    const socket_len_t optlen = static_cast<socket_len_t>(sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, optval, optlen);

    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    if (inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) != 1) {
        closeSocket(fd);
        return false;
    }

    const bool available =
        bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0 && listen(fd, 1) == 0;
    closeSocket(fd);
    return available;
}

void closeSocketPair(socket_t pair[2]) {
    if (!isInvalidSocket(pair[0])) {
        closeSocket(pair[0]);
        pair[0] = kInvalidSocket;
    }
    if (!isInvalidSocket(pair[1])) {
        closeSocket(pair[1]);
        pair[1] = kInvalidSocket;
    }
}

void runSocketCompatibilityTests(Runner& runner) {
    runner.group("Socket Compatibility");
    runner.run("socketPair passes bytes between paired endpoints", [] {
        socket_t pair[2] = {kInvalidSocket, kInvalidSocket};
        expect(socketPair(pair), "socketPair failed");

        const uint8_t outgoing = 0x42;
        uint8_t incoming = 0;
        expect(writeSocketPair(pair[1], &outgoing, sizeof(outgoing)) == 1, "socketPair write failed");
        expect(readSocketPair(pair[0], &incoming, sizeof(incoming)) == 1, "socketPair read failed");
        expect(incoming == outgoing, "socketPair payload mismatch");
        closeSocketPair(pair);
    });
}

void expectLine(TestClient& client, const std::string& expected) {
    const std::string actual = client.readUntil('\r');
    expect(actual == expected, "line mismatch: got [" + actual + "] expected [" + expected + "]");
}

void enterConnecting(ServerHarness& harness, TestClient& cmd) {
    expect(command(cmd, "MYCALL VK2XYZ") == "OK\r", "MYCALL failed");
    expect(command(cmd, "CONNECT VK2XYZ VK2ABC") == "OK\r", "CONNECT failed");
    waitUntil([&] { return harness.modem.connectCallCount() == 1; }, 500, "startConnect not called");
}

void enterConnected(ServerHarness& harness, TestClient& cmd) {
    enterConnecting(harness, cmd);
    harness.server.postModemConnected("VK2XYZ", "VK2ABC", 2300);
    expectLine(cmd, "CONNECTED VK2XYZ VK2ABC 2300\r");
}

} // namespace

int main() {
    WinsockInit winsock;
    if (!winsock.ok()) {
        std::cout << "TNCServer integration tests skipped: Winsock initialization failed\n";
        return 0;
    }
#ifndef _WIN32
    signal(SIGPIPE, SIG_IGN);
#endif

    Runner runner;
#ifndef _WIN32
    runSocketCompatibilityTests(runner);
#endif

    if (!localhostTcpBindAvailable()) {
        std::cout << "TNCServer integration tests skipped: localhost TCP bind is not permitted in this environment\n";
        return runner.tests_failed == 0 ? 0 : 1;
    }

#ifdef _WIN32
    runSocketCompatibilityTests(runner);
#endif

    runner.group("Listeners");
    runner.run("binds cmd and data listeners on ephemeral adjacent ports", [] {
        ServerHarness harness;
        const uint16_t cmd_port = harness.server.getCmdPort();
        const uint16_t data_port = harness.server.getDataPort();
        expect(cmd_port != 0, "cmd port should be nonzero");
        expect(data_port == static_cast<uint16_t>(cmd_port + 1), "data port should be cmd port + 1");
        expect(harness.server.isRunning(), "server should be running");
    });

    // BUG-TNC-PORT-SHARED-ON-WINDOWS: with SO_REUSEADDR, Windows let a second TNC bind the ports
    // a running one holds; it reported "listening" and the host reached whichever the stack picked.
    runner.run("a second server cannot take the ports a running one holds", [] {
        ServerHarness first;
        FakeModemAdapter modem;
        TNCServerConfig config;
        config.cmd_port = first.server.getCmdPort();
        config.data_port = first.server.getDataPort();
        TNCServer second(modem, config);
        const bool started = second.start();
        second.stop();
        expect(!started, "the second server must fail to bind the held ports");
        expect(first.server.isRunning(), "the first server keeps running");
    });

    // The mail client starts a new TNC for every session: the ports must be free again at once
    // after a TNC that closed its live host connections (they sit in TIME_WAIT on its side).
    runner.run("a restarted server rebinds the ports its predecessor closed with clients on", [] {
        uint16_t cmd_port = 0;
        uint16_t data_port = 0;
        {
            ServerHarness first;
            cmd_port = first.server.getCmdPort();
            data_port = first.server.getDataPort();
            TestClient cmd(cmd_port);
            TestClient data(data_port);
            cmd.writeString("VERSION\r");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            first.server.stop();  // the server closes first: TIME_WAIT is on its ports
        }
        FakeModemAdapter modem;
        TNCServerConfig config;
        config.cmd_port = cmd_port;
        config.data_port = data_port;
        TNCServer again(modem, config);
        const bool started = again.start();
        again.stop();
        expect(started, "the restarted server must bind its ports at once");
    });

    runner.run("accepts command client and answers VERSION", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        expect(command(cmd, "VERSION") == versionLine(), "VERSION response mismatch");
    });

    runner.run("accepts data client without unsolicited output", [] {
        ServerHarness harness;
        TestClient data(harness.server.getDataPort());
        expect(!data.waitReadable(40), "data client should not receive unsolicited bytes");
    });

    runner.group("Control Input");
    runner.run("line parser handles split command writes", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        cmd.writeString("VER");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        cmd.writeString("SION\r");
        expectLine(cmd, versionLine());
    });

    // BUG-TNC-OVERLONG-LINE-TAIL-RUNS: a command line past the 4096-byte limit was cut silently and its
    // tail - the host's message text - collected into a new line that ran as a command at the CR.
    runner.run("an overlong command line is refused whole, its tail never runs", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        enterConnected(harness, cmd);
        // 4096 bytes fill the line; the 4097th is where the limit struck; "DISCONNECT" follows.
        const std::string line = "SENDMSG " + std::string(4088, 'a') + "x" + "DISCONNECT";
        expect(command(cmd, line) == "WRONG\r", "an overlong line must get one WRONG");
        expect(command(cmd, "VERSION") == versionLine(), "the next command must get its own reply");
        expect(harness.modem.disconnectCallCount() == 0, "the overlong line's tail ran as DISCONNECT");
    });

    runner.run("MYCALL reaches modem adapter through reactor", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        expect(command(cmd, "MYCALL VK2XYZ") == "OK\r", "MYCALL response mismatch");
        waitUntil([&] { return harness.modem.myCallCount() == 1; }, 500, "setMyCall not called");
    });

    runner.group("Eviction");
    runner.run("new command client evicts old command client", [] {
        ServerHarness harness;
        TestClient first(harness.server.getCmdPort());
        expect(command(first, "MYCALL VK2XYZ") == "OK\r", "initial MYCALL failed");
        TestClient second(harness.server.getCmdPort());
        expect(first.waitForClosed(), "first command client was not closed");
        expect(command(second, "VERSION") == versionLine(), "second client VERSION failed");
    });

    runner.run("command eviction resets session state", [] {
        ServerHarness harness;
        TestClient first(harness.server.getCmdPort());
        expect(command(first, "MYCALL VK2XYZ") == "OK\r", "initial MYCALL failed");
        TestClient second(harness.server.getCmdPort());
        expect(first.waitForClosed(), "first command client was not closed");
        expect(command(second, "LISTEN ON") == "WRONG\r", "MYCALL should have been cleared");
    });

    runner.run("new data client evicts old data client", [] {
        ServerHarness harness;
        TestClient first(harness.server.getDataPort());
        TestClient second(harness.server.getDataPort());
        expect(first.waitForClosed(), "first data client was not closed");
        expect(!second.waitReadable(40), "second data client should stay open and quiet");
    });

    runner.run("new command client closes paired data client", [] {
        ServerHarness harness;
        TestClient first_cmd(harness.server.getCmdPort());
        TestClient first_data(harness.server.getDataPort());
        expect(command(first_cmd, "VERSION") == versionLine(), "first VERSION failed");
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        TestClient second_cmd(harness.server.getCmdPort());
        expect(first_cmd.waitForClosed(), "first command client was not closed");
        expect(first_data.waitForClosed(), "paired data client was not closed");
        expect(command(second_cmd, "VERSION") == versionLine(), "second VERSION failed");
    });

    runner.group("Timers And Posts");
    runner.run("IAMALIVE interval override emits quickly", [] {
        TNCServerConfig config = ServerHarness::makeConfig();
        config.iamalive_interval_ms = 50;
        ServerHarness harness(config);
        TestClient cmd(harness.server.getCmdPort());
        expectLine(cmd, "IAMALIVE\r");
    });

    runner.run("cross-thread modem connected post emits on command socket", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        enterConnecting(harness, cmd);
        std::thread poster([&] {
            harness.server.postModemConnected("VK2XYZ", "VK2ABC", 2300);
        });
        poster.join();
        expectLine(cmd, "CONNECTED VK2XYZ VK2ABC 2300\r");
    });

    runner.run("PTT and bitrate modem posts are marshalled", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        expect(command(cmd, "VERSION") == versionLine(), "VERSION failed");
        harness.server.postModemPTT(true);
        harness.server.postModemBitrate(1200);
        expectLine(cmd, "PTT ON\r");
        expectLine(cmd, "BITRATE (0) 1200 BPS\r");
    });

    runner.run("buffer rate override flushes pending buffer update", [] {
        TNCServerConfig config = ServerHarness::makeConfig();
        config.buffer_rate_limit_ms = 40;
        ServerHarness harness(config);
        TestClient cmd(harness.server.getCmdPort());
        expect(command(cmd, "VERSION") == versionLine(), "VERSION failed");
        harness.server.postModemBufferLevel(10);
        expectLine(cmd, "BUFFER 10\r");
        harness.server.postModemBufferLevel(20);
        expectLine(cmd, "BUFFER 20\r");
    });

    runner.group("Data Flow");
    // BUG-TNC-DATA-CEILING-UNBOUNDED: the server read the data socket whatever the session held; past the
    // 64 KiB "ceiling" every chunk re-staged the whole buffer while the modem was busy, and the buffer
    // grew without bound. Now the server stops reading the data socket at the ceiling: the rest waits
    // in TCP (on Windows loopback the kernel even completes the writer's send and keeps the bytes).
    runner.run("a busy modem holds the data-port writer back", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        TestClient data(harness.server.getDataPort());
        enterConnected(harness, cmd);
        harness.modem.setBusy(true);
        std::vector<uint8_t> body(4u << 20);
        for (size_t i = 0; i < body.size(); ++i) body[i] = static_cast<uint8_t>(i * 131 + 7);
        std::atomic<bool> written{false};
        std::thread writer([&] {
            data.writeBytes(body);
            written = true;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        // With the buffer full and the modem busy the reactor neither reads nor flushes: nothing
        // writes the staging buffer while it is read here.
        const size_t staged = harness.server.getSession().stagedDataBytes();
        const size_t refused = harness.modem.sendFileCount();
        std::printf("    4 MiB to a busy modem: the TNC staged %zu bytes, %zu refused staging attempts\n",
                    staged, refused);
        expect(staged <= 64u * 1024u + 4096u,
               "the TNC must stage at most its ceiling plus one read (" + std::to_string(staged) + ")");
        expect(refused <= 2, "a busy modem must not be offered the buffer again for every chunk (" +
                                 std::to_string(refused) + " refused)");

        // Liveness: the modem frees up, and the reads resume until every byte of the host's write
        // has reached it - in order, nothing lost, nothing twice (raw marker 0x00: compression off).
        harness.modem.setBusy(false);
        std::vector<uint8_t> delivered;
        auto collect = [&] {
            delivered.clear();
            for (const auto& unit : harness.modem.acceptedUnits()) {
                if (!unit.empty() && unit[0] == 0x00) delivered.insert(delivered.end(), unit.begin() + 1, unit.end());
            }
            return delivered.size() >= body.size();
        };
        waitUntil(collect, 30000, "the host's write did not all reach the modem once it was free");
        writer.join();
        std::printf("    then free: %zu units carried %zu bytes\n", harness.modem.acceptedUnits().size(),
                    delivered.size());
        expect(written.load(), "the writer must finish");
        for (const auto& unit : harness.modem.acceptedUnits()) {
            expect(!unit.empty() && unit[0] == 0x00, "every unit must be a raw unit (compression off)");
        }
        expect(delivered == body, "the modem must receive the host's bytes in order, none lost or repeated");
    });

    runner.run("data socket bytes reach modem only while connected", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        TestClient data(harness.server.getDataPort());
        data.writeBytes({1, 2, 3});
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        expect(harness.modem.sendBinaryCount() == 0 && harness.modem.sendFileCount() == 0,
               "READY/IDLE data should be discarded");
        enterConnected(harness, cmd);
        data.writeBytes({4, 5, 6});
        // TRAFFIC-CLASS ROUTING (PHY_ADAPTATION_DESIGN §3/§7): a small interactive block
        // (<= kInteractiveMaxBytes) is accumulated for the bulk quiet gap (kDataTxBulkQuietMs)
        // then shipped on the NON-burst short-LDPC SelectiveRepeatARQ path via sendBinary() —
        // the Winlink-B2F control exchange / short-message route. Only a burst-worth (> 4 KB)
        // bulk block takes the sendFile burst-file path (see the bulk test below).
        // Generous deadline: the flush waits kDataTxBulkQuietMs (1.5 s, wall-clock) AND the
        // session tick thread can be starved under a loaded/instrumented CI runner (the
        // coverage build runs all five matrix jobs in parallel). 8 s leaves wide margin.
        waitUntil([&] { return harness.modem.sendBinaryCount() == 1; }, 8000, "sendBinary not called");
        // 0x00 = raw payload marker (compression is OFF by default).
        expect(harness.modem.lastBinary() == std::vector<uint8_t>({0x00, 4, 5, 6}),
               "sendBinary payload mismatch");
        expect(harness.modem.sendFileCount() == 0,
               "small interactive block must not take the burst-file path");
    });

    runner.run("bulk data block routes to the burst-file path", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        TestClient data(harness.server.getDataPort());
        enterConnected(harness, cmd);
        // A burst-worth (> kInteractiveMaxBytes = 4 KB) accumulated block is a BULK transfer:
        // staged to a temp file and shipped via sendFile() (the burst-file path), NOT the
        // interactive sendBinary route. 8 KB clears the threshold with margin so a single
        // recv chunk already trips the size trigger.
        std::vector<uint8_t> bulk(8192, 0xAB);
        data.writeBytes(bulk);
        // Assert ONLY that a burst-file send happened — that proves the >4 KB block took the
        // sendFile() burst route (the production path this test covers) rather than the
        // interactive sendBinary route. 8 s deadline = loaded/instrumented CI margin.
        //
        // We deliberately do NOT read the staged temp file: a bulk body may flush as SEVERAL
        // bursts, and each flush deletes the previous staged temp path (Connection's
        // last_tx_temp_path_ cleanup), so a post-hoc lastFileBytes() read races the next flush
        // and can hit an already-removed file. That read was the CI-only flake (it raced under
        // the slower instrumented coverage build; the normal Test job never split the flush).
        waitUntil([&] { return harness.modem.sendFileCount() >= 1; }, 8000, "sendFile not called for bulk block");
    });

    runner.run("modem data post reaches data socket while connected", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        TestClient data(harness.server.getDataPort());
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        enterConnected(harness, cmd);
        // 0x00 marker prefix = raw payload from peer; receiver strips it.
        harness.server.postModemDataReceived({0x00, 9, 8, 7, 0});
        expect(data.readBytes(4) == std::vector<uint8_t>({9, 8, 7, 0}), "data socket payload mismatch");
    });

    runner.run("DISCONNECT command and modem disconnect event complete session", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        enterConnected(harness, cmd);
        expect(command(cmd, "DISCONNECT") == "OK\r", "DISCONNECT command failed");
        waitUntil([&] { return harness.modem.disconnectCallCount() == 1; }, 500, "modem disconnect not called");
        harness.server.postModemDisconnected();
        expectLine(cmd, "DISCONNECTED\r");
    });

    // GitHub #38: a host that hangs up (or is replaced) mid-call left the connect retries running
    // and refused the next CONNECT with "state=CONNECTING" until the TNC was restarted.
    runner.run("command client hanging up mid-connect aborts the radio session", [] {
        ServerHarness harness;
        {
            TestClient cmd(harness.server.getCmdPort());
            enterConnecting(harness, cmd);
            expect(harness.modem.abortCallCount() == 0, "abort before the host hung up");
            cmd.close();
        }
        waitUntil([&] { return harness.modem.abortCallCount() == 1; }, 1000,
                  "modem abort not called when the command client hung up");
    });

    // BUG-TNC-LISTEN-OUTLIVES-HOST: a host that said LISTEN ON and left kept the modem answering PINGs and
    // accepting CONNECTs with no host attached (and for a next host that never says LISTEN ON).
    runner.run("a host that leaves takes its LISTEN ON with it", [] {
        ServerHarness harness;
        {
            TestClient cmd(harness.server.getCmdPort());
            expect(command(cmd, "MYCALL VK2XYZ") == "OK\r", "MYCALL failed");
            expect(command(cmd, "LISTEN ON") == "OK\r", "LISTEN ON failed");
            waitUntil([&] { return harness.modem.lastListen() == 1; }, 500, "LISTEN ON not applied");
            cmd.close();
        }
        waitUntil([&] { return harness.modem.abortCallCount() == 1; }, 1000, "host exit not seen");
        // The listening state follows the abort on the reactor thread: wait for it, not just the abort.
        waitUntil([&] { return harness.modem.lastListen() == 0; }, 1000,
                  "the modem still listens after its host left");
    });

    // BUG-TNC-BW-OUTLIVES-HOST: a host's BW500 stayed with the station after the host left - a next host
    // got a 500 Hz station it never asked for. A host's session settings end with that host.
    runner.run("a host that leaves takes its BW500 with it", [] {
        ServerHarness harness;
        {
            TestClient cmd(harness.server.getCmdPort());
            expect(command(cmd, "MYCALL VK2XYZ") == "OK\r", "MYCALL failed");
            expect(command(cmd, "BW500") == "OK\r", "BW500 failed");
            waitUntil([&] { return harness.modem.lastBandwidth() == 500; }, 500, "BW500 not applied");
            cmd.close();
        }
        waitUntil([&] { return harness.modem.lastBandwidth() == 2300; }, 1000,
                  "the station stays at 500 Hz after its host left");
    });

    runner.run("new command client replacing a connected one aborts its session", [] {
        ServerHarness harness;
        TestClient first(harness.server.getCmdPort());
        enterConnected(harness, first);
        TestClient second(harness.server.getCmdPort());
        expect(first.waitForClosed(), "first command client was not closed");
        waitUntil([&] { return harness.modem.abortCallCount() == 1; }, 1000,
                  "modem abort not called when the session's host was replaced");
    });

    runner.run("DISCONNECT during call setup cancels it", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        enterConnecting(harness, cmd);
        expect(command(cmd, "DISCONNECT") == "OK\r", "DISCONNECT while connecting got WRONG");
        waitUntil([&] { return harness.modem.abortCallCount() == 1; }, 500,
                  "DISCONNECT while connecting did not abort the attempt");
        // The host learns the attempt is over (BUG-TNC-ABORT-NO-DISCONNECTED).
        expectLine(cmd, "DISCONNECTED\r");
        // The modem's own link-down after the abort must not report it twice.
        harness.server.postModemDisconnected();
        expect(command(cmd, "VERSION") == versionLine(), "a second DISCONNECTED was reported");
    });

    runner.run("ABORT while connected reports DISCONNECTED", [] {
        ServerHarness harness;
        TestClient cmd(harness.server.getCmdPort());
        enterConnected(harness, cmd);
        expect(command(cmd, "ABORT") == "OK\r", "ABORT while connected got WRONG");
        waitUntil([&] { return harness.modem.abortCallCount() == 1; }, 500,
                  "ABORT did not abort the modem");
        expectLine(cmd, "DISCONNECTED\r");
        harness.server.postModemDisconnected();
        expect(command(cmd, "VERSION") == versionLine(), "a second DISCONNECTED was reported");
    });

    runner.group("Lifecycle");
    runner.run("stop closes active clients", [] {
        FakeModemAdapter modem;
        TNCServerConfig config = ServerHarness::makeConfig();
        TNCServer server(modem, config);
        expect(server.start(), "server failed to start");
        TestClient cmd(server.getCmdPort());
        TestClient data(server.getDataPort());
        expect(command(cmd, "VERSION") == versionLine(), "VERSION failed");
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        server.stop();
        expect(cmd.waitForClosed(), "command client was not closed on stop");
        expect(data.waitForClosed(), "data client was not closed on stop");
        expect(!server.isRunning(), "server should not be running after stop");
    });

    runner.run("server can stop and restart", [] {
        FakeModemAdapter modem;
        TNCServerConfig config = ServerHarness::makeConfig();
        TNCServer server(modem, config);
        expect(server.start(), "first start failed");
        {
            TestClient cmd(server.getCmdPort());
            expect(command(cmd, "VERSION") == versionLine(), "first VERSION failed");
            server.stop();
            expect(cmd.waitForClosed(), "client was not closed after first stop");
        }
        expect(server.start(), "second start failed");
        {
            TestClient cmd(server.getCmdPort());
            expect(command(cmd, "VERSION") == versionLine(), "second VERSION failed");
        }
        server.stop();
    });

    std::cout << "\nTNCServer tests run: " << runner.tests_run
              << ", failures: " << runner.tests_failed << "\n";
    return runner.tests_failed == 0 ? 0 : 1;
}
