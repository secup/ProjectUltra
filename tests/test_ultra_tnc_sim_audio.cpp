#if defined(_WIN32)

#include <iostream>

int main() {
    std::cout << "ultra_tnc OTASim client test skipped on Windows\n";
    return 0;
}

#else

#include "helpers/temp_dir.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

struct UniqueFd {
    int fd = -1;

    UniqueFd() = default;
    explicit UniqueFd(int value) : fd(value) {}
    ~UniqueFd() { reset(); }

    UniqueFd(const UniqueFd&) = delete;
    UniqueFd& operator=(const UniqueFd&) = delete;

    UniqueFd(UniqueFd&& other) noexcept : fd(other.fd) { other.fd = -1; }
    UniqueFd& operator=(UniqueFd&& other) noexcept {
        if (this != &other) {
            reset();
            fd = other.fd;
            other.fd = -1;
        }
        return *this;
    }

    void reset(int value = -1) {
        if (fd >= 0) {
            ::close(fd);
        }
        fd = value;
    }
};

struct ChildProcess {
    pid_t pid = -1;
    UniqueFd output;
    std::string name;
    std::string captured;
    bool reaped = false;
    int status = 0;

    void markReaped(int child_status) {
        status = child_status;
        reaped = true;
        pid = -1;
    }

    void readAvailable() {
        if (output.fd < 0) {
            return;
        }
        std::array<char, 4096> buffer{};
        while (true) {
            const ssize_t n = ::read(output.fd, buffer.data(), buffer.size());
            if (n > 0) {
                captured.append(buffer.data(), static_cast<size_t>(n));
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                return;
            }
            return;
        }
    }

    void killNow() {
        if (pid > 0 && !reaped) {
            (void)::kill(pid, SIGKILL);
            int child_status = 0;
            (void)::waitpid(pid, &child_status, 0);
            markReaped(child_status);
        }
    }

    void terminateCleanly() {
        if (pid <= 0 || reaped) {
            throw std::runtime_error(name + " exited before SIGTERM");
        }
        if (::kill(pid, SIGTERM) != 0) {
            throw std::runtime_error("failed to send SIGTERM to " + name);
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (std::chrono::steady_clock::now() < deadline) {
            readAvailable();
            int child_status = 0;
            const pid_t result = ::waitpid(pid, &child_status, WNOHANG);
            if (result == pid) {
                markReaped(child_status);
                if (WIFEXITED(child_status) && WEXITSTATUS(child_status) == 0) {
                    return;
                }
                throw std::runtime_error(name + " did not exit 0 after SIGTERM:\n" + captured);
            }
            if (result < 0 && errno != EINTR) {
                throw std::runtime_error("waitpid failed during " + name + " shutdown");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        killNow();
        throw std::runtime_error(name + " did not exit before SIGTERM timeout:\n" + captured);
    }
};

struct ReadyBanner {
    std::string grpc_target;
};

void check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void makeNonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    check(flags >= 0, "fcntl get failed");
    check(::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0, "fcntl set failed");
}

std::string valueFor(const std::string& line, const std::string& key) {
    const std::string needle = key + "=";
    const auto begin = line.find(needle);
    if (begin == std::string::npos) {
        return {};
    }
    const auto value_begin = begin + needle.size();
    const auto end = line.find(' ', value_begin);
    return line.substr(value_begin, end == std::string::npos ? end : end - value_begin);
}

ChildProcess startDaemon(const std::string& binary,
                         const std::filesystem::path& token_path,
                         const std::filesystem::path& capture_root) {
    // Default to a REAL channel — AWGN @ 15 dB, fixed seed. Passthrough (noiseless) is
    // not a channel any radio sees, so the gate exercises real auto-negotiation +
    // burst-transport ARQ over noise. The 8 KB byte match stays robust because the
    // file-transfer layer only delivers CRC-clean, fully-reassembled data — ARQ
    // retransmits whatever the noise corrupts, so the assertion holds regardless of how
    // many groups it takes (the fixed seed keeps the noise reproducible). Override with
    // ULTRA_TNC_TEST_CHANNEL=passthrough (exact-PHY debug) / ULTRA_TNC_TEST_SNR_DB /
    // ULTRA_TNC_TEST_SEED to sweep other channels.
    const char* chan_env = std::getenv("ULTRA_TNC_TEST_CHANNEL");
    const std::string channel = chan_env ? chan_env : "awgn";
    const char* snr_env = std::getenv("ULTRA_TNC_TEST_SNR_DB");
    const std::string snr_db = snr_env ? snr_env : "15";
    const char* seed_env = std::getenv("ULTRA_TNC_TEST_SEED");
    const std::string seed = seed_env ? seed_env : "42";
    const std::string token_str = token_path.string();
    const std::string capture_str = capture_root.string();
    std::vector<std::string> arg_strings = {
        binary,         "serve",
        "--bind",       "127.0.0.1:0",
        "--udp-bind",   "127.0.0.1:0",
        "--tokens",     token_str,
        "--captures-root", capture_str,
        "--lobby-channel", channel,
        "--lobby-snr-db",  snr_db,
        "--lobby-seed",    seed,
        "--shutdown-deadline-sec", "2",
    };
    std::vector<char*> daemon_argv;
    daemon_argv.reserve(arg_strings.size() + 1);
    for (auto& s : arg_strings) daemon_argv.push_back(const_cast<char*>(s.c_str()));
    daemon_argv.push_back(nullptr);

    int pipe_fds[2] = {-1, -1};
    check(::pipe(pipe_fds) == 0, "pipe failed");

    const pid_t pid = ::fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
        ::dup2(pipe_fds[1], STDOUT_FILENO);
        ::dup2(pipe_fds[1], STDERR_FILENO);
        ::close(pipe_fds[0]);
        ::close(pipe_fds[1]);
        ::execv(binary.c_str(), daemon_argv.data());
        ::_exit(127);
    }

    ::close(pipe_fds[1]);
    makeNonblocking(pipe_fds[0]);

    ChildProcess child;
    child.pid = pid;
    child.output = UniqueFd(pipe_fds[0]);
    child.name = "ota_simulator";
    return child;
}

ChildProcess startTnc(const std::string& binary,
                      const std::string& grpc_target,
                      const std::string& token,
                      const std::string& station_id,
                      const std::string& callsign,
                      uint16_t port,
                      const std::string& callbook) {
    const std::string port_text = std::to_string(port);
    std::vector<std::string> arg_strings = {
        binary,           "--sim-audio",
        "--ota-host",     grpc_target,
        "--token",        token,
        "--station-id",   station_id,
        "--session-id",   "lobby",
        "--callsign",     callsign,
        "--bind",         "127.0.0.1",
        "--port",         port_text,
        "--log-level",    "info",
        "--log-category", "operator,audio,modem",
        // Hermetic: never the operator's remembered callsigns (INV-CALLBOOK-001).
        "--callbook",     callbook,
    };
    // Preserve per-station logs (mode negotiation, rate picks) to files when
    // ULTRA_TNC_TEST_LOG_DIR is set — invaluable when probing a real channel.
    if (const char* dir = std::getenv("ULTRA_TNC_TEST_LOG_DIR")) {
        arg_strings.push_back("--log-file");
        arg_strings.push_back(std::string(dir) + "/" + station_id + ".log");
    }
    std::vector<char*> tnc_argv;
    tnc_argv.reserve(arg_strings.size() + 1);
    for (auto& s : arg_strings) tnc_argv.push_back(const_cast<char*>(s.c_str()));
    tnc_argv.push_back(nullptr);

    int pipe_fds[2] = {-1, -1};
    check(::pipe(pipe_fds) == 0, "pipe failed");

    const pid_t pid = ::fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
        ::dup2(pipe_fds[1], STDOUT_FILENO);
        ::dup2(pipe_fds[1], STDERR_FILENO);
        ::close(pipe_fds[0]);
        ::close(pipe_fds[1]);
        ::execv(binary.c_str(), tnc_argv.data());
        ::_exit(127);
    }

    ::close(pipe_fds[1]);
    makeNonblocking(pipe_fds[0]);

    ChildProcess child;
    child.pid = pid;
    child.output = UniqueFd(pipe_fds[0]);
    child.name = "ultra_tnc " + callsign;
    return child;
}

ReadyBanner waitForReady(ChildProcess& child) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        child.readAvailable();
        const auto ready_pos = child.captured.find("OTASIM_SERVE_READY");
        if (ready_pos != std::string::npos) {
            const auto line_end = child.captured.find('\n', ready_pos);
            if (line_end != std::string::npos) {
                const std::string line = child.captured.substr(ready_pos, line_end - ready_pos);
                const auto grpc_target = valueFor(line, "grpc");
                check(!grpc_target.empty(), "ready banner missing grpc target");
                return {.grpc_target = grpc_target};
            }
        }

        int child_status = 0;
        const pid_t result = ::waitpid(child.pid, &child_status, WNOHANG);
        if (result == child.pid) {
            child.markReaped(child_status);
            throw std::runtime_error("daemon exited before ready:\n" + child.captured);
        }
        if (result < 0 && errno != EINTR) {
            throw std::runtime_error("waitpid failed while waiting for daemon ready");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error("timed out waiting for daemon ready:\n" + child.captured);
}

void pumpChildren(std::vector<ChildProcess*>& children) {
    for (ChildProcess* child : children) {
        if (child) {
            child->readAvailable();
        }
    }
}

void waitForOutput(ChildProcess& child,
                   const std::string& needle,
                   std::vector<ChildProcess*>& children,
                   std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        pumpChildren(children);
        if (child.captured.find(needle) != std::string::npos) {
            return;
        }

        int child_status = 0;
        const pid_t result = ::waitpid(child.pid, &child_status, WNOHANG);
        if (result == child.pid) {
            child.markReaped(child_status);
            throw std::runtime_error(child.name + " exited while waiting for '" +
                                     needle + "':\n" + child.captured);
        }
        if (result < 0 && errno != EINTR) {
            throw std::runtime_error("waitpid failed for " + child.name);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error("timed out waiting for " + child.name + " output '" +
                             needle + "':\n" + child.captured);
}

uint16_t reservePortPair() {
    for (int attempt = 0; attempt < 200; ++attempt) {
        UniqueFd first(::socket(AF_INET, SOCK_STREAM, 0));
        UniqueFd second(::socket(AF_INET, SOCK_STREAM, 0));
        check(first.fd >= 0 && second.fd >= 0, "socket failed while reserving ports");

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(0);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(first.fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            continue;
        }

        sockaddr_in bound{};
        socklen_t bound_len = sizeof(bound);
        if (::getsockname(first.fd, reinterpret_cast<sockaddr*>(&bound), &bound_len) != 0) {
            continue;
        }
        const uint16_t port = ntohs(bound.sin_port);
        if (port == 0 || port >= 65535) {
            continue;
        }

        sockaddr_in next{};
        next.sin_family = AF_INET;
        next.sin_port = htons(static_cast<uint16_t>(port + 1));
        next.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(second.fd, reinterpret_cast<sockaddr*>(&next), sizeof(next)) == 0) {
            return port;
        }
    }
    throw std::runtime_error("failed to reserve adjacent localhost TCP ports");
}

class TcpClient {
public:
    TcpClient() = default;
    ~TcpClient() { close(); }

    TcpClient(const TcpClient&) = delete;
    TcpClient& operator=(const TcpClient&) = delete;

    void connectTo(uint16_t port,
                   std::vector<ChildProcess*>& children,
                   std::chrono::seconds timeout = std::chrono::seconds(10)) {
        close();
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        check(fd_ >= 0, "TCP socket failed");
        makeNonblocking(fd_);

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            const int rc = ::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            if (rc == 0 || errno == EISCONN) {
                return;
            }
            if (errno == EINPROGRESS || errno == EALREADY || errno == ECONNREFUSED) {
                pollfd pfd{};
                pfd.fd = fd_;
                pfd.events = POLLOUT;
                (void)::poll(&pfd, 1, 50);
                int error = 0;
                socklen_t len = sizeof(error);
                if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &len) == 0) {
                    if (error == 0) {
                        return;
                    }
                    if (error != EINPROGRESS && error != EALREADY && error != ECONNREFUSED) {
                        close();
                        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
                        check(fd_ >= 0, "TCP socket retry failed");
                        makeNonblocking(fd_);
                    }
                }
                pumpChildren(children);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            throw std::runtime_error("connect failed: " + std::string(std::strerror(errno)));
        }
        throw std::runtime_error("timed out connecting to TNC port " + std::to_string(port));
    }

    void close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        rx_.clear();
    }

    void writeBytes(const std::vector<uint8_t>& bytes) {
        size_t offset = 0;
        while (offset < bytes.size()) {
            const ssize_t n = ::send(fd_,
                                     reinterpret_cast<const char*>(bytes.data() + offset),
                                     bytes.size() - offset,
                                     0);
            if (n > 0) {
                offset += static_cast<size_t>(n);
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            throw std::runtime_error("socket write failed");
        }
    }

    void writeString(const std::string& text) {
        writeBytes(std::vector<uint8_t>(text.begin(), text.end()));
    }

    std::string readUntil(char delimiter,
                          std::vector<ChildProcess*>& children,
                          std::chrono::seconds timeout = std::chrono::seconds(20)) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            const auto pos = rx_.find(delimiter);
            if (pos != std::string::npos) {
                std::string line = rx_.substr(0, pos + 1);
                rx_.erase(0, pos + 1);
                return line;
            }
            readSome(children, deadline);
        }
        throw std::runtime_error("timed out waiting for command line");
    }

    std::vector<uint8_t> readBytes(size_t count,
                                   std::vector<ChildProcess*>& children,
                                   std::chrono::seconds timeout = std::chrono::seconds(60)) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (rx_.size() >= count) {
                std::vector<uint8_t> out(rx_.begin(), rx_.begin() + static_cast<std::ptrdiff_t>(count));
                rx_.erase(0, count);
                return out;
            }
            readSome(children, deadline);
        }
        throw std::runtime_error("timed out waiting for data payload");
    }

private:
    void readSome(std::vector<ChildProcess*>& children,
                  std::chrono::steady_clock::time_point deadline) {
        pumpChildren(children);
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return;
        }
        const int wait_ms = std::min<int>(
            50,
            static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()));
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN | POLLERR | POLLHUP | POLLNVAL;
        const int rc = ::poll(&pfd, 1, wait_ms);
        if (rc <= 0) {
            return;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            throw std::runtime_error("socket closed while reading");
        }
        std::array<char, 4096> buffer{};
        const ssize_t n = ::recv(fd_, buffer.data(), buffer.size(), 0);
        if (n > 0) {
            rx_.append(buffer.data(), static_cast<size_t>(n));
            return;
        }
        if (n == 0) {
            throw std::runtime_error("socket closed");
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            throw std::runtime_error("socket read failed");
        }
    }

    int fd_ = -1;
    std::string rx_;
};

std::string command(TcpClient& client,
                    const std::string& line,
                    std::vector<ChildProcess*>& children) {
    client.writeString(line + "\r");
    return client.readUntil('\r', children);
}

void expectCommand(TcpClient& client,
                   const std::string& line,
                   const std::string& expected,
                   std::vector<ChildProcess*>& children) {
    const std::string actual = command(client, line, children);
    check(actual == expected,
          "command '" + line + "' got [" + actual + "] expected [" + expected + "]");
}

std::string waitForLineStarting(TcpClient& client,
                                const std::string& prefix,
                                std::vector<ChildProcess*>& children,
                                std::chrono::seconds timeout = std::chrono::seconds(45)) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto remaining = std::chrono::duration_cast<std::chrono::seconds>(
            deadline - std::chrono::steady_clock::now());
        const std::string line = client.readUntil(
            '\r',
            children,
            std::max(std::chrono::seconds(1), remaining));
        if (line.rfind(prefix, 0) == 0) {
            return line;
        }
    }
    throw std::runtime_error("timed out waiting for command line starting with " + prefix);
}

}  // namespace

int main(int argc, char** argv) {
    ChildProcess daemon;
    ChildProcess alice;
    ChildProcess bob;

    try {
        check(argc == 3, "usage: test_ultra_tnc_sim_audio <ota_simulator> <ultra_tnc>");
        ::signal(SIGPIPE, SIG_IGN);

        ultra::test::TempDir temp("ultra_tnc_sim_audio");
        check(temp.valid(), "failed to create temp dir");

        const auto token_path = temp.child("tokens.conf");
        {
            std::ofstream out(token_path);
            out << "alice_token:ALICE:Alice station\n";
            out << "bob_token:BOB:Bob station\n";
            out << "cap_admin:CAPADMIN:capture:admin\n";  // admin role for StartCapture
        }

        // ULTRA_TNC_TEST_CAPTURE=1 records the over-the-air exchange to per-station WAVs
        // (post-channel _rx + clean _tx, 48k f32) under a SURVIVING dir for the waterfall
        // viewer. Default /tmp/b2f_capture, override with ULTRA_TNC_TEST_CAPTURE_DIR.
        const bool capture_enabled = std::getenv("ULTRA_TNC_TEST_CAPTURE") != nullptr;
        const char* capture_dir_env = std::getenv("ULTRA_TNC_TEST_CAPTURE_DIR");
        const std::filesystem::path capture_root =
            capture_enabled
                ? std::filesystem::path(capture_dir_env ? capture_dir_env : "/tmp/b2f_capture")
                : temp.child("captures");
        if (capture_enabled) {
            std::error_code ec;
            std::filesystem::create_directories(capture_root, ec);
        }
        const std::string otasim_ctl_path =
            (std::filesystem::path(argv[1]).parent_path() / "otasim_ctl").string();

        daemon = startDaemon(argv[1], token_path, capture_root);
        const ReadyBanner ready = waitForReady(daemon);

        auto runCtl = [&](const std::string& subcmd) {
            const std::string cmd = otasim_ctl_path + " --server " + ready.grpc_target +
                                    " --token cap_admin --session lobby " + subcmd +
                                    " > /dev/null 2>&1";
            std::system(cmd.c_str());
        };

        const uint16_t alice_port = reservePortPair();
        uint16_t bob_port = reservePortPair();
        while (bob_port == alice_port || bob_port == alice_port + 1 ||
               alice_port == bob_port + 1) {
            bob_port = reservePortPair();
        }

        alice = startTnc(argv[2], ready.grpc_target, "alice_token", "alice", "ALICE", alice_port,
                         temp.child("alice_callbook.txt").string());
        bob = startTnc(argv[2], ready.grpc_target, "bob_token", "bob", "BOB", bob_port,
                       temp.child("bob_callbook.txt").string());

        std::vector<ChildProcess*> children{&daemon, &alice, &bob};
        waitForOutput(alice, "ultra_tnc listening", children, std::chrono::seconds(10));
        waitForOutput(bob, "ultra_tnc listening", children, std::chrono::seconds(10));
        waitForOutput(alice, "[otasim] Connected", children, std::chrono::seconds(10));
        waitForOutput(bob, "[otasim] Connected", children, std::chrono::seconds(10));

        if (capture_enabled) {
            runCtl("start-capture");
            std::cout << "[capture] recording started -> " << capture_root.string() << "/lobby/\n";
        }

        TcpClient alice_cmd;
        TcpClient bob_cmd;
        TcpClient alice_data;
        TcpClient bob_data;
        alice_cmd.connectTo(alice_port, children);
        bob_cmd.connectTo(bob_port, children);
        alice_data.connectTo(static_cast<uint16_t>(alice_port + 1), children);
        bob_data.connectTo(static_cast<uint16_t>(bob_port + 1), children);

        expectCommand(bob_cmd, "MYCALL BOB", "OK\r", children);
        expectCommand(bob_cmd, "LISTEN ON", "OK\r", children);
        expectCommand(alice_cmd, "MYCALL ALICE", "OK\r", children);
        expectCommand(alice_cmd, "CONNECT ALICE BOB", "OK\r", children);

        const std::string alice_connected = waitForLineStarting(alice_cmd, "CONNECTED ", children);
        const std::string bob_connected = waitForLineStarting(bob_cmd, "CONNECTED ", children);
        check(alice_connected.find("ALICE BOB") != std::string::npos,
              "alice CONNECTED line mismatch: " + alice_connected);
        check(bob_connected.find("ALICE BOB") != std::string::npos,
              "bob CONNECTED line mismatch: " + bob_connected);

        // Two mutually-exclusive transport gates (the OTASim TNC harness is wall-clock
        // paced, so we run ONE per invocation rather than chaining them on a single
        // connection — chaining burst→non-burst trips the orthogonal burst turn-flip
        // re-acquisition path, BUG-TNC-B2F-001 Issue 2, which is not what either gate
        // is measuring):
        //   default                     → one-way BULK file transfer over the burst path
        //   ULTRA_TNC_TEST_NONBURST=1    → SHORT interactive message over the non-burst path
        //   ULTRA_TNC_TEST_BURST_BIDIR=1 → BIDIRECTIONAL burst file (role-swap, BUG Issue 2)
        const bool nonburst_mode = std::getenv("ULTRA_TNC_TEST_NONBURST") != nullptr;
        const bool bidir_burst_mode = std::getenv("ULTRA_TNC_TEST_BURST_BIDIR") != nullptr;

        if (bidir_burst_mode) {
            // ===== BIDIRECTIONAL burst file (the role-swap case) =====
            // ALICE sends a bulk file, then BOB sends one back IN THE SAME SESSION. The
            // turn-flip between the two bursts is BUG-TNC-B2F-001 Issue 2: after a station
            // finishes a burst and the turn hands over, the new receiver must re-acquire the
            // new sender's full chirp+LTS anchor. The one-way arch never swaps burst roles,
            // so this is the first test that exercises it.
            constexpr size_t kBytes = 8192;
            std::vector<uint8_t> fwd(kBytes), rev(kBytes);
            for (size_t i = 0; i < kBytes; ++i) {
                fwd[i] = static_cast<uint8_t>((i * 37u + 11u) ^ (i >> 5));
                rev[i] = static_cast<uint8_t>((i * 53u + 7u) ^ (i >> 4));
            }
            std::cout << "[bidir-burst] ALICE -> BOB (" << kBytes << " B burst)\n";
            alice_data.writeBytes(fwd);
            const std::vector<uint8_t> fwd_rx =
                bob_data.readBytes(fwd.size(), children, std::chrono::seconds(240));
            check(fwd_rx == fwd, "FORWARD bidir-burst payload mismatch");
            std::cout << "[bidir-burst] forward DELIVERED ok\n";

            std::cout << "[bidir-burst] BOB -> ALICE (" << kBytes << " B burst, role-swap)\n";
            bob_data.writeBytes(rev);
            const std::vector<uint8_t> rev_rx =
                alice_data.readBytes(rev.size(), children, std::chrono::seconds(240));
            check(rev_rx == rev, "REVERSE bidir-burst payload mismatch (Issue 2: role-swap re-acquire)");
            std::cout << "[bidir-burst] reverse DELIVERED ok -- bidirectional BURST WORKS\n";
        } else if (!nonburst_mode) {
            // ===== BULK file transfer (burst path) =====
            // A multi-KB deterministic payload (> kInteractiveMaxBytes) exercises burst-group
            // transport + tone-burst GROUP_ACK/ARQ recovery across MANY groups — the former
            // 37-byte payload was a single tiny burst group with no recovery room (it timed
            // out even on a clean channel). Reproducible for exact byte verification.
            constexpr size_t kFileBytes = 8192;
            std::vector<uint8_t> payload(kFileBytes);
            for (size_t i = 0; i < kFileBytes; ++i) {
                payload[i] = static_cast<uint8_t>((i * 37u + 11u) ^ (i >> 5));
            }
            std::cout << "[burst] BULK transfer: ALICE -> BOB (" << kFileBytes
                      << " B, > kInteractiveMaxBytes)\n";
            alice_data.writeBytes(payload);
            const std::vector<uint8_t> received =
                bob_data.readBytes(payload.size(), children, std::chrono::seconds(240));
            check(received == payload,
                  "BULK burst payload mismatch over ultra_tnc --sim-audio (" +
                      std::to_string(kFileBytes) + " bytes)");
            std::cout << "[burst] BULK transfer DELIVERED ok\n";
        } else {
            // ===== SHORT interactive message (non-burst SR-ARQ path), BIDIRECTIONAL =====
            // A small message (<= kInteractiveMaxBytes) routes through sendBinary → SR-ARQ
            // z=27 short LDPC — a DIFFERENT transport + ACK mechanism than the burst path
            // (no tone-burst ACK; cumulative/selective SR-ARQ control-frame ACK). This is the
            // Winlink-B2F / chat path. Regression guard for BUG-TNC-B2F-001: the receiver used
            // to sync cleanly yet drop every non-burst DATA frame (burst-regime re-search),
            // and the responder keyed its ACK in MC-DPSK while the peer listened in OFDM.
            // The reverse leg exercises the half-duplex turn-handoff + REVERSE non-burst ACK.
            constexpr size_t kMsgBytes = 300;
            std::vector<uint8_t> msg(kMsgBytes);
            for (size_t i = 0; i < kMsgBytes; ++i) {
                msg[i] = static_cast<uint8_t>((i * 37u + 11u) ^ (i >> 5));
            }
            std::cout << "[nonburst] SHORT: ALICE -> BOB (" << kMsgBytes << " B)\n";
            alice_data.writeBytes(msg);
            const std::vector<uint8_t> msg_rx =
                bob_data.readBytes(msg.size(), children, std::chrono::seconds(120));
            check(msg_rx == msg, "FORWARD non-burst (short-path) payload mismatch");
            std::cout << "[nonburst] forward DELIVERED ok\n";

            // Reverse leg: BOB -> ALICE. Requires the turn to hand over (ALICE ISS yields).
            std::vector<uint8_t> reply(kMsgBytes);
            for (size_t i = 0; i < kMsgBytes; ++i) {
                reply[i] = static_cast<uint8_t>((i * 53u + 7u) ^ (i >> 4));
            }
            std::cout << "[nonburst] SHORT: BOB -> ALICE (" << kMsgBytes << " B)\n";
            bob_data.writeBytes(reply);
            const std::vector<uint8_t> reply_rx =
                alice_data.readBytes(reply.size(), children, std::chrono::seconds(120));
            check(reply_rx == reply, "REVERSE non-burst (short-path) payload mismatch");
            std::cout << "[nonburst] reverse DELIVERED ok -- bidirectional short-path WORKS\n";
        }

        if (capture_enabled) {
            runCtl("stop-capture");
            std::cout << "[capture] recording stopped; WAVs in " << capture_root.string()
                      << "/lobby/ (ALICE/BOB _tx_48k_f32.wav, _rx_48k_f32.wav)\n";
        }

        alice_data.close();
        bob_data.close();
        alice_cmd.close();
        bob_cmd.close();

        alice.terminateCleanly();
        bob.terminateCleanly();
        daemon.terminateCleanly();

        std::cout << "ultra_tnc OTASim client delivered "
                  << (nonburst_mode ? "bidirectional short non-burst message"
                                    : "bulk burst file")
                  << " (CRC-clean byte match) and shut down cleanly\n";
        return 0;
    } catch (const std::exception& e) {
        alice.killNow();
        bob.killNow();
        daemon.killNow();
        std::cerr << "test_ultra_tnc_sim_audio: " << e.what() << "\n";
        if (!alice.captured.empty()) {
            std::cerr << "\n[alice]\n" << alice.captured << "\n";
        }
        if (!bob.captured.empty()) {
            std::cerr << "\n[bob]\n" << bob.captured << "\n";
        }
        if (!daemon.captured.empty()) {
            std::cerr << "\n[daemon]\n" << daemon.captured << "\n";
        }
        return 1;
    }
}

#endif
