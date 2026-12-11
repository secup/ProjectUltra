#if defined(_WIN32)

#include <iostream>

int main() {
    std::cout << "ultra_gui OTASim client test skipped on Windows\n";
    return 0;
}

#else

#include "otasim_client/ota_audio_backend.hpp"
#include "helpers/temp_dir.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

namespace otasim_client = ultra::otasim_client;

#ifndef PROJECT_SOURCE_DIR
#define PROJECT_SOURCE_DIR "."
#endif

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
    bool reaped = false;
    int status = 0;

    void markReaped(int child_status) {
        status = child_status;
        reaped = true;
        pid = -1;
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
            throw std::runtime_error("daemon exited before SIGTERM");
        }
        if (::kill(pid, SIGTERM) != 0) {
            throw std::runtime_error("failed to send SIGTERM");
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
        while (std::chrono::steady_clock::now() < deadline) {
            int child_status = 0;
            const pid_t result = ::waitpid(pid, &child_status, WNOHANG);
            if (result == pid) {
                markReaped(child_status);
                if (WIFEXITED(child_status) && WEXITSTATUS(child_status) == 0) {
                    return;
                }
                throw std::runtime_error("daemon did not exit 0 after SIGTERM");
            }
            if (result < 0 && errno != EINTR) {
                throw std::runtime_error("waitpid failed during SIGTERM shutdown");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        killNow();
        throw std::runtime_error("daemon did not exit before SIGTERM timeout");
    }
};

struct ReadyBanner {
    std::string grpc_target;
    std::string output;
};

void check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string readSourceFile(const std::filesystem::path& relative_path) {
    const auto path = std::filesystem::path(PROJECT_SOURCE_DIR) / relative_path;
    std::ifstream in(path);
    check(in.good(), "failed to open source file: " + path.string());
    return std::string(std::istreambuf_iterator<char>(in),
                       std::istreambuf_iterator<char>());
}

void checkSourceContains(const std::string& source,
                         const std::string& snippet,
                         const std::string& message) {
    check(source.find(snippet) != std::string::npos, message);
}

void checkGuiHarqWiring() {
    // The guard checks: (1) each frontend enables the HARQ default + forwards the
    // soft-combine buffer, (2) each frontend invokes the shared modem<->protocol
    // binding (modem_protocol_binding.hpp).
    const auto gui_app = readSourceFile("src/gui/app.cpp");
    checkSourceContains(gui_app,
                        "protocol_.setSoftCombiningHARQ(true);",
                        "GUI protocol HARQ production default is not enabled");
    checkSourceContains(gui_app,
                        "modem_.setSoftCombineBuffer(protocol_.softCombineBuffer());",
                        "GUI modem decoder is not wired to protocol HARQ buffer");
    checkSourceContains(gui_app,
                        "station_.install(",
                        "GUI does not run the shared StationCore");

    const auto modem_engine = readSourceFile("src/gui/modem/modem_engine.cpp");
    // Every receive decoder (the dual-listen second decoder included) gets the buffer.
    checkSourceContains(modem_engine,
                        "forEachRxDecoder([&](StreamingDecoder* d) { d->setSoftCombineBuffer(buffer); });",
                        "ModemEngine does not forward the HARQ buffer to its StreamingDecoders");

    // The TNC front end: its main (tools/ultra_tnc.cpp) and its station (src/tnc/tnc_station.hpp,
    // moved there 2026-12-10).
    const auto ultra_tnc =
        readSourceFile("tools/ultra_tnc.cpp") + "\n" + readSourceFile("src/tnc/tnc_station.hpp");
    checkSourceContains(ultra_tnc,
                        "engine_.setSoftCombiningHARQ(true);",
                        "ultra_tnc HARQ production default is not enabled");
    checkSourceContains(ultra_tnc,
                        "modem_.setSoftCombineBuffer(engine_.softCombineBuffer());",
                        "ultra_tnc modem decoder is not wired to protocol HARQ buffer");
    checkSourceContains(ultra_tnc,
                        "station_.install(",
                        "ultra_tnc does not run the shared StationCore");

    // StationCore (gui/modem/station_core.hpp) owns the modem<->protocol binding and every
    // protocol->modem callback: no front end registers one of its own (each copy drifted:
    // BUG-TNC-PHY-MASK-NOT-WIRED, BUG-TNC-STATION-DRIFT).
    const auto station_core = readSourceFile("src/gui/modem/station_core.cpp");
    checkSourceContains(station_core,
                        "wireModemToProtocol(modem_, protocol_",
                        "StationCore does not invoke the shared modem<->protocol binding");
    for (const char* owned : {"setTxDataCallback(", "setTransmitBurstCallback(",
                              "setTransmitToneBurstAckCallback(", "setDataModeChangedCallback(",
                              "setModeNegotiatedCallback(", "setConnectWaveformChangedCallback(",
                              "setHandshakeConfirmedCallback(", "setDisconnectTeardownCallback(",
                              "setOutboundCallStartCallback(",
                              "setStationConnectionChangedCallback(", "setChannelBusyQuery(",
                              "setTxActiveProvider(", "setLocalCloseCallback("}) {
        checkSourceContains(station_core, std::string("protocol_.") + owned,
                            std::string("StationCore does not register ") + owned);
        check(gui_app.find(std::string("protocol_.") + owned) == std::string::npos &&
                  ultra_tnc.find(std::string("engine_.") + owned) == std::string::npos,
              std::string("a front end registers its own ") + owned + " (StationCore owns it)");
    }
    // INV-CLOSE-GRACE-CALL-001: the close grace's idle receiver and the call gate that ends the grace
    // are StationCore's, so the GUI and the TNC answer a CONNECT in the grace alike.
    for (const char* owned : {"setCloseGraceCallGate(", "setCloseGraceReceive("}) {
        checkSourceContains(station_core, std::string("modem_.") + owned,
                            std::string("StationCore does not drive ") + owned);
        check(gui_app.find(owned) == std::string::npos && ultra_tnc.find(owned) == std::string::npos,
              std::string("a front end drives its own ") + owned + " (StationCore owns it)");
    }

    // BUG-TNC-PHY-MASK-NOT-WIRED: PHY_MASK_V1 changes the OFDM bit order on the air, so the
    // carrier-LDPC interleaver must follow it in EVERY front end: the shared binding owns it and
    // no front end registers its own (the GUI alone did; GUI<->TNC OFDM data never decoded).
    const auto binding = readSourceFile("src/gui/modem/modem_protocol_binding.hpp");
    checkSourceContains(binding,
                        "protocol.setPhyMaskV1NegotiatedCallback(",
                        "the shared binding does not follow PHY_MASK_V1 negotiation");
    checkSourceContains(binding,
                        "modem.setCarrierLdpcInterleaver(enabled)",
                        "the shared binding does not switch the carrier-LDPC interleaver");
    check(gui_app.find("setPhyMaskV1NegotiatedCallback(") == std::string::npos &&
              ultra_tnc.find("setPhyMaskV1NegotiatedCallback(") == std::string::npos,
          "a front end registers its own PHY_MASK_V1 callback (the shared binding owns it)");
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
    int pipe_fds[2] = {-1, -1};
    check(::pipe(pipe_fds) == 0, "pipe failed");

    const pid_t pid = ::fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
        ::dup2(pipe_fds[1], STDOUT_FILENO);
        ::dup2(pipe_fds[1], STDERR_FILENO);
        ::close(pipe_fds[0]);
        ::close(pipe_fds[1]);
        ::execl(binary.c_str(),
                binary.c_str(),
                "serve",
                "--bind", "127.0.0.1:0",
                "--udp-bind", "127.0.0.1:0",
                "--tokens", token_path.c_str(),
                "--captures-root", capture_root.c_str(),
                "--lobby-channel", "passthrough",
                "--shutdown-deadline-sec", "2",
                nullptr);
        ::_exit(127);
    }

    ::close(pipe_fds[1]);
    const int flags = ::fcntl(pipe_fds[0], F_GETFL, 0);
    check(flags >= 0, "fcntl get failed");
    check(::fcntl(pipe_fds[0], F_SETFL, flags | O_NONBLOCK) == 0, "fcntl set failed");

    ChildProcess child;
    child.pid = pid;
    child.output = UniqueFd(pipe_fds[0]);
    return child;
}

ReadyBanner waitForReady(ChildProcess& child) {
    std::string output;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        std::array<char, 1024> buffer{};
        const ssize_t n = ::read(child.output.fd, buffer.data(), buffer.size());
        if (n > 0) {
            output.append(buffer.data(), static_cast<size_t>(n));
            const auto ready_pos = output.find("OTASIM_SERVE_READY");
            if (ready_pos != std::string::npos) {
                const auto line_end = output.find('\n', ready_pos);
                if (line_end != std::string::npos) {
                    const std::string line = output.substr(ready_pos, line_end - ready_pos);
                    const auto grpc_target = valueFor(line, "grpc");
                    check(!grpc_target.empty(), "ready banner missing grpc target");
                    return {.grpc_target = grpc_target, .output = output};
                }
            }
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            throw std::runtime_error("failed to read daemon output");
        }

        int child_status = 0;
        const pid_t result = ::waitpid(child.pid, &child_status, WNOHANG);
        if (result == child.pid) {
            child.markReaped(child_status);
            throw std::runtime_error("daemon exited before ready: " + output);
        }
        if (result < 0 && errno != EINTR) {
            throw std::runtime_error("waitpid failed while waiting for ready");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error("timed out waiting for daemon ready: " + output);
}

bool containsSamples(const std::vector<float>& haystack, const std::vector<float>& needle) {
    if (needle.empty() || haystack.size() < needle.size()) {
        return false;
    }
    return std::search(haystack.begin(), haystack.end(), needle.begin(), needle.end()) != haystack.end();
}

std::chrono::milliseconds waitForSamples(otasim_client::OtaAudioBackend& backend,
                                         const std::vector<float>& expected,
                                         std::chrono::milliseconds timeout) {
    std::vector<float> received;
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        auto chunk = backend.getRxSamples(2048);
        received.insert(received.end(), chunk.begin(), chunk.end());
        if (containsSamples(received, expected)) {
            return std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start);
        }
        if (chunk.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    throw std::runtime_error("timed out waiting for passthrough audio");
}

std::vector<float> latencyPayload(size_t samples) {
    std::vector<float> out(samples);
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<float>((i % 251) + 1) * 0.001f;
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    ChildProcess child;
    try {
        check(argc == 2, "usage: test_ultra_gui_ota_client <ota_simulator>");
        checkGuiHarqWiring();

        ultra::test::TempDir temp("ultra_gui_ota_client");
        check(temp.valid(), "failed to create temp dir");

        const auto token_path = temp.child("tokens.conf");
        {
            std::ofstream out(token_path);
            out << "alice_token:ALICE:Alice station\n";
            out << "bob_token:BOB:Bob station\n";
        }

        child = startDaemon(argv[1], token_path, temp.child("captures"));
        const ReadyBanner ready = waitForReady(child);

        otasim_client::OtaAudioBackend alice;
        otasim_client::OtaAudioBackend bob;
        std::string error;
        check(alice.start({.grpc_target = ready.grpc_target,
                           .token = "alice_token",
                           .station_id = "alice",
                           .session_id = "lobby"},
                          &error),
              "alice backend start failed: " + error);
        check(bob.start({.grpc_target = ready.grpc_target,
                         .token = "bob_token",
                         .station_id = "bob",
                         .session_id = "lobby"},
                        &error),
              "bob backend start failed: " + error);
        check(alice.waitForConnected(std::chrono::seconds(5)),
              "alice backend did not connect: " + alice.status().text);
        check(bob.waitForConnected(std::chrono::seconds(5)),
              "bob backend did not connect: " + bob.status().text);

        const std::vector<float> tx{0.125f, -0.25f, 0.5f, -0.75f,
                                    0.875f, -1.0f, 0.375f, -0.625f};
        check(alice.queueTxSamples(tx, &error), "alice TX failed: " + error);
        (void)waitForSamples(bob, tx, std::chrono::seconds(5));

        std::this_thread::sleep_for(std::chrono::seconds(5));
        const size_t idle_buffer = bob.getRxBufferSize();
        check(idle_buffer <= 26000,
              "bob exceeded soundcard-like rx buffer cap: " + std::to_string(idle_buffer));

        const std::vector<float> latency_tx = latencyPayload(4096);
        check(alice.queueTxSamples(latency_tx, &error), "alice latency TX failed: " + error);
        const auto latency = waitForSamples(bob, latency_tx, std::chrono::seconds(2));
        check(latency < std::chrono::milliseconds(150),
              "OTASim localhost audio latency too high: " +
                  std::to_string(latency.count()) + " ms");

        alice.close();
        bob.close();
        check(alice.status().state == otasim_client::OtaAudioConnectionState::Disconnected,
              "alice did not close cleanly");
        check(bob.status().state == otasim_client::OtaAudioConnectionState::Disconnected,
              "bob did not close cleanly");

        child.terminateCleanly();
        std::cout << "ultra_gui OTASim audio backend passed passthrough and close checks\n";
        return 0;
    } catch (const std::exception& e) {
        child.killNow();
        std::cerr << "test_ultra_gui_ota_client: " << e.what() << "\n";
        return 1;
    }
}

#endif
