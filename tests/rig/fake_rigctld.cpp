#include "rig/fake_rigctld.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "check.hpp"

namespace ultra::rig {

namespace {

#if defined(_WIN32)
using Handle = SOCKET;
using Length = int;
int waitOn(pollfd& on, int ms) {
    return WSAPoll(&on, 1, ms);
}
void closeHandle(Handle handle) {
    closesocket(handle);
}
#else
using Handle = int;
using Length = std::size_t;
int waitOn(pollfd& on, int ms) {
    return ::poll(&on, 1, ms);
}
void closeHandle(Handle handle) {
    (void)::close(handle);
}
#endif

constexpr const char* kDone = "RPRT 0\n";
constexpr int kLookMs = 10;  // how soon the thread sees that it is to stop

bool readable(Handle handle) {
    pollfd on{};
    on.fd = handle;
    on.events = POLLIN;
    return waitOn(on, kLookMs) > 0;
}

// What rigctld says of its radio when a client opens: no bands, filters or levels, which Hamlib
// takes as they come, and PTT, frequency, mode and VFO commands.
constexpr const char* kState =
    "1\n2\n0\n"
    "0 0 0 0 0 0 0\n0 0 0 0 0 0 0\n0 0\n0 0\n"
    "0\n0\n0\n0\n0\n0\n"
    "0x0\n0x0\n0x0\n0x0\n0x0\n0x0\n"
    "vfo_ops=0x0\nptt_type=0x1\ntargetable_vfo=0x0\nhas_set_vfo=1\nhas_get_vfo=1\n"
    "has_set_freq=1\nhas_get_freq=1\ntimeout=0\ndone\n";

}  // namespace

struct FakeRigctld::Net {
#if defined(_WIN32)
    Net() { (void)WSAStartup(MAKEWORD(2, 2), &data); }
    ~Net() {
        closeHandle(listener);
        WSACleanup();
    }
    WSADATA data{};
#else
    Net() = default;
    ~Net() { closeHandle(listener); }
#endif
    Net(const Net&) = delete;
    Net& operator=(const Net&) = delete;
    Handle listener{};
};

FakeRigctld::FakeRigctld(std::uint16_t port) : net_(std::make_unique<Net>()) {
    net_->listener = ::socket(AF_INET, SOCK_STREAM, 0);
    const int on = 1;
    (void)setsockopt(net_->listener, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&on),
                     sizeof(on));
    sockaddr_in at{};
    at.sin_family = AF_INET;
    at.sin_port = htons(port);
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(at);
    CHECK(::bind(net_->listener, reinterpret_cast<const sockaddr*>(&at), size) == 0 &&
          ::listen(net_->listener, 8) == 0 &&
          getsockname(net_->listener, reinterpret_cast<sockaddr*>(&at), &size) == 0);
    port_ = ntohs(at.sin_port);
    thread_ = std::thread([this] { run(); });
}

FakeRigctld::~FakeRigctld() {
    stop_ = true;
    thread_.join();
}

void FakeRigctld::run() {
    while (!stop_) {
        if (!readable(net_->listener)) continue;
        const Handle client = ::accept(net_->listener, nullptr, nullptr);
        serve(static_cast<std::intptr_t>(client));
        closeHandle(client);
    }
}

void FakeRigctld::serve(std::intptr_t client) {
    const auto handle = static_cast<Handle>(client);
    std::string line;
    while (!stop_) {
        if (!readable(handle)) continue;
        char one = '\0';
        if (::recv(handle, &one, 1, 0) != 1) return;
        if (one != '\n') {
            line.push_back(one);
            continue;
        }
        const bool mute = silent || (hangs_keyed && keyed && line == "t");
        {
            const std::scoped_lock lock(asked_mutex_);
            asked_.push_back({line, !mute});
        }
        if (mute) {
            line.clear();
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
        const std::string answer = answerTo(line);
        line.clear();
        if (answer.empty()) return;
        (void)::send(handle, answer.data(), static_cast<Length>(answer.size()), 0);
    }
}

std::vector<FakeRigctld::Asked> FakeRigctld::takeAsked() {
    const std::scoped_lock lock(asked_mutex_);
    return std::exchange(asked_, {});
}

std::string FakeRigctld::answerTo(const std::string& line) {
    if (line == "\\chk_vfo") return "0\n";
    if (line == "\\dump_state") {
        ++openings;
        return kState;
    }
    if (line == "\\get_lock_mode" && knows_lock) return mode_locked ? "1\nRPRT 0\n" : "0\nRPRT 0\n";
    if (line.starts_with("q")) return {};
    if (line.starts_with("T")) {
        const int asked = line.back() - '0';
        const bool key = asked != 0;
        ++key_commands;
        if (asked > 1 && !knows_inputs) return "RPRT -1\n";
        if (key && refuses_key) return "RPRT -9\n";
        if (keyed && !key) released_ = std::chrono::steady_clock::now();
        keyed = key;
        if (key && sticks_at_key) stuck = true;
        ptt = asked;
        return key && dies_at_key ? std::string() : kDone;
    }
    ptt_reads += line == "t" ? 1 : 0;
    reads += line == "f" || line == "m" || line == "t";
    if (line == "t") {
        const bool lingers = std::chrono::steady_clock::now() - released_ <
                             std::chrono::milliseconds(lingers_ms.load());
        const bool late = keyed && follows_late > 0;
        if (late) --follows_late;
        return (keyed && !muted && !late) || stuck || lingers ? "1\n" : "0\n";
    }
    if (line == "f") return std::to_string(hz.load()) + "\n";
    if (line == "m" && !tells_mode) return "RPRT -11\n";
    if (line == "m") return std::string(lsb ? "LSB" : "USB") + "\n2400\n";
    if (line == "v") return "VFOA\n";
    if (line.starts_with("s")) return "0\nVFOA\n";
    if (line.starts_with("F ")) {
        hz = static_cast<std::int64_t>(std::stod(line.substr(2)));
        return kDone;
    }
    if (line.starts_with("M ")) {
        lsb = line.find("LSB") != std::string::npos;
        return kDone;
    }
    return "RPRT -11\n";
}

}  // namespace ultra::rig
