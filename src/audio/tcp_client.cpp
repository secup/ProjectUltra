#include "audio/tcp_client.hpp"

#include <array>
#include <utility>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace ultra::audio {

namespace {

using Clock = std::chrono::steady_clock;

#if defined(_WIN32)
using Handle = SOCKET;
constexpr Handle kNoHandle = INVALID_SOCKET;
void closeHandle(Handle handle) {
    closesocket(handle);
}
bool unblock(Handle handle) {
    u_long on = 1;
    return ioctlsocket(handle, FIONBIO, &on) == 0;
}
bool wouldBlock() {
    return WSAGetLastError() == WSAEWOULDBLOCK;
}
int waitOn(pollfd& on, int ms) {
    return WSAPoll(&on, 1, ms);
}
// Winsock runs while any of these lives.
struct Network {
    Network() { up = WSAStartup(MAKEWORD(2, 2), &data) == 0; }
    ~Network() {
        if (up) WSACleanup();
    }
    Network(const Network&) = delete;
    Network& operator=(const Network&) = delete;
    WSADATA data{};
    bool up = false;
};
#else
using Handle = int;
constexpr Handle kNoHandle = -1;
void closeHandle(Handle handle) {
    (void)::close(handle);
}
bool unblock(Handle handle) {
    return fcntl(handle, F_SETFL, O_NONBLOCK) == 0;
}
bool wouldBlock() {
    return errno == EINPROGRESS;
}
int waitOn(pollfd& on, int ms) {
    return ::poll(&on, 1, ms);
}
struct Network {
    bool up = true;
};
#endif

// Waits until `handle` is connected or refused, no later than `until`.
bool settled(Handle handle, Clock::time_point until) {
    const auto left =
        std::chrono::duration_cast<std::chrono::milliseconds>(until - Clock::now()).count();
    pollfd on{};
    on.fd = handle;
    on.events = POLLOUT;
    return left > 0 && waitOn(on, static_cast<int>(left)) == 1 && (on.revents & POLLOUT) != 0;
}

bool connected(Handle handle, const addrinfo& to, Clock::time_point until) {
    if (!unblock(handle)) return false;
    if (::connect(handle, to.ai_addr, static_cast<socklen_t>(to.ai_addrlen)) == 0) return true;
    if (!wouldBlock() || !settled(handle, until)) return false;
    int failed = 0;
    socklen_t size = sizeof(failed);
    return getsockopt(handle, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&failed), &size) == 0 &&
           failed == 0;
}

}  // namespace

struct TcpClient::Socket {
    Socket() = default;
    ~Socket() {
        if (handle != kNoHandle) closeHandle(handle);
    }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    Network network;
    Handle handle = kNoHandle;
};

struct TcpClient::Addresses {
    Addresses() = default;
    ~Addresses() {
        if (first != nullptr) freeaddrinfo(first);
    }
    Addresses(const Addresses&) = delete;
    Addresses& operator=(const Addresses&) = delete;
    Network network;
    addrinfo* first = nullptr;
    std::string name;
};

std::shared_ptr<const TcpClient::Addresses> TcpClient::find(const std::string& host,
                                                            std::uint16_t port,
                                                            std::string& error) {
    const std::string service = std::to_string(port);
    addrinfo wanted{};
    wanted.ai_family = AF_UNSPEC;
    wanted.ai_socktype = SOCK_STREAM;
    auto found = std::make_shared<Addresses>();
    found->name = host + ":" + service;
    if (found->network.up &&
        getaddrinfo(host.c_str(), service.c_str(), &wanted, &found->first) == 0)
        return found;
    error = "host not found: " + host;
    return nullptr;
}

std::unique_ptr<TcpClient> TcpClient::connect(const Addresses& to, std::chrono::milliseconds limit,
                                              std::string& error) {
    const auto until = Clock::now() + limit;
    auto socket = std::make_unique<Socket>();
    for (const addrinfo* at = to.first; at != nullptr; at = at->ai_next) {
        const Handle handle = ::socket(at->ai_family, at->ai_socktype, at->ai_protocol);
        if (handle == kNoHandle) continue;
        if (connected(handle, *at, until)) {
            socket->handle = handle;
            return std::unique_ptr<TcpClient>(new TcpClient(std::move(socket)));
        }
        closeHandle(handle);
    }
    error = "no response from " + to.name;
    return nullptr;
}

TcpClient::TcpClient(std::unique_ptr<Socket> socket) : socket_(std::move(socket)) {}
TcpClient::~TcpClient() = default;

std::string TcpClient::address() const {
    sockaddr_storage peer{};
    socklen_t size = sizeof(peer);
    std::array<char, NI_MAXHOST> host{};
    if (getpeername(socket_->handle, reinterpret_cast<sockaddr*>(&peer), &size) != 0 ||
        getnameinfo(reinterpret_cast<const sockaddr*>(&peer), size, host.data(),
                    static_cast<socklen_t>(host.size()), nullptr, 0, NI_NUMERICHOST) != 0)
        return {};
    return host.data();
}

}  // namespace ultra::audio
