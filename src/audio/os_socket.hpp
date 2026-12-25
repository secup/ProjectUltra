#pragma once

// The system's TCP sockets under one name for each call. For .cpp files alone: it brings in the
// system's own headers.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace ultra::audio::os {

#if defined(_WIN32)
using Handle = SOCKET;
inline constexpr Handle kNoHandle = INVALID_SOCKET;
inline void closeHandle(Handle handle) {
    closesocket(handle);
}
inline bool unblock(Handle handle) {
    u_long on = 1;
    return ioctlsocket(handle, FIONBIO, &on) == 0;
}
inline bool connecting() {
    return WSAGetLastError() == WSAEWOULDBLOCK;
}
inline bool wouldBlock() {
    return WSAGetLastError() == WSAEWOULDBLOCK;
}
inline int waitOn(std::span<pollfd> on, int ms) {
    return WSAPoll(on.data(), static_cast<ULONG>(on.size()), ms);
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
inline constexpr Handle kNoHandle = -1;
inline void closeHandle(Handle handle) {
    (void)::close(handle);
}
inline bool unblock(Handle handle) {
    return fcntl(handle, F_SETFL, O_NONBLOCK) == 0;
}
inline bool connecting() {
    return errno == EINPROGRESS;
}
inline bool wouldBlock() {
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}
inline int waitOn(std::span<pollfd> on, int ms) {
    return ::poll(on.data(), static_cast<nfds_t>(on.size()), ms);
}
struct Network {
    bool up = true;
};
#endif

// A handle that is closed with its owner.
class Socket {
   public:
    Socket() = default;
    explicit Socket(Handle handle) : handle_(handle) {}
    ~Socket() { close(); }
    Socket(Socket&& other) noexcept : handle_(other.handle_) { other.handle_ = kNoHandle; }
    Socket& operator=(Socket&& other) noexcept {
        if (this == &other) return *this;
        close();
        handle_ = other.handle_;
        other.handle_ = kNoHandle;
        return *this;
    }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;

    void close() {
        if (open()) closeHandle(handle_);
        handle_ = kNoHandle;
    }
    bool open() const { return handle_ != kNoHandle; }
    Handle handle() const { return handle_; }

   private:
    Handle handle_ = kNoHandle;
};

inline bool setOption(Handle handle, int level, int option) {
    const int on = 1;
    return setsockopt(handle, level, option, reinterpret_cast<const char*>(&on), sizeof(on)) == 0;
}

// How many bytes went across, without waiting: 0 when none can now, none when the connection is
// over.
inline std::optional<std::size_t> receiveSome(Handle handle, std::span<std::uint8_t> into) {
    const auto count = ::recv(handle, reinterpret_cast<char*>(into.data()),
#if defined(_WIN32)
                              static_cast<int>(into.size()),
#else
                              into.size(),
#endif
                              0);
    if (count > 0) return static_cast<std::size_t>(count);
    if (count < 0 && wouldBlock()) return 0;
    return std::nullopt;
}
inline std::optional<std::size_t> sendSome(Handle handle, std::span<const std::uint8_t> bytes) {
#if defined(MSG_NOSIGNAL)
    constexpr int kFlags = MSG_NOSIGNAL;
#else
    constexpr int kFlags = 0;  // the system has none, or its sockets are told once (quiet)
#endif
    const auto count = ::send(handle, reinterpret_cast<const char*>(bytes.data()),
#if defined(_WIN32)
                              static_cast<int>(bytes.size()),
#else
                              bytes.size(),
#endif
                              kFlags);
    if (count >= 0) return static_cast<std::size_t>(count);
    if (wouldBlock()) return 0;
    return std::nullopt;
}
// Writing to a connection that is over is an error, and no signal that ends the program.
inline bool quiet([[maybe_unused]] Handle handle) {
#if defined(SO_NOSIGPIPE)
    return setOption(handle, SOL_SOCKET, SO_NOSIGPIPE);
#else
    return true;
#endif
}

}  // namespace ultra::audio::os
