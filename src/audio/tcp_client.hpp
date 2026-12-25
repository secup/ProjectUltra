#pragma once

// One TCP connection exchanging lines of text, every wait on it bounded: rigctld's transport.

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace ultra::audio {

class TcpClient {
   public:
    // Where a host's port answers. Looked up once: the system's look-up takes as long as it likes.
    struct Addresses;
    static std::shared_ptr<const Addresses> find(const std::string& host, std::uint16_t port,
                                                 std::string& error);
    // Connects within `limit`; none, and `error`, when it cannot.
    static std::unique_ptr<TcpClient> connect(const Addresses& to, std::chrono::milliseconds limit,
                                              std::string& error);
    ~TcpClient();
    TcpClient(const TcpClient&) = delete;
    TcpClient& operator=(const TcpClient&) = delete;

    // Sends `line` and returns the answer's first line, without its end; none when either fails
    // or `limit` passes. The connection is then of no more use: a late answer would be taken for
    // the next one's.
    std::optional<std::string> ask(const std::string& line, std::chrono::milliseconds limit);

    // The peer's numeric address: what reaches it again with no look-up.
    std::string address() const;

    struct Socket;

   private:
    explicit TcpClient(std::unique_ptr<Socket> socket);
    std::unique_ptr<Socket> socket_;
};

}  // namespace ultra::audio
