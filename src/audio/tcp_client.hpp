#pragma once

// One TCP connection exchanging lines of text, every wait bounded: rigctld's transport.

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace ultra::audio {

class TcpClient {
   public:
    // Connects within `limit`; none, and `error`, when it cannot.
    static std::unique_ptr<TcpClient> connect(const std::string& host, std::uint16_t port,
                                              std::chrono::milliseconds limit, std::string& error);
    ~TcpClient();
    TcpClient(const TcpClient&) = delete;
    TcpClient& operator=(const TcpClient&) = delete;

    // Sends `line` and returns the answer's first line, without its end; none when either fails
    // or `limit` passes. The connection is then of no more use: a late answer would be taken for
    // the next one's.
    std::optional<std::string> ask(const std::string& line, std::chrono::milliseconds limit);

    struct Socket;

   private:
    explicit TcpClient(std::unique_ptr<Socket> socket);
    std::unique_ptr<Socket> socket_;
};

}  // namespace ultra::audio
