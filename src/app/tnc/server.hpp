#pragma once

// A host's two TCP connections to its Session: commands on one port, bytes on the next
// (docs/design/app.md, The TNC). A connection is the host once it has given a command; a browser is
// none.

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "app/tnc/replies.hpp"
#include "app/tnc/session.hpp"

namespace ultra::app::tnc {

class Server {
   public:
    // Listens at `address` (IPv4) on `port` and the next one; none, and `error`, when it cannot.
    static std::unique_ptr<Server> open(const std::string& address, std::uint16_t port,
                                        Session& session, Note note, std::string& error);
    ~Server();
    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    // Waits up to `wait` for a host, and gives the session what one sent.
    void listen(std::chrono::milliseconds wait, double now);
    // Sends what the session has for it, as far as the host takes it.
    void send();

    struct Connections;

   private:
    Server(Session& session, Note note);

    void welcome();
    void hearNewcomers(double now);
    void attachData();
    bool takesData() const;
    void readData(double now);
    void readCommands();
    void dropHost(const std::string& why);

    Session& session_;
    Note note_;
    std::unique_ptr<Connections> connections_;
};

}  // namespace ultra::app::tnc
