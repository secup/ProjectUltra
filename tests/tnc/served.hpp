#pragma once

// A station behind the TNC's two TCP ports, and a host program's end of a connection to them.

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

#include "app/tnc/server.hpp"
#include "audio/os_socket.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "open_server.hpp"

namespace ultra::app::tnc {

namespace os = audio::os;

// A host program's end of one connection.
struct Client {
    os::Network network;
    os::Socket socket;
    std::string got;
    bool over = false;

    explicit Client(std::uint16_t port) : socket(::socket(AF_INET, SOCK_STREAM, 0)) {
        const sockaddr_in to = at(port);
        CHECK(::connect(socket.handle(), reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);
        CHECK(os::unblock(socket.handle()) && os::quiet(socket.handle()));
    }
    static bool reaches(std::uint16_t port) {
        [[maybe_unused]] const os::Network network;
        const os::Socket trial(::socket(AF_INET, SOCK_STREAM, 0));
        const sockaddr_in to = at(port);
        return ::connect(trial.handle(), reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0;
    }
    std::size_t write(std::span<const std::uint8_t> bytes) {
        return os::sendSome(socket.handle(), bytes).value_or(0);
    }
    void write(const std::string& text) { CHECK(write(bytesOf(text)) == text.size()); }
    void read() {
        std::array<std::uint8_t, 4096> block{};
        while (!over) {
            const auto count = os::receiveSome(socket.handle(), block);
            over = !count;
            if (!count || *count == 0) return;
            got.append(block.begin(), block.begin() + static_cast<std::ptrdiff_t>(*count));
        }
    }

   private:
    static sockaddr_in at(std::uint16_t port) {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(port);
        CHECK(inet_pton(AF_INET, "127.0.0.1", &to.sin_addr) == 1);
        return to;
    }
};

struct Served {
    HostPair pair;
    Session& session = pair.alpha.session;
    std::uint16_t port = 0;
    std::unique_ptr<Server> server;
    std::uint16_t dataPort() const { return static_cast<std::uint16_t>(port + 1); }

    Served() {
        session.hostLeft();  // the pair's own
        server = openServer(session, [](const std::string&) {}, 42000, port);
        CHECK(server != nullptr);
    }
    template <typename Done>
    bool runUntil(double seconds, Done done) {
        return pair.on.runUntil(seconds, [&] {
            server->listen(std::chrono::milliseconds(1), pair.now());
            session.update(pair.now());
            server->send();
            pair.bravo.look(pair.now());
            return done();
        });
    }
    void passes(double seconds) {
        CHECK(!runUntil(seconds, [] { return false; }));
    }
    // Until the host has `text`.
    bool tells(Client& client, const std::string& text, double seconds = 100.0) {
        return runUntil(seconds, [&] {
            client.read();
            return client.got.find(text) != std::string::npos;
        });
    }
    bool ends(Client& client) {
        return runUntil(100.0, [&] {
            client.read();
            return client.over;
        });
    }
};

}  // namespace ultra::app::tnc
