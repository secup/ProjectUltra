// The two TCP connections, on this computer's own address: who is the host, and what it may do to
// the station by reading, writing or leaving badly.

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <utility>

#include "app/tnc/server.hpp"
#include "audio/os_socket.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "open_server.hpp"

namespace ultra::app::tnc {

namespace {

namespace os = audio::os;

// A host program's end of one connection.
struct Client {
    os::Network network;
    os::Socket socket;
    std::string got;
    bool over = false;

    explicit Client(std::uint16_t port) : socket(::socket(AF_INET, SOCK_STREAM, 0)) {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(port);
        CHECK(inet_pton(AF_INET, "127.0.0.1", &to.sin_addr) == 1);
        CHECK(::connect(socket.handle(), reinterpret_cast<const sockaddr*>(&to), sizeof(to)) == 0);
        CHECK(os::unblock(socket.handle()) && os::quiet(socket.handle()));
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
};

struct Served {
    HostPair pair;
    Session& session = pair.alpha.session;
    std::uint16_t port = 0;
    std::unique_ptr<Server> server;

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

}  // namespace

ULTRA_TEST(aTakenPortIsRefusedInPlainWords) {
    Served on;
    std::string error;
    CHECK(!Server::open("127.0.0.1", on.port, on.session, [](const std::string&) {}, error));
    CHECK(error.find("port " + std::to_string(on.port)) != std::string::npos);
    CHECK(!Server::open("203.0.113.1", on.port, on.session, [](const std::string&) {}, error));
}

ULTRA_TEST(aSecondHostTakesThePlaceOfTheFirst) {
    Served on;
    Client first(on.port);
    first.write("LISTEN ON\rVERSION\r");
    CHECK(on.tells(first, "VERSION ") && first.got.starts_with("OK\r"));
    Client first_data(static_cast<std::uint16_t>(on.port + 1));
    CHECK(!on.runUntil(0.5, [] { return false; }));
    Client second(on.port);
    CHECK(on.ends(first) && on.ends(first_data));
    second.write("BUFFER\r");
    CHECK(on.tells(second, "BUFFER 0\r") && !second.over);
    CHECK(on.pair.on.a.answering() == session::Answering::Off);
}

ULTRA_TEST(aDataConnectionWithoutAHostIsClosed) {
    Served on;
    Client data(static_cast<std::uint16_t>(on.port + 1));
    CHECK(on.ends(data));
}

ULTRA_TEST(anEndlessLineAndAFloodCostNoMoreThanTheirAnswers) {
    Served on;
    Client host(on.port);
    const Bytes endless(100'000, std::uint8_t{'x'});
    std::size_t sent = 0;
    CHECK(on.runUntil(100.0, [&] {
        sent += host.write(std::span(endless).subspan(sent));
        return sent == endless.size();
    }));
    host.write("\rBUFFER\r");
    CHECK(on.tells(host, "BUFFER 0\r") && host.got == "WRONG\rBUFFER 0\r");
    // Half a command, and the host is gone: nothing is left of it for the next.
    host.write("VERS");
    host.socket.close();
    Client next(on.port);
    next.write("ION\rBUFFER\r");
    CHECK(on.tells(next, "BUFFER 0\r") && next.got == "WRONG\rBUFFER 0\r");
}

ULTRA_TEST(bytesWrittenJustBeforeADisconnectStillGo) {
    Served on;
    on.pair.bravo.send("LISTEN ON");
    Client host(on.port);
    host.write("CONNECT ALPHA BRAVO\r");
    CHECK(on.tells(host, "OK\r"));
    Client data(static_cast<std::uint16_t>(on.port + 1));
    CHECK(on.tells(host, "CONNECTED ALPHA BRAVO 2300\r"));
    // More than the station takes at once: the rest waits in the connection.
    const Bytes bytes = incompressible(70'000);
    std::size_t sent = 0;
    CHECK(on.runUntil(600.0, [&] {
        sent += data.write(std::span(bytes).subspan(sent));
        return sent == bytes.size();
    }));
    host.write("DISCONNECT\r");
    CHECK(on.tells(host, "DISCONNECTED\r", 1200.0));
    CHECK(on.pair.bravo.data == bytes);
    data.read();
    CHECK(!data.over);  // it stands through the calls
    host.write("BUFFER\r");
    host.got.clear();
    CHECK(on.tells(host, "BUFFER 0\r"));
}

ULTRA_TEST(aHostThatLeavesItsCallEndsIt) {
    Served on;
    on.pair.bravo.send("LISTEN ON");
    Client host(on.port);
    host.write("CONNECT ALPHA BRAVO\r");
    CHECK(on.tells(host, "CONNECTED ALPHA BRAVO 2300\r"));
    host.socket.close();
    CHECK(on.runUntil(300.0, [&] { return on.pair.bravo.told("DISCONNECTED") == 1; }));
}

}  // namespace ultra::app::tnc
