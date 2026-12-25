// The two TCP connections, on this computer's own address: who is the host, and what it may do to
// the station by reading, writing or leaving badly.

#include <cstdint>
#include <span>
#include <string>

#include "check.hpp"
#include "served.hpp"

namespace ultra::app::tnc {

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
    Client first_data(on.dataPort());
    CHECK(!on.runUntil(0.5, [] { return false; }));
    Client second(on.port);
    second.write("BUFFER\r");
    CHECK(on.tells(second, "BUFFER 0\r") && !second.over);
    CHECK(on.ends(first) && on.ends(first_data));
    CHECK(on.pair.on.a.answering() == session::Answering::Off);
}

ULTRA_TEST(aDataConnectionWaitsForItsHost) {
    Served on;
    Client data(on.dataPort());
    on.passes(1.0);
    data.read();
    CHECK(!data.over);
    Client host(on.port);
    host.write("VERSION\r");
    CHECK(on.tells(host, "VERSION "));
    host.socket.close();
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
    Client data(on.dataPort());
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
