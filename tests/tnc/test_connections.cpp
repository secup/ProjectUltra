// Which connection is the host's, and which bytes are of which call.

#include <cstddef>
#include <memory>
#include <string>

#include "check.hpp"
#include "served.hpp"

namespace ultra::app::tnc {

namespace {

constexpr const char* kPage =
    " / HTTP/1.1\r\nHost: 127.0.0.1:8300\r\nContent-Type: text/plain\r\n\r\nx\r"
    "CONNECT ALPHA BRAVO\r";

// BRAVO calls the host's station.
void callHost(Served& on, Client& host) {
    host.got.clear();
    on.pair.bravo.send("CONNECT BRAVO ALPHA");
    CHECK(on.tells(host, "CONNECTED BRAVO ALPHA 2300\r", 200.0));
    CHECK(on.runUntil(60.0, [&] { return on.pair.bravo.told("CONNECTED BRAVO ALPHA 2300") == 1; }));
}

}  // namespace

ULTRA_TEST(bytesOfOneCallNeverGoInTheNext) {
    Served on;
    Client host(on.port);
    host.write("LISTEN ON\r");
    CHECK(on.tells(host, "OK\r"));
    callHost(on, host);
    on.pair.bravo.session.data(bytesOf("the first call's"), on.pair.now());
    on.pair.bravo.send("DISCONNECT");
    CHECK(on.tells(host, "\rDISCONNECTED\r", 200.0));
    on.passes(30.0);
    on.pair.bravo.forget();
    callHost(on, host);
    Client data(on.dataPort());
    on.passes(2.0);
    data.read();
    CHECK(data.got.empty());
    on.pair.bravo.session.data(bytesOf("the second's"), on.pair.now());
    CHECK(on.tells(data, "the second's", 200.0) && data.got == "the second's");
}

ULTRA_TEST(bytesWaitForTheDataConnectionOfTheirCall) {
    Served on;
    Client host(on.port);
    host.write("LISTEN ON\r");
    CHECK(on.tells(host, "OK\r"));
    callHost(on, host);
    on.pair.bravo.session.data(bytesOf("early"), on.pair.now());
    on.passes(30.0);
    Client data(on.dataPort());
    CHECK(on.tells(data, "early"));
}

ULTRA_TEST(aWebPageIsNoHost) {
    Served on;
    Client host(on.port);
    host.write("VERSION\r");
    CHECK(on.tells(host, "VERSION "));
    for (const char* method : {"POST", "GET", "OPTIONS"}) {
        Client page(on.port);
        page.write(std::string(method) + kPage);
        CHECK(on.ends(page) && page.got.empty());
    }
    // A request line longer than any command, and one cut in two.
    Client endless(on.port);
    endless.write("POST /" + std::string(6000, 'x') + kPage);
    CHECK(on.ends(endless));
    Client cut(on.port);
    cut.write("PO");
    on.passes(0.5);
    cut.write(std::string("ST") + kPage);
    CHECK(on.ends(cut));
    host.read();
    CHECK(!host.over && on.pair.on.a.snapshot().call.phase == CallPhase::Idle);
}

ULTRA_TEST(aWebPagePutsNothingInACall) {
    Served on;
    on.pair.bravo.send("LISTEN ON");
    Client host(on.port);
    host.write("CONNECT ALPHA BRAVO\r");
    CHECK(on.tells(host, "CONNECTED ALPHA BRAVO 2300\r"));
    Client page(on.dataPort());
    page.write("POST / HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(on.dataPort()) +
               "\r\n\r\npage");
    CHECK(on.ends(page));
    // One of another's address is the host's to send.
    const std::string request = "GET / HTTP/1.1\r\nHost: example.org\r\n\r\n";
    Client data(on.dataPort());
    data.write(request);
    CHECK(on.runUntil(200.0, [&] { return on.pair.bravo.data.size() >= request.size(); }));
    CHECK(on.pair.bravo.data == bytesOf(request));
}

// The request does not fit in what the station still takes: no part of it is the host's either.
ULTRA_TEST(aWebPagePutsNothingInAFullBuffer) {
    Served on;
    on.pair.bravo.send("LISTEN ON");
    Client host(on.port);
    host.write("CONNECT ALPHA BRAVO\r");
    CHECK(on.tells(host, "CONNECTED ALPHA BRAVO 2300\r"));
    on.session.data(incompressible(on.session.dataRoom() - 10), on.pair.now());
    const std::size_t full = on.session.dataRoom();
    Client page(on.dataPort());
    page.write("POST / HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(on.dataPort()) +
               "\r\n\r\npage");
    on.passes(1.0);
    CHECK(on.session.dataRoom() == full);
}

ULTRA_TEST(aConnectionIsTheHostOnceItHasGivenACommand) {
    Served on;
    Client host(on.port);
    host.write("VERSION\r");
    CHECK(on.tells(host, "VERSION "));
    const Client silent(on.port);
    Client confused(on.port);
    confused.write("HELLO\r");
    CHECK(on.tells(confused, "WRONG\r"));
    host.read();
    CHECK(!host.over && !silent.over);
    confused.write("BUFFER\r");
    CHECK(on.tells(confused, "BUFFER 0\r") && on.ends(host));
}

// A program that looks whether the ports answer, and then connects.
ULTRA_TEST(aLookAtThePortsCostsTheHostNoConnection) {
    Served on;
    auto look = std::make_unique<Client>(on.port);
    on.passes(0.2);
    Client data(on.dataPort());
    on.passes(0.2);
    look.reset();
    on.passes(0.2);
    Client host(on.port);
    host.write("LISTEN ON\r");
    CHECK(on.tells(host, "OK\r"));
    callHost(on, host);
    on.pair.bravo.session.data(bytesOf("here"), on.pair.now());
    CHECK(on.tells(data, "here"));
}

ULTRA_TEST(aNewHostKeepsTheDataConnectionItOpened) {
    Served on;
    Client first(on.port);
    first.write("VERSION\r");
    CHECK(on.tells(first, "VERSION "));
    Client second(on.port);
    on.passes(0.2);
    Client data(on.dataPort());
    on.passes(0.2);
    second.write("LISTEN ON\r");
    CHECK(on.tells(second, "OK\r") && on.ends(first));
    callHost(on, second);
    on.pair.bravo.session.data(bytesOf("here"), on.pair.now());
    CHECK(on.tells(data, "here"));
}

}  // namespace ultra::app::tnc
