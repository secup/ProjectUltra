// Calls between two hosts over the simulated card: what each is told, and that its bytes arrive.

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

#include "app/files.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "scratch.hpp"

namespace ultra::app::tnc {

namespace {

// As a server gives them: no more at once than there is room for.
void write(HostPair& pair, Host& host, const Bytes& bytes) {
    std::size_t sent = 0;
    CHECK(pair.runUntil(1200.0, [&] {
        const std::size_t now = std::min(bytes.size() - sent, host.session.dataRoom());
        if (now != 0) host.session.data(std::span(bytes).subspan(sent, now), pair.now());
        sent += now;
        return sent == bytes.size();
    }));
}

bool drained(const Host& host) {
    const std::vector<std::string> lines = host.all();
    const auto last = std::ranges::find_if(
        lines.rbegin(), lines.rend(), [](const std::string& l) { return l.starts_with("BUFFER"); });
    return last != lines.rend() && *last == "BUFFER 0";
}

}  // namespace

ULTRA_TEST(aCallIsToldToBothHostsCallerFirst) {
    HostPair pair;
    pair.bravo.send("LISTEN ON");
    pair.run(0.2);
    pair.alpha.send("CONNECT ALPHA BRAVO");
    CHECK(pair.runUntil(120.0, [&] { return pair.alpha.told("CONNECTED ALPHA BRAVO 2300") == 1; }));
    CHECK(pair.runUntil(60.0, [&] { return pair.bravo.told("CONNECTED ALPHA BRAVO 2300") == 1; }));
    CHECK(pair.alpha.story() == "OK | CONNECTED ALPHA BRAVO 2300");
    CHECK(pair.bravo.story() == "OK | PENDING | CONNECTED ALPHA BRAVO 2300");
    pair.alpha.send("CONNECT ALPHA BRAVO");
    pair.alpha.send("MYCALL OTHER");
    pair.alpha.send("BW500");
    pair.alpha.send("MONITOR ON");
    pair.alpha.forget();
    pair.run(0.2);
    CHECK(pair.alpha.story() == "WRONG | WRONG | WRONG | WRONG");
    pair.alpha.forget();
    pair.bravo.forget();
    pair.alpha.send("DISCONNECT");
    CHECK(pair.runUntil(120.0, [&] {
        return pair.alpha.told("DISCONNECTED") == 1 && pair.bravo.told("DISCONNECTED") == 1;
    }));
    pair.run(20.0);
    CHECK(pair.alpha.story() == "OK | DISCONNECTED" && pair.bravo.story() == "DISCONNECTED");
    CHECK(pair.alpha.told("PTT ON") >= 1);
    CHECK(pair.alpha.told("PTT ON") == pair.alpha.told("PTT OFF"));
}

ULTRA_TEST(bytesCrossBothWaysAtOnceInOrderAndOnce) {
    HostPair pair;
    pair.connect();
    // More than the credit, and every octet; the other way at the same time.
    const Bytes there = incompressible(90'000);
    Bytes back(3000);
    for (std::size_t k = 0; k < back.size(); ++k)
        back[k] = static_cast<std::uint8_t>(k);
    pair.bravo.session.data(back, pair.now());
    write(pair, pair.alpha, there);
    CHECK(pair.runUntil(1200.0, [&] {
        return pair.bravo.data.size() >= there.size() && drained(pair.alpha) && drained(pair.bravo);
    }));
    CHECK(pair.bravo.data == there && pair.alpha.data == back);
    CHECK(pair.alpha.told("BUFFER 0") == 1);
    CHECK(pair.alpha.story().empty() && pair.bravo.story().empty());
    CHECK(pair.on.a.log().entries().empty() && pair.on.b.log().entries().empty());
}

ULTRA_TEST(aByteCountsUntilTheOtherStationHasIt) {
    HostPair pair;
    pair.connect();
    pair.alpha.session.data(Bytes{0}, pair.now());
    pair.alpha.look(pair.now());
    CHECK(pair.alpha.told("BUFFER 1") == 1 && pair.alpha.told("BUFFER 0") == 0);
    CHECK(pair.runUntil(120.0, [&] {
        const bool zero = pair.alpha.told("BUFFER 0") != 0;
        CHECK(!zero || pair.bravo.data == Bytes{0});
        return zero;
    }));
}

ULTRA_TEST(aHostThatAsksForItIsAskedAboutEachCall) {
    HostPair pair(Band::Narrow);
    pair.bravo.send("LISTEN ASK");
    pair.run(0.2);
    pair.alpha.send("CONNECT ALPHA BRAVO");
    CHECK(pair.runUntil(120.0, [&] { return pair.bravo.told("INCOMING ALPHA") == 1; }));
    pair.bravo.send("ACCEPT");
    CHECK(pair.runUntil(200.0, [&] {
        return pair.alpha.told("CONNECTED ALPHA BRAVO 500") == 1 &&
               pair.bravo.told("CONNECTED ALPHA BRAVO 500") == 1;
    }));
    CHECK(pair.bravo.story() == "OK | INCOMING ALPHA | OK | PENDING | CONNECTED ALPHA BRAVO 500");
}

ULTRA_TEST(aRejectedCallAndOneTakenBackLeaveNothingToAccept) {
    HostPair pair;
    pair.bravo.send("LISTEN ASK");
    pair.run(0.2);
    pair.alpha.send("CONNECT ALPHA BRAVO");
    CHECK(pair.runUntil(120.0, [&] { return pair.bravo.told("INCOMING ALPHA") == 1; }));
    pair.bravo.send("REJECT");
    pair.bravo.send("ACCEPT");
    CHECK(pair.runUntil(300.0, [&] { return pair.alpha.told("DISCONNECTED") == 1; }));
    CHECK(pair.bravo.story() == "OK | INCOMING ALPHA | OK | WRONG");
    pair.run(20.0);
    pair.bravo.forget();
    pair.alpha.send("CONNECT ALPHA BRAVO");
    CHECK(pair.runUntil(120.0, [&] { return pair.bravo.told("INCOMING ALPHA") == 1; }));
    pair.alpha.send("DISCONNECT");
    CHECK(pair.runUntil(300.0, [&] { return pair.bravo.told("CANCELINCOMING ALPHA") == 1; }));
    pair.bravo.send("ACCEPT");
    pair.run(0.2);
    CHECK(pair.bravo.story() == "INCOMING ALPHA | CANCELINCOMING ALPHA | WRONG");
}

ULTRA_TEST(messagesAndFilesKeepTheirPlaceInTheStream) {
    const std::filesystem::path folder = scratchFolder() / "received";
    std::filesystem::create_directory(folder);
    const ScratchFile file("photo.bin");
    file.write("a file's bytes");
    HostPair pair(Band::Wide, folder);
    pair.connect();
    pair.alpha.session.data(bytesOf("before"), pair.now());
    pair.alpha.send("SENDMSG Hello,  BRAVO");
    pair.alpha.send("SENDFILE " + pathText(file.path()));
    pair.alpha.send("SENDFILE " + pathText(folder / "none"));
    pair.run(0.1);
    CHECK(pair.alpha.story().starts_with("MSG QUEUED "));
    CHECK(pair.alpha.story().ends_with(" | FILE QUEUED 14 photo.bin | WRONG"));
    pair.alpha.session.data(bytesOf(" after"), pair.now());
    CHECK(pair.runUntil(300.0, [&] { return drained(pair.alpha); }));
    CHECK(pair.bravo.data == bytesOf("before after"));
    CHECK(pair.bravo.story() ==
          "MSG RECEIVED ALPHA Hello,  BRAVO | FILE RECEIVED 14 " + pathText(folder / "photo.bin"));
    CHECK(pair.alpha.story().find(" | MSG DELIVERED ") != std::string::npos);
    CHECK(pair.alpha.story().ends_with(" | FILE SENT photo.bin"));
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
}

}  // namespace ultra::app::tnc
