// tnc_pair: two stations on one simulated air, each with its host's ports, for loopback.py. It
// prints both command ports and runs until its input ends. Air time passes much faster than time.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "app/tnc/server.hpp"
#include "host_pair.hpp"
#include "open_server.hpp"

namespace ultra::app::tnc {

namespace {

int run() {
    HostPair pair;
    pair.alpha.session.hostLeft();
    pair.bravo.session.hostLeft();
    const auto note = [](const std::string&) {};
    std::uint16_t alpha_port = 0;
    std::uint16_t bravo_port = 0;
    const auto alpha = openServer(pair.alpha.session, note, 44000, alpha_port);
    const auto bravo = openServer(pair.bravo.session, note, 46000, bravo_port);
    if (!alpha || !bravo) return 1;
    std::cout << alpha_port << " " << bravo_port << "\n" << std::flush;
    std::atomic<bool> over{false};
    std::thread input([&over] {
        while (std::cin.get() != std::char_traits<char>::eof()) {
        }
        over = true;
    });
    while (!pair.on.runUntil(3600.0, [&] {
        const double now = pair.now();
        // At most fifty times as fast as time: a host's command is a moment on the air, not
        // minutes.
        alpha->listen(std::chrono::milliseconds(1), now);
        bravo->listen(std::chrono::milliseconds(0), now);
        pair.alpha.monitoring.update();
        pair.bravo.monitoring.update();
        pair.alpha.session.update(now);
        pair.bravo.session.update(now);
        alpha->send();
        bravo->send();
        return over.load();
    })) {
    }
    input.join();
    return 0;
}

}  // namespace

}  // namespace ultra::app::tnc

int main() {
    try {
        return ultra::app::tnc::run();
    } catch (const std::exception& failure) {
        std::cerr << "tnc_pair: " << failure.what() << "\n";
        return 1;
    }
}
