// ultra_tnc's run with a radio of the test's own: how it ends, and what it says of it.

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "app/tnc/program.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "open_server.hpp"
#include "rig/radio_models.hpp"
#include "running_computer.hpp"
#include "served.hpp"

namespace ultra::app::tnc {

namespace {

// Two ports nothing listens on.
std::uint16_t freePort() {
    HostPair pair;
    std::uint16_t port = 0;
    CHECK(openServer(pair.alpha.session, [](const std::string&) {}, 44000, port) != nullptr);
    return port;
}

// Its host calls BRAVO, which is not there.
struct Calling {
    std::shared_ptr<Rig> rig = std::make_shared<Rig>();
    std::unique_ptr<Client> host;
    std::future<std::string> run;

    Calling() {
        Setup setup{.settings = hostOperator("ALPHA", Band::Wide),
                    .host = {.address = "127.0.0.1", .port = freePort(), .received_to = {}}};
        setup.settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "the radio"};
        run = std::async(std::launch::async,
                         [setup, rig = rig] { return runProgram(setup, {}, runningMachine(rig)); });
        CHECK(within(20.0, [&] { return Client::reaches(setup.host.port); }));
        host = std::make_unique<Client>(setup.host.port);
        host->write("CONNECT ALPHA BRAVO\r");
        CHECK(within(30.0, [this] { return rig->keyed.load(); }));
    }
    bool endsWithin(double seconds) const {
        return run.wait_for(std::chrono::duration<double>(seconds)) == std::future_status::ready;
    }
};

}  // namespace

ULTRA_TEST(theFirstSignalLetsTheTransmissionOutAndEndsTheProgram) {
    Calling on;
    pressCtrlC();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(on.rig->keyed);
    CHECK(on.endsWithin(120.0));
    CHECK(on.run.get().empty());
    CHECK(!on.rig->keyed && on.rig->key_ups == 1);
}

ULTRA_TEST(theSecondSignalCutsItAndReleasesTheProgramsRadio) {
    Calling on;
    pressCtrlC();
    pressCtrlC();
    CHECK(on.endsWithin(5.0));
    CHECK(on.run.get().empty());
    CHECK(!on.rig->keyed && on.rig->key_ups == 1);
}

// The call's frame would take some seconds more.
ULTRA_TEST(aClosedConsoleCutsTheTransmissionInTime) {
    Calling on;
    askToStop(kConsoleWaits);
    CHECK(!on.endsWithin(2.0) && on.rig->keyed);
    CHECK(on.endsWithin(2.5));
    CHECK(on.run.get().empty());
    CHECK(!on.rig->keyed && on.rig->key_ups == 1);
}

ULTRA_TEST(aFirstStartThatFailsEndsTheProgramWithItsReason) {
    Setup setup{.settings = hostOperator("ALPHA", Band::Wide),
                .host = {.address = "127.0.0.1", .port = freePort(), .received_to = {}}};
    SimulatedComputer computer(1);
    computer.refusal = "the card is busy";
    CHECK(runProgram(setup, {}, computer.machine()) == "the card is busy");
    // A radio on CAT is found missing only after a while.
    computer.refusal.clear();
    setup.settings.ptt = {.kind = audio::PttKind::Cat,
                          .port = "127.0.0.1:" + std::to_string(freePort())};
    setup.settings.radio = std::to_string(rig::kRigctld);
    auto run =
        std::async(std::launch::async, [&] { return runProgram(setup, {}, computer.machine()); });
    CHECK(run.wait_for(std::chrono::seconds(60)) == std::future_status::ready);
    CHECK(run.get() == "station did not start");
}

}  // namespace ultra::app::tnc
