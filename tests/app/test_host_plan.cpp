// Where the TNC takes a host program, as the operator's settings have it.

#include <string>

#include "app/files.hpp"
#include "app/operator_settings.hpp"
#include "app/settings_file.hpp"
#include "check.hpp"
#include "scratch.hpp"

namespace ultra::app {

ULTRA_TEST(aHostIsTakenOnThisComputerAloneUnlessTheFileSaysOtherwise) {
    std::string error;
    const OperatorSettings usual;
    const auto plan = planHost(usual, error);
    CHECK(plan && plan->address == "127.0.0.1" && plan->port == 8300);
    CHECK(plan && plan->received_to.empty() && usual.ident_after_abort);
}

ULTRA_TEST(anAddressOrPortNoHostCanUseIsRefusedAtItsLine) {
    const ScratchFile file("ultra_settings_host.txt");
    for (const char* line :
         {"host_port = 0", "host_port = 65535", "host_address = localhost", "host_address = ::1",
          "host_address = 1.2.3", "host_address = 1.2.3.4.", "host_address = 1.2.3.256",
          "host_address = 1..2.3", "host_address =", "host_port = abc"}) {
        file.write("callsign = ALPHA\n" + std::string(line));
        SettingsSource source;
        std::string error;
        const auto settings = loadSettings(file.path(), error, &source);
        CHECK(settings && !planHost(*settings, error, source));
        CHECK(error.starts_with(pathText(file.path()) + ", line 2: host_"));
        CHECK(settings && checkSettings(*settings, error));  // the window's to use all the same
    }
}

}  // namespace ultra::app
