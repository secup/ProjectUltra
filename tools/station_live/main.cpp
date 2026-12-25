// station_live: one StationCore, Threads, on a real sound card and radio - a v2 CONNECT on the
// air (docs/design/tools.md). It prints the station's events as they come.
//
//   station_live --version
//   station_live --list        the sound cards and serial ports, none opened
//   station_live --radios      the radios Hamlib knows, by number and name
//   station_live --me VE2ABC --capture NAME --playback NAME [--call W1AW] [--seconds 120]
//                [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
//                [--keying vox|rts|dtr|cat] [--radio NAME] [--keying-port PORT|HOST:PORT]
//                [--keying-baud B] [--keying-audio data|mic] [--cat-lines low|high]
//                [--cat-port NAME]
//                [--command-latency-ms M] [--tx-delay-ms 30] [--ptt-tail-ms 20]
//                [--recording-folder FOLDER] [--keep-open 0|1]
//                [--listen-first 1|0]
//                [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
//   station_live --self-test
//
// The command line is checked before any device opens (plan.hpp); the station answers calls only
// with --take-calls 1. Unset, the latencies are the app's estimates (app/operator_settings.hpp):
// the radio's own (its IF filter, its USB codec) is unknown to the station, as on any rig, and the
// protocol's guard absorbs it. At the end, or at Ctrl+C, it stops answering, hangs up, and waits
// for the Disconnect; Ctrl+C again ends it at once.

#include <cstdio>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "app/card.hpp"
#include "app/program_output.hpp"
#include "app/version.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_settings.hpp"
#include "station_live/live.hpp"
#include "station_live/plan.hpp"

namespace ultra::live {

namespace {

int list() {
    std::string error;
    const std::optional<std::string> devices = app::devicesText(error);
    if (!devices) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    std::cout << *devices;
    return 0;
}

int radios() {
    for (const rig::RadioModel& model : rig::radioModels())
        std::cout << model.number << "  " << rig::radioTitle(model) << "  (" << model.status
                  << ")\n";
    return 0;
}

}  // namespace

}  // namespace ultra::live

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        std::string error;
        const std::optional<ultra::live::Plan> plan = ultra::live::planOf(args, error);
        if (!plan) {
            std::cerr << "station_live: " << error << "\n";
            return 2;
        }
        if (plan->self_test) return ultra::live::selfTest() == 0 ? 0 : 1;
        if (plan->version) {
            std::cout << "station_live " << ultra::app::version() << "\n";
            return 0;
        }
        if (plan->radios) return ultra::live::radios();
        if (plan->list) return ultra::live::list();
        const ultra::app::ProgramOutput output;
        return ultra::live::live(*plan, ultra::app::thisMachine());
    } catch (const std::exception& error) {  // a failed allocation
        std::fprintf(stderr, "station_live: %s\n", error.what());
        return 2;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("station_live: an unknown exception\n", stderr);
        return 2;
    }
}
