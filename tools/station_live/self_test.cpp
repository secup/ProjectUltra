// station_live --self-test: the command line's checks, with no sound device.

#include <iostream>
#include <string>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "station_live/plan.hpp"

namespace ultra::live {

namespace {

int failures = 0;

void expect(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cerr << "self-test failed: " << what << "\n";
}

bool refused(const std::vector<std::string>& args) {
    std::string error;
    return !planOf(args, error) && !error.empty();
}

// The duty meter's window and the rig's limit: none unless the operator enters part of one.
void dutyChecks() {
    std::string error;
    const auto plain = planOf({"--me", "VE2ABC"}, error);
    expect(plain && !plain->settings.duty_limit &&
               plain->settings.duty_window == engine::kDefaultDutyWindow,
           "no duty limit by default, a five-minute meter");
    const auto rated =
        planOf({"--me", "VE2ABC", "--duty-limit-pct", "50", "--duty-window-min", "10"}, error);
    expect(rated && rated->settings.duty_limit && rated->settings.duty_limit->fraction == 0.5 &&
               rated->settings.duty_window == SampleTime{600} * 48000 &&
               rated->settings.duty_limit->longest == rated->settings.duty_window,
           "a 50 % limit over ten minutes, its longest key-down the window");
    const auto longest = planOf({"--me", "VE2ABC", "--duty-longest-s", "30"}, error);
    expect(longest && longest->settings.duty_limit &&
               longest->settings.duty_limit->fraction == 1.0 &&
               longest->settings.duty_limit->longest == SampleTime{30} * 48000,
           "a longest key-down alone, at 100 %");
    expect(refused({"--me", "VE2ABC", "--duty-limit-pct", "0"}), "a duty limit of 0 %");
    expect(refused({"--me", "VE2ABC", "--duty-limit-pct", "150"}), "a duty limit above 100 %");
    expect(refused({"--me", "VE2ABC", "--duty-window-min", "0.5"}), "a window under a minute");
}

}  // namespace

int selfTest() {
    failures = 0;
    std::string error;
    const auto quiet = planOf({"--me", "VE2ABC"}, error);
    expect(quiet && quiet->settings.answering == session::Answering::Off,
           "answering is off unless asked for");
    const auto answering = planOf({"--me", "VE2ABC", "--take-calls", "1"}, error);
    expect(answering && answering->settings.answering == session::Answering::Automatic,
           "--take-calls 1 answers");
    expect(refused({"--me", "VE2ABC", "--take-call", "0"}), "a misspelt option");
    expect(refused({"--me", "VE2ABC", "--playbak", "USB"}), "an unknown output option");
    expect(refused({"--me", "VE2ABC", "--take-calls", "yes"}), "--take-calls not 0 or 1");
    expect(refused({"--me", "VE2ABC", "--capture"}), "an option with no value");
    expect(refused({"--me", "VE2ABC", "--seconds", "5", "--seconds", "6"}), "an option twice");
    expect(refused({"--call", "W1AW"}), "no --me");
    expect(refused({"--me", "VE2ABC", "--vox-attack-ms", "-20"}), "a negative VOX attack");
    expect(refused({"--me", "VE2ABC", "--vox-hang-ms", "2540", "--rx-recovery-ms", "20"}),
           "a deaf-after past 2550 ms");
    expect(planOf({"--me", "VE2ABC", "--vox-hang-ms", "2530", "--rx-recovery-ms", "20"}, error)
               .has_value(),
           "a deaf-after of 2550 ms");
    // 2530.03125 + 19.96875 = 2550 ms, but 121441.5 and 958.5 samples each round up: one over.
    expect(
        refused({"--me", "VE2ABC", "--vox-hang-ms", "2530.03125", "--rx-recovery-ms", "19.96875"}),
        "a deaf-after past 2550 ms once rounded to samples");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "nan"}), "a non-finite latency");
    expect(refused({"--me", "VE2ABC", "--seconds", " 5"}), "a number with a leading space");
    expect(refused({"--me", "VE2ABC", "--seconds", "5s"}), "a number with a unit");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "900", "--output-latency-ms", "900"}),
           "latencies past the answer envelope");
    expect(refused({"--me", "VE2ABC", "--peak", "1.5"}), "a peak above full scale");
    dutyChecks();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::live
