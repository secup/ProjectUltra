// station_live --self-test: the command line's checks, with no sound device.

#include <iostream>
#include <string>
#include <vector>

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

}  // namespace

int selfTest() {
    failures = 0;
    std::string error;
    const auto quiet = planOf({"--me", "VE2ABC"}, error);
    expect(quiet && !quiet->settings.take_calls, "answering is off unless asked for");
    const auto answering = planOf({"--me", "VE2ABC", "--take-calls", "1"}, error);
    expect(answering && answering->settings.take_calls, "--take-calls 1 answers");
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
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::live
