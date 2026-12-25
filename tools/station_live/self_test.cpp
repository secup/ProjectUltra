// station_live --self-test: the command line's checks, with no sound device.

#include <iostream>
#include <optional>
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

// The plan of `args` beside two sound devices, without which no station runs.
std::optional<Plan> given(const std::vector<std::string>& args, std::string& error) {
    std::vector<std::string> all{"--capture", "in", "--playback", "out"};
    all.insert(all.end(), args.begin(), args.end());
    return planOf(all, error);
}

bool refused(const std::vector<std::string>& args) {
    std::string error;
    return !given(args, error) && !error.empty();
}

void deviceChecks() {
    std::string error;
    expect(!planOf({"--me", "VE2ABC"}, error) && !error.empty(), "no sound device named");
    expect(!planOf({"--me", "VE2ABC", "--capture", "in"}, error), "no output named");
    expect(!planOf({"--me", "VE2ABC", "--playback", "out"}, error), "no input named");
}

// The duty meter's window and the rig's limit: none unless the operator enters part of one.
void dutyChecks() {
    std::string error;
    const auto plain = given({"--me", "VE2ABC"}, error);
    expect(plain && !plain->station.station.duty_limit &&
               plain->station.station.duty_window == engine::kDefaultDutyWindow,
           "no duty limit by default, a five-minute meter");
    const auto rated =
        given({"--me", "VE2ABC", "--duty-limit-pct", "50", "--duty-window-min", "10"}, error);
    expect(rated && rated->station.station.duty_limit &&
               rated->station.station.duty_limit->fraction == 0.5 &&
               rated->station.station.duty_window == SampleTime{600} * 48000 &&
               rated->station.station.duty_limit->longest == rated->station.station.duty_window,
           "a 50 % limit over ten minutes, its longest key-down the window");
    const auto longest = given({"--me", "VE2ABC", "--duty-longest-s", "30"}, error);
    expect(longest && longest->station.station.duty_limit &&
               longest->station.station.duty_limit->fraction == 1.0 &&
               longest->station.station.duty_limit->longest == SampleTime{30} * 48000,
           "a longest key-down alone, at 100 %");
    expect(refused({"--me", "VE2ABC", "--duty-limit-pct", "0"}), "a duty limit of 0 %");
    expect(refused({"--me", "VE2ABC", "--duty-limit-pct", "150"}), "a duty limit above 100 %");
    expect(refused({"--me", "VE2ABC", "--duty-window-min", "0.5"}), "a window under a minute");
}

// Checked with no port opened.
void keyingChecks() {
    std::string error;
    const auto vox = given({"--me", "VE2ABC"}, error);
    expect(vox && vox->station.ptt.kind == audio::PttKind::Vox && !vox->keep_open &&
               !vox->station.station.record_to && vox->station.station.listen_first,
           "VOX, listening first, no recording and a call that ends, unless asked for");
    const auto serial =
        given({"--me", "VE2ABC", "--keying", "rts", "--keying-port", "COM3", "--keep-open", "1",
               "--listen-first", "0", "--recording-folder", "here"},
              error);
    expect(serial && serial->station.ptt.kind == audio::PttKind::SerialRts &&
               serial->station.ptt.port == "COM3" && serial->keep_open &&
               serial->station.station.record_to && !serial->station.station.listen_first &&
               serial->station.station.keying.method == audio::KeyingMethod::Ptt,
           "a serial line, a call kept open, no listening and a recording");
    expect(refused({"--me", "VE2ABC", "--keying", "dtr"}), "a serial line with no port");
    expect(refused({"--me", "VE2ABC", "--keying", "rigctld"}), "an unknown keying");
    expect(refused({"--me", "VE2ABC", "--keying", "cat"}), "CAT with no radio");
    expect(
        refused({"--me", "VE2ABC", "--keying", "cat", "--radio", "2", "--keying-port", "here:0"}),
        "a network radio's port 0");
    const auto cat =
        given({"--me", "VE2ABC", "--keying", "cat", "--radio", "2", "--keying-port", "shack:4533"},
              error);
    expect(cat && cat->station.radio && cat->station.radio->host == "shack" &&
               cat->station.radio->tcp_port == 4533,
           "a rigctld on another computer");
}

}  // namespace

int selfTest() {
    failures = 0;
    std::string error;
    const auto quiet = given({"--me", "VE2ABC"}, error);
    expect(quiet && quiet->station.station.answering == session::Answering::Off,
           "answering is off unless asked for");
    const auto answering = given({"--me", "VE2ABC", "--take-calls", "1"}, error);
    expect(answering && answering->station.station.answering == session::Answering::Automatic,
           "--take-calls 1 answers");
    expect(refused({"--me", "VE2ABC", "--take-call", "0"}), "a misspelt option");
    expect(refused({"--me", "VE2ABC", "--playbak", "USB"}), "an unknown output option");
    expect(refused({"--me", "VE2ABC", "--take-calls", "yes"}), "--take-calls not 0 or 1");
    expect(refused({"--me", "VE2ABC", "--peak"}), "an option with no value");
    expect(refused({"--me", "VE2ABC", "--seconds", "5", "--seconds", "6"}), "an option twice");
    expect(refused({"--call", "W1AW"}), "no --me");
    expect(refused({"--me", "VE2ABC", "--vox-attack-ms", "-20"}), "a negative VOX attack");
    // Unset, all of the output latency's 30 ms counts as deaf too.
    expect(refused({"--me", "VE2ABC", "--vox-hang-ms", "2510", "--rx-recovery-ms", "20"}),
           "a deaf-after past 2550 ms with no output latency set");
    expect(given({"--me", "VE2ABC", "--vox-hang-ms", "2500", "--rx-recovery-ms", "20"}, error)
               .has_value(),
           "a deaf-after of 2550 ms with no output latency set");
    const auto deaf_for = [](const char* hang_ms, const char* recovery_ms) {
        return std::vector<std::string>{
            "--me",          "VE2ABC", "--output-latency-ms", "30",
            "--vox-hang-ms", hang_ms,  "--rx-recovery-ms",    recovery_ms};
    };
    expect(refused(deaf_for("2540", "20")), "a deaf-after past 2550 ms");
    expect(given(deaf_for("2530", "20"), error).has_value(), "a deaf-after of 2550 ms");
    // 2530.03125 + 19.96875 = 2550 ms, but 121441.5 and 958.5 samples each round up: one over.
    expect(refused(deaf_for("2530.03125", "19.96875")),
           "a deaf-after past 2550 ms once rounded to samples");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "nan"}), "a non-finite latency");
    expect(refused({"--me", "VE2ABC", "--seconds", " 5"}), "a number with a leading space");
    expect(refused({"--me", "VE2ABC", "--seconds", "5s"}), "a number with a unit");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "900", "--output-latency-ms", "900"}),
           "latencies past the answer envelope");
    expect(refused({"--me", "VE2ABC", "--peak", "1.5"}), "a peak above full scale");
    deviceChecks();
    keyingChecks();
    dutyChecks();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::live
