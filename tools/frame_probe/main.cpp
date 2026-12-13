// frame_probe: known robust frames over a real or simulated analog path (docs/design/tools.md).
//
//   frame_probe make --out probe.wav [--repeats 5] [--copies 1] [--peak 0.5] [--gap-s 1]
//   frame_probe read --in capture.wav|.f32 [--channel 0] [--repeats 5] [--snr-db D] [--dial-hz H]
//                    [--ionos-dial-db D --ionos-input-mvpp V]
//   frame_probe sim  --snr-db S [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
//                    [--clock-ppm 0] [--drive-db 0] [--seed 1] [--repeats 5] [--copies 1]
//                    [--out capture.wav|.f32]
//
// make writes the transmission for a player; read decodes a recording of it; sim sends it through
// the simulated air and reads that, the prediction to compare a real path with. A capture is a WAV
// or a raw .f32 (48 kHz mono float32, the Windows capture probe's). --repeats and --copies (each
// frame sent that many times in a row, as a retry is) must match on both ends. read and sim with
// --require-all 1 exit 3 when a planned frame did not decode.

#include <cstdint>
#include <cstdio>
#include <exception>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "audio/wav_file.hpp"
#include "base/units.hpp"
#include "frame_probe/capture.hpp"
#include "frame_probe/plan.hpp"
#include "frame_probe/report.hpp"
#include "frame_probe/simulate.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::probe {

namespace {

using Options = std::map<std::string, std::string>;

std::optional<Options> parseOptions(int argc, char** argv) {
    Options options;
    for (int i = 2; i + 1 < argc; i += 2) {
        const std::string key = argv[i];
        if (key.rfind("--", 0) != 0) return std::nullopt;
        options[key.substr(2)] = argv[i + 1];
    }
    if (argc % 2 != 0) return std::nullopt;
    return options;
}

double number(const Options& options, const std::string& key, double fallback) {
    const auto found = options.find(key);
    return found == options.end() ? fallback : std::stod(found->second);
}

std::optional<double> optionalNumber(const Options& options, const std::string& key) {
    const auto found = options.find(key);
    if (found == options.end()) return std::nullopt;
    return std::stod(found->second);
}

// The IONOS channel simulator's dial is the S:N of a 1000 mV p-p sine over its fixed noise floor,
// so the channel SNR (PEP over the noise in 3 kHz) is the dial plus the input's peak-to-peak
// level against 1000 mV, less 1.29 dB (its firmware's noise and level constants).
std::optional<double> ionosSnrDb(const Options& options) {
    const std::optional<double> dial = optionalNumber(options, "ionos-dial-db");
    const std::optional<double> mvpp = optionalNumber(options, "ionos-input-mvpp");
    if (!dial || !mvpp) return std::nullopt;
    return *dial + dbFromAmplitudeRatio(*mvpp / 1000.0) - 1.29;
}

int verdict(const Options& options, std::size_t missing) {
    return options.contains("require-all") && missing > 0 ? 3 : 0;
}

std::vector<PlannedFrame> planOf(const Options& options) {
    return probePlan(static_cast<std::size_t>(number(options, "repeats", 5)));
}

std::vector<rx::RxEvent> receive(const std::vector<float>& audio,
                                 const std::vector<PlannedFrame>& plan) {
    std::vector<rx::RobustShape> shapes;
    for (const ProbeShape& shape : probeShapes())
        shapes.push_back(shape.shape);
    rx::RobustReceiver receiver(
        sync::kWideChirp, shapes,
        [&plan](std::span<const std::uint8_t> info) { return plannedBlock(info, plan); });
    std::vector<rx::RxEvent> events;
    receiver.push(audio, events);
    receiver.finish(events);
    return events;
}

int make(const Options& options) {
    if (!options.contains("out")) return 2;
    const ProbeAudio audio =
        probeAudio(planOf(options), number(options, "peak", 0.5), number(options, "gap-s", 1.0),
                   static_cast<std::size_t>(number(options, "copies", 1)));
    if (!audio::writeWav(options.at("out"),
                         {.sample_rate_hz = kSampleRateHz, .samples = audio.samples})) {
        std::cerr << "cannot write " << options.at("out") << "\n";
        return 1;
    }
    std::cout << audio.frame_starts.size() << " frames, "
              << secondsFromSamples(static_cast<SampleTime>(audio.samples.size()))
              << " s, 48 kHz 16-bit mono: " << options.at("out") << "\n";
    return 0;
}

int read(const Options& options) {
    if (!options.contains("in")) return 2;
    std::string error;
    const std::optional<audio::WavAudio> wav = readCapture(
        options.at("in"), static_cast<std::size_t>(number(options, "channel", 0)), error);
    if (!wav || wav->sample_rate_hz != kSampleRateHz) {
        std::cerr << options.at("in") << ": " << (wav ? "not 48 kHz" : error) << "\n";
        return 1;
    }
    const std::vector<PlannedFrame> plan = planOf(options);
    const std::optional<double> snr =
        options.contains("snr-db") ? optionalNumber(options, "snr-db") : ionosSnrDb(options);
    return verdict(options, printReport(std::cout, plan, receive(wav->samples, plan),
                                        {.snr_db = snr,
                                         .dial_offset_hz = optionalNumber(options, "dial-hz")}));
}

std::optional<sim::FadingProfile> fadingOf(const std::string& name) {
    if (name == "good") return sim::kItuGood;
    if (name == "moderate") return sim::kItuModerate;
    if (name == "poor") return sim::kItuPoor;
    return std::nullopt;
}

int simulate(const Options& options) {
    if (!options.contains("snr-db")) return 2;
    const std::vector<PlannedFrame> plan = planOf(options);
    const SimChannel channel{
        .snr_db = number(options, "snr-db", 0.0),
        .fading = fadingOf(options.contains("fading") ? options.at("fading") : "awgn"),
        .dial_hz = number(options, "dial-hz", 7.3),
        .clock_ppm = number(options, "clock-ppm", 0.0),
        .seed = static_cast<std::uint64_t>(number(options, "seed", 1)),
        .peak = 0.5,
        .drive_db = number(options, "drive-db", 0.0)};
    const SimCapture capture = simulateCapture(
        probeAudio(plan, channel.peak, 1.0, static_cast<std::size_t>(number(options, "copies", 1)))
            .samples,
        channel);
    if (options.contains("out") &&
        !writeCapture(options.at("out"),
                      {.sample_rate_hz = kSampleRateHz, .samples = capture.recorded})) {
        std::cerr << "cannot write " << options.at("out") << "\n";
        return 1;
    }
    return verdict(options, printReport(std::cout, plan, receive(capture.recorded, plan),
                                        {.snr_db = capture.truth.snr_db,
                                         .dial_offset_hz = capture.truth.dial_offset_hz}));
}

int usage() {
    std::cerr << "usage: frame_probe make|read|sim --option value ... (see the source's header)\n";
    return 2;
}

}  // namespace

}  // namespace ultra::probe

int main(int argc, char** argv) {
    using namespace ultra::probe;
    try {
        const std::optional<Options> options = argc >= 2 ? parseOptions(argc, argv) : std::nullopt;
        if (!options) return usage();
        const std::string command = argv[1];
        int result = 2;
        if (command == "make") result = make(*options);
        if (command == "read") result = read(*options);
        if (command == "sim") result = simulate(*options);
        return result == 2 ? usage() : result;
    } catch (const std::exception& error) {  // a number that does not parse, a failed allocation
        std::fprintf(stderr, "frame_probe: %s\n", error.what());
        return 2;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("frame_probe: an unknown exception\n", stderr);
        return 2;
    }
}
