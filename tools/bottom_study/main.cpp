// bottom_study: FER vs SNR of a candidate bottom-rung waveform through v2's simulated air.
//   bottom_study --wave fsk16|css|mfsk|dsss [--m 64 --band 2000 --pilot 16 --sf 8 --rate-den 4
//                --frame-s 10.24 --passes 1 --genie-law --genie-doppler]
//                --channel awgn|good|moderate|poor --snr -16,-15 --frames 200 --seed0 52201
//                --sync genie|real --jobs 10 --dial 7.3 [--frame-log FILE]
//   bottom_study --wave ... --energy     one frame's energy after peak control (EnergyReport)
//   bottom_study --wave ref --self-test  the oblique reference projection's checks
// --frame-log appends one row per frame, misses included, in frame order:
//   snr seed result reason timing_err_smp cfo_err_hz passes iters
// (result ok|fail; reason ok, chirp_miss or decode_fail). BS_FAILS=1 prints the failed rows to
// stderr as they happen.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "study.hpp"

using namespace bs;

namespace {

std::vector<double> parseList(const std::string& s) {
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) v.push_back(std::stod(item));
    return v;
}

ChannelKind parseChannel(const std::string& s) {
    if (s == "good") return ChannelKind::Good;
    if (s == "moderate") return ChannelKind::Moderate;
    if (s == "poor") return ChannelKind::Poor;
    return ChannelKind::Awgn;
}

struct Point {
    int frames = 0, fails = 0, chirp_miss = 0, outer = 0, iterations = 0;
    double rx_ms = 0.0, timing_sq = 0.0, cfo_sq = 0.0, papr = 0.0;
};

// One frame's outcome for the frame log (pairing frames across arms by seed).
struct FrameRow {
    std::uint64_t seed = 0;
    const char* reason = "ok";  // ok, chirp_miss, decode_fail
    double timing_error = 0.0, cfo_error_hz = 0.0;
    int outer = 0, iterations = 0;
};

}  // namespace

int main(int argc, char** argv) {
    WaveOptions wave;
    std::string channel = "awgn", sync = "genie";
    std::vector<double> snrs{-12.0};
    int frames = 200, jobs = 10;
    std::uint64_t seed0 = 52201;
    double dial = 7.3;
    double clock_ppm = 0.0;
    bool energy = false, self_test = false;
    std::string frame_log;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (a == "--wave") wave.kind = next();
        else if (a == "--m") wave.m = std::stoi(next());
        else if (a == "--band") wave.band_hz = std::stod(next());
        else if (a == "--pilot") wave.pilot_period = std::stoi(next());
        else if (a == "--sf") wave.sf = std::stoi(next());
        else if (a == "--rate-den") wave.rate_den = std::stoi(next());
        else if (a == "--frame-s") wave.frame_s = std::stod(next());
        else if (a == "--passes") wave.passes = std::stoi(next());
        else if (a == "--genie-law") wave.genie_law = true;
        else if (a == "--genie-doppler") wave.genie_doppler = true;
        else if (a == "--chip-rate") wave.chip_rate = std::stod(next());
        else if (a == "--clock-ppm") clock_ppm = std::stod(next());
        else if (a == "--drift") wave.drift = true;
        else if (a == "--est") wave.est = next();
        else if (a == "--ref-proj") wave.ref_proj = next();
        else if (a == "--energy") energy = true;
        else if (a == "--self-test") self_test = true;
        else if (a == "--frame-log") frame_log = next();
        else if (a == "--channel") channel = next();
        else if (a == "--snr") snrs = parseList(next());
        else if (a == "--frames") frames = std::stoi(next());
        else if (a == "--seed0") seed0 = std::stoull(next());
        else if (a == "--sync") sync = next();
        else if (a == "--jobs") jobs = std::stoi(next());
        else if (a == "--dial") dial = std::stod(next());
        else {
            std::fprintf(stderr, "unknown argument %s\n", a.c_str());
            return 2;
        }
    }
    if (self_test) {
        if (wave.kind != "ref") {
            std::fprintf(stderr, "--self-test: only --wave ref has one\n");
            return 2;
        }
        const int failures = refSelfTest();
        std::printf("%s\n", failures == 0 ? "self-test passed" : "self-test FAILED");
        return failures == 0 ? 0 : 1;
    }
    if (wave.ref_proj != "plain" && wave.ref_proj != "oblique") {
        std::fprintf(stderr, "--ref-proj plain|oblique\n");
        return 2;
    }
    const auto waveform = makeWaveform(wave);
    if (!waveform) {
        std::fprintf(stderr, "unknown wave\n");
        return 2;
    }
    const fec::CodeSpec spec{.info_bits = kInfoBits, .air_bits = waveform->airBits()};
    if (!fec::isValid(spec)) {
        std::fprintf(stderr, "invalid code spec: %zu air bits\n", spec.air_bits);
        return 2;
    }
    if (energy) {
        fec::Codec codec(spec);
        sim::Random info_random = sim::Random(seed0).child("info");
        const Block block = makeBlock(codec, info_random);
        printEnergy(waveform->name(), measureEnergy(waveform->modulate(block.air_bits)));
        return 0;
    }
    std::ofstream log;
    if (!frame_log.empty()) {
        log.open(frame_log, std::ios::app);
        if (!log) {
            std::fprintf(stderr, "cannot open %s\n", frame_log.c_str());
            return 2;
        }
        log << "# " << waveform->name() << " " << channel << " " << sync
            << "\n# snr seed result reason timing_err_smp cfo_err_hz passes iters\n";
    }
    std::printf("# %s: %zu air bits (code rate %.4f), airtime %.3f s, info rate %.2f bps, %s sync, %s\n",
                waveform->name().c_str(), spec.air_bits, double(kInfoBits) / spec.air_bits,
                waveform->airtimeS(), kInfoBits / waveform->airtimeS(), sync.c_str(), channel.c_str());
    std::printf("# snr_db frames fails fer lo95 hi95 chirp_miss timing_rms_smp cfo_rms_hz passes iters rx_ms papr_db\n");
    for (double snr : snrs) {
        Point total;
        std::vector<FrameRow> rows(static_cast<std::size_t>(frames));
        std::mutex mu;
        std::atomic<int> next_frame{0};
        auto worker = [&]() {
            fec::Codec codec(spec);
            Point local;
            for (;;) {
                const int f = next_frame++;
                if (f >= frames) break;
                Trial trial;
                trial.snr_db = snr;
                trial.channel = parseChannel(channel);
                trial.seed = seed0 + static_cast<std::uint64_t>(f);
                trial.want_clean = wave.est == "genie";
                trial.dial_hz = dial;
                trial.real_sync = sync == "real";
                trial.clock_ppm = clock_ppm;
                sim::Random info_random = sim::Random(trial.seed).child("info");
                const Block block = makeBlock(codec, info_random);
                const std::vector<float> audio = waveform->modulate(block.air_bits);
                double papr = 0.0;
                const Reception reception = transmit(audio, trial, &papr);
                ++local.frames;
                local.papr += papr;
                FrameRow& row = rows[static_cast<std::size_t>(f)];
                row.seed = trial.seed;
                if (!reception.chirp_found) {
                    ++local.chirp_miss;
                    ++local.fails;
                    row.reason = "chirp_miss";
                    if (std::getenv("BS_FAILS") != nullptr)
                        std::fprintf(stderr, "fail seed %llu snr %.2f chirp_miss\n", static_cast<unsigned long long>(trial.seed), snr);
                    continue;
                }
                row.timing_error = reception.timing_error;
                row.cfo_error_hz = reception.cfo_error_hz;
                local.timing_sq += reception.timing_error * reception.timing_error;
                local.cfo_sq += reception.cfo_error_hz * reception.cfo_error_hz;
                const auto t0 = std::chrono::steady_clock::now();
                const DecodeResult result = waveform->receive(reception, codec, block, trial);
                local.rx_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                local.outer += result.outer;
                local.iterations += result.iterations;
                row.outer = result.outer;
                row.iterations = result.iterations;
                if (!result.ok) {
                    ++local.fails;
                    row.reason = "decode_fail";
                    if (std::getenv("BS_FAILS") != nullptr)
                        std::fprintf(stderr, "fail seed %llu snr %.2f decode_fail\n", static_cast<unsigned long long>(trial.seed), snr);
                }
            }
            std::lock_guard<std::mutex> lock(mu);
            total.frames += local.frames;
            total.fails += local.fails;
            total.chirp_miss += local.chirp_miss;
            total.outer += local.outer;
            total.iterations += local.iterations;
            total.rx_ms += local.rx_ms;
            total.timing_sq += local.timing_sq;
            total.cfo_sq += local.cfo_sq;
            total.papr += local.papr;
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j) pool.emplace_back(worker);
        for (auto& t : pool) t.join();
        const double n = total.frames, p = total.fails / n, z = 1.96;
        const double centre = (p + z * z / (2 * n)) / (1 + z * z / n);
        const double half = z * std::sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n);
        const int heard = total.frames - total.chirp_miss;
        std::printf("%6.2f %4d %4d %.4f %.4f %.4f %3d %7.2f %6.3f %.2f %.1f %7.1f %.2f\n", snr,
                    total.frames, total.fails, p, std::max(0.0, centre - half), std::min(1.0, centre + half),
                    total.chirp_miss, heard ? std::sqrt(total.timing_sq / heard) : 0.0,
                    heard ? std::sqrt(total.cfo_sq / heard) : 0.0, heard ? double(total.outer) / heard : 0.0,
                    heard ? double(total.iterations) / heard : 0.0, heard ? total.rx_ms / heard : 0.0,
                    total.papr / n);
        std::fflush(stdout);
        if (log) {
            for (const FrameRow& row : rows) {
                char line[200];
                const bool ok = std::string(row.reason) == "ok";
                std::snprintf(line, sizeof line, "%.2f %llu %s %s %.2f %.4f %d %d\n", snr,
                              static_cast<unsigned long long>(row.seed), ok ? "ok" : "fail", row.reason,
                              row.timing_error, row.cfo_error_hz, row.outer, row.iterations);
                log << line;
            }
            log.flush();
        }
    }
    return 0;
}
