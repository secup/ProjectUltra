// mcdpsk_seed_junk - BUG-MONITOR-MCDPSK-NO-JOIN measurement (design step (e), no decoder change):
// how often a compact MC-DPSK DATA frame hypothesis CONVERGES to a codeword whose solved CRC seed is
// not a real session's, on the audio that follows a chirp the monitor could not claim.
//
// Per chirp the production MC-DPSK waveform (MCDPSKWaveform, the session profile the station runs:
// 8 carriers, 1024 samples/symbol, the 300-2700 Hz dual chirp) finds (detectSync at the decoder's
// threshold), every hypothesis rung x codeword count of the station's own first-frame trial is
// demodulated (configure, setFrequencyOffset(chirp CFO), process) and turbo-decoded with
// solve_crc_seed (fec::turbo, the codec of the compact frame). Per hypothesis it counts:
//   converged  - the decoder stopped on a stable codeword (seed_solved): p_c
//   local      - and the frame passes the candidate test a monitor can apply without a header CRC:
//                VERSION_V2 flag set, length <= capacity, every pad byte zero: p_l
//   right      - (real frames) the solved seed is the frame's own session seed
// and per input class the multiset of junk seeds (repeats: a deterministic junk decode).
//
// Inputs: raw float32 48 kHz files (`ultra ptx ... -o X.f32`), one per class:
//   mcdpsk_seed_junk [--trials N] [--snr LIST] [--seed-src CALL --seed-dst CALL] CLASS=FILE ...
// CLASS names starting with "mc_" are real compact DATA frames sent -s SRC -d DST (their seed is
// sessionCrcSeed(hash(SRC), hash(DST))); every other class is junk. Special classes built from a
// PING file: ping_silence=FILE (the chirp, then digital silence, no noise), ping_carrier=FILE (the
// chirp, then a 1500 Hz carrier at the chirp's level, no noise), toneack=FILE (10 tone ACK bursts,
// random payloads, at the PING file's peak, 0.3 s apart: no chirp, a sync is a false one),
// ping_toneack=FILE (the PING's chirp, then those bursts). Every other class gets AWGN at each
// SNR (in-band 3 kHz, relative to the clean file's active power), N noise seeds each.
// CPU: wall time of all hypotheses per chirp, one thread.

#include "fec/turbo_codec.hpp"
#include "protocol/connection_policy_rungs.hpp"
#include "protocol/connection_policy_selection.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/logging.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/tone_burst_ack/tone_burst_encoder.hpp"
#include "waveform/waveform_factory.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

constexpr float kSyncThreshold = 0.15f;  // StreamingDecoder::CORR_DETECT_THRESHOLD
constexpr int kFs = 48000;

std::vector<float> loadF32(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::vector<float> out;
    if (!in) return out;
    in.seekg(0, std::ios::end);
    const auto n = static_cast<size_t>(in.tellg()) / sizeof(float);
    in.seekg(0);
    out.resize(n);
    in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(n * sizeof(float)));
    return out;
}

double activePower(const std::vector<float>& x) {
    double p = 0.0;
    size_t n = 0;
    for (float v : x) {
        if (std::fabs(v) > 1e-6f) {
            p += static_cast<double>(v) * v;
            ++n;
        }
    }
    return n ? p / static_cast<double>(n) : 0.0;
}

// The end of the first chirp-led segment: the first run of >= 0.2 s of near-zero samples after the
// first active sample (a PING file: the dual chirp).
size_t activeEnd(const std::vector<float>& x) {
    size_t first = 0;
    while (first < x.size() && std::fabs(x[first]) <= 1e-6f) ++first;
    size_t quiet = 0;
    for (size_t i = first; i < x.size(); ++i) {
        quiet = std::fabs(x[i]) <= 1e-6f ? quiet + 1 : 0;
        if (quiet >= static_cast<size_t>(kFs / 5)) return i + 1 - quiet;
    }
    return x.size();
}

struct Hyp {
    Modulation mod;
    int cw;
};

struct Tally {
    uint64_t trials = 0, converged = 0, local = 0, right = 0, right_local = 0;
};

MultiCarrierDPSKConfig sessionProfile(Modulation mod) {
    // ModemEngine's chirp (modem_engine.cpp) and setMCDPSKProfile(8, 1024, bits) as
    // joinMcDpskSessionRung (main.cpp) sets it for each rung.
    MultiCarrierDPSKConfig c;
    c.chirp_f_start = 300.0f;
    c.chirp_f_end = 2700.0f;
    c.chirp_duration_ms = 500.0f;
    c.num_carriers = 8;
    c.samples_per_symbol = 1024;
    c.bits_per_symbol = (mod == Modulation::DBPSK || isMfskModulation(mod)) ? 1
                        : mod == Modulation::D8PSK                          ? 3
                                                                            : 2;
    return c;
}

bool localCandidate(const Bytes& info, size_t capacity) {
    if (info.size() < protocol::mcdpsk_frame::kHeaderBytes) return false;
    if ((info[0] & v2::Flags::VERSION_V2) == 0) return false;
    const size_t len = info[3];
    if (len > capacity) return false;
    for (size_t i = protocol::mcdpsk_frame::kHeaderBytes + len; i < info.size(); ++i) {
        if (info[i] != 0) return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    setLogLevel(LogLevel::ERROR);
    int trials = 10;
    std::vector<float> snrs = {-15, -10, -5, 0, 5, 10, 20};
    std::string src = "VE2ABC", dst = "VE2XYZ";
    std::vector<std::pair<std::string, std::string>> classes;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--trials" && i + 1 < argc) {
            trials = std::atoi(argv[++i]);
        } else if (a == "--snr" && i + 1 < argc) {
            snrs.clear();
            std::stringstream ss(argv[++i]);
            std::string t;
            while (std::getline(ss, t, ',')) snrs.push_back(std::stof(t));
        } else if (a == "--seed-src" && i + 1 < argc) {
            src = argv[++i];
        } else if (a == "--seed-dst" && i + 1 < argc) {
            dst = argv[++i];
        } else if (const auto eq = a.find('='); eq != std::string::npos) {
            classes.emplace_back(a.substr(0, eq), a.substr(eq + 1));
        }
    }
    const uint32_t true_seed =
        protocol::mcdpsk_frame::sessionCrcSeed(v2::hashCallsign(src), v2::hashCallsign(dst));

    // The station's first-frame hypotheses (StreamingDecoder::mcDpskCompactCodewordHypotheses:
    // the session's geometry and the ladder's; every rung of kMcDpskRungModulations), R1/4.
    std::vector<int> cws;
    for (const auto id : {protocol::LadderRungId::ROBUST_LOW, protocol::LadderRungId::ROBUST_MID,
                          protocol::LadderRungId::ROBUST}) {
        const int cw = protocol::connection_policy::ladderRungForId(id).cw_count;
        if (std::find(cws.begin(), cws.end(), cw) == cws.end()) cws.push_back(cw);
    }
    std::vector<Hyp> hyps;
    for (const Modulation m : protocol::connection_policy::kMcDpskRungModulations) {
        for (int cw : cws) {
            if (protocol::mcdpsk_frame::carries(cw, CodeRate::R1_4, m)) hyps.push_back({m, cw});
        }
    }
    std::printf("hypotheses:");
    for (const auto& h : hyps) std::printf(" %s/cw%d", modulationToString(h.mod), h.cw);
    std::printf("  (true seed %08x)\n", true_seed);

    // One waveform per rung, the session profile.
    std::map<Modulation, std::unique_ptr<IWaveform>> wf;
    for (const auto& h : hyps) {
        if (!wf.count(h.mod)) {
            wf[h.mod] = WaveformFactory::createMCDPSK(sessionProfile(h.mod));
            wf[h.mod]->configure(h.mod, CodeRate::R1_4);
        }
    }
    auto* sync_wf = wf[hyps.front().mod].get();
    int longest_frame = 0;
    for (const auto& h : hyps) {
        longest_frame = std::max(longest_frame, static_cast<MCDPSKWaveform*>(wf[h.mod].get())
                                                    ->getCompactFrameSamplesAt(h.mod, h.cw));
    }

    std::mt19937_64 rng(12345);
    double cpu_max_s = 0.0, cpu_sum_s = 0.0;
    uint64_t cpu_n = 0;

    for (const auto& [label, path] : classes) {
        const std::vector<float> clean = loadF32(path);
        if (clean.empty()) {
            std::fprintf(stderr, "cannot read %s\n", path.c_str());
            return 1;
        }
        const bool real = label.rfind("mc_", 0) == 0;
        const bool silence = label == "ping_silence";
        const bool carrier = label == "ping_carrier";
        const bool toneack = label == "toneack" || label == "ping_toneack";
        double p_sig = activePower(clean);
        std::vector<float> source = clean;
        if (toneack) {
            // Tone ACK bursts at the PING's peak (a station keys both at its drive level).
            float peak = 0.0f;
            for (float v : clean) peak = std::max(peak, std::fabs(v));
            source.clear();
            if (label == "ping_toneack") {
                source.assign(clean.begin(), clean.begin() + activeEnd(clean));
            }
            waveform::tone_burst_ack::ToneBurstEncoder enc;
            std::mt19937 prng(7);
            for (int b = 0; b < 10; ++b) {
                waveform::tone_burst_ack::ToneBurstAckPayload pl;
                pl.group_seq = static_cast<uint8_t>(prng() & 63);
                pl.frame_mask = static_cast<uint16_t>(prng());
                enc.resetPhase();
                auto burst = enc.encode(pl);
                float bp = 0.0f;
                for (float v : burst) bp = std::max(bp, std::fabs(v));
                for (float& v : burst) v *= bp > 0.0f ? peak / bp : 1.0f;
                source.insert(source.end(), burst.begin(), burst.end());
                source.resize(source.size() + static_cast<size_t>(0.3 * kFs), 0.0f);
            }
            p_sig = activePower(source);
        }
        std::vector<float> levels = (silence || carrier) ? std::vector<float>{NAN} : snrs;
        std::map<uint32_t, int> junk_seeds;  // local-passing junk seeds, this class
        std::map<uint32_t, int> conv_seeds;  // converged junk seeds, this class
        for (float snr : levels) {
            std::vector<Tally> tally(hyps.size());
            uint64_t syncs = 0;
            const int n_trials = (silence || carrier) ? 1 : trials;
            for (int t = 0; t < n_trials; ++t) {
                // 0.5 s lead, the file, a tail the longest hypothesis frame fits in after any chirp.
                std::vector<float> audio(kFs / 2, 0.0f);
                if (silence || carrier) {
                    const size_t end = activeEnd(clean);
                    audio.insert(audio.end(), clean.begin(), clean.begin() + end);
                    const size_t tail = static_cast<size_t>(longest_frame) + 2 * kFs;
                    const float amp = static_cast<float>(std::sqrt(2.0 * p_sig));
                    for (size_t i = 0; i < tail; ++i) {
                        audio.push_back(carrier ? amp * std::sin(2.0 * M_PI * 1500.0 * i / kFs) : 0.0f);
                    }
                } else {
                    audio.insert(audio.end(), source.begin(), source.end());
                    audio.resize(audio.size() + static_cast<size_t>(longest_frame) + 2 * kFs, 0.0f);
                    // In-band (3 kHz of 24 kHz) noise: sigma^2 = 8 x P_sig / SNR.
                    const double sigma =
                        std::sqrt(8.0 * p_sig / std::pow(10.0, static_cast<double>(snr) / 10.0));
                    std::normal_distribution<float> n(0.0f, static_cast<float>(sigma));
                    for (float& v : audio) v += n(rng);
                }
                size_t pos = 0;
                while (pos + static_cast<size_t>(kFs) < audio.size()) {
                    SyncResult sr;
                    const size_t win = std::min(audio.size() - pos, static_cast<size_t>(4 * kFs));
                    if (!sync_wf->detectSync(SampleSpan(audio.data() + pos, win), sr, kSyncThreshold) ||
                        sr.start_sample < 0) {
                        pos += win / 2;
                        continue;
                    }
                    const size_t start = pos + static_cast<size_t>(sr.start_sample);
                    ++syncs;
                    const auto t0 = std::chrono::steady_clock::now();
                    for (size_t hi = 0; hi < hyps.size(); ++hi) {
                        const Hyp& h = hyps[hi];
                        auto* w = static_cast<MCDPSKWaveform*>(wf[h.mod].get());
                        const int len = w->getCompactFrameSamplesAt(h.mod, h.cw);
                        if (start + static_cast<size_t>(len) > audio.size()) continue;
                        w->configure(h.mod, CodeRate::R1_4);
                        w->setFrequencyOffset(sr.cfo_hz);
                        Tally& ty = tally[hi];
                        ++ty.trials;
                        if (!w->process(SampleSpan(audio.data() + start, static_cast<size_t>(len)))) {
                            continue;
                        }
                        const std::vector<float> soft = w->getSoftBits();
                        const size_t air = static_cast<size_t>(
                            protocol::mcdpsk_frame::airBitsFor(h.cw, h.mod));
                        if (soft.size() < air) continue;
                        const size_t info = protocol::mcdpsk_frame::infoBytesFor(h.cw, CodeRate::R1_4);
                        fec::turbo::DecodeOptions opts;
                        opts.crc_seed = 0;  // never a session's (sessionCrcSeed is never 0)
                        opts.solve_crc_seed = true;
                        const auto r = fec::turbo::decode(std::span<const float>(soft.data(), air),
                                                          info, opts);
                        if (!r.seed_solved) continue;
                        ++ty.converged;
                        const bool loc = localCandidate(
                            r.info_bytes, info - protocol::mcdpsk_frame::kHeaderBytes);
                        ty.local += loc;
                        const bool right = real && r.solved_crc_seed == true_seed;
                        ty.right += right;
                        ty.right_local += right && loc;
                        if (!right) {
                            ++conv_seeds[r.solved_crc_seed];
                            if (loc) ++junk_seeds[r.solved_crc_seed];
                        }
                    }
                    const double dt = std::chrono::duration<double>(
                                          std::chrono::steady_clock::now() - t0).count();
                    cpu_max_s = std::max(cpu_max_s, dt);
                    cpu_sum_s += dt;
                    ++cpu_n;
                    pos = start + static_cast<size_t>(kFs);  // past this chirp's frame start
                }
            }
            for (size_t hi = 0; hi < hyps.size(); ++hi) {
                const Tally& ty = tally[hi];
                std::printf("%-14s snr %6s  %-11s cw%d  chirps %4llu  tried %4llu  conv %4llu  "
                            "local %4llu  right %4llu (local %llu)  junk_conv %4llu  junk_local %4llu\n",
                            label.c_str(),
                            std::isnan(snr) ? "-" : std::to_string(static_cast<int>(snr)).c_str(),
                            modulationToString(hyps[hi].mod), hyps[hi].cw,
                            static_cast<unsigned long long>(syncs),
                            static_cast<unsigned long long>(ty.trials),
                            static_cast<unsigned long long>(ty.converged),
                            static_cast<unsigned long long>(ty.local),
                            static_cast<unsigned long long>(ty.right),
                            static_cast<unsigned long long>(ty.right_local),
                            static_cast<unsigned long long>(ty.converged - ty.right),
                            static_cast<unsigned long long>(ty.local - ty.right_local));
            }
        }
        int conv_repeat = 0, local_repeat = 0, conv_max = 0, local_max = 0;
        for (const auto& [s, n] : conv_seeds) {
            conv_repeat += n > 1;
            conv_max = std::max(conv_max, n);
        }
        for (const auto& [s, n] : junk_seeds) {
            local_repeat += n > 1;
            local_max = std::max(local_max, n);
        }
        std::printf("%-14s junk seeds: converged %zu distinct (%d repeated, max x%d); local-passing "
                    "%zu distinct (%d repeated, max x%d)\n\n",
                    label.c_str(), conv_seeds.size(), conv_repeat, conv_max, junk_seeds.size(),
                    local_repeat, local_max);
    }
    std::printf("cpu per chirp (all %zu hypotheses, one thread): mean %.3f s, max %.3f s; longest "
                "frame %.2f s of audio -> max real-time fraction %.2f\n",
                hyps.size(), cpu_n ? cpu_sum_s / static_cast<double>(cpu_n) : 0.0, cpu_max_s,
                static_cast<double>(longest_frame) / kFs,
                cpu_max_s / (static_cast<double>(longest_frame) / kFs));
    return 0;
}
