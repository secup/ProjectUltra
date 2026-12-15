// ack_study: candidate ACKs through sim::Air under the receiver's honest uncertainty
// (ack_study.hpp). Modes:
//   ack_study miss  --wave tone|dsss [wave options] --channel awgn|good|moderate|poor
//                   --snr -16,-15 --trials 200 --seed0 56801 [--jobs 3] [--log FILE]
//       per SNR: ACKs delivered, missed, accepted with the wrong content; one log row per ACK.
//   ack_study noise    [same]  windows of noise alone; the check refuses every block
//   ack_study mismatch [same]  an ACK of another call (key A) heard by a check that never matches
//       both: D distinct accepting seeds among the blocks offered per window; a window is
//       accepted under exactly D of the 2^24 keys, so the false acceptance per turn averaged over
//       keys is D / 2^24 (tools.md, ack_probe noise; no independence assumed).
//   ack_study energy [wave options]   the body's energy after peak control (bottom_study's report)
//   ack_study floor --mode bpsk|fsk16 --air N --ebn0 a,b --trials 200 --seed0 56801
//       the code on ideal metrics (exact AWGN, known SNR, no channel, no sync), the wire's check.
// Wave options: tone --air-bits 240|344; dsss --slots 384 --sf 8 --pilot 8 --candidates 4
//   --passes 3 --cfo-search 6 --dd-gate 0.
// ACK t of a point runs on seed seed0 + t whatever --jobs: its key, word, start in the window,
// clock sign, the session chirp, the path and the noise.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <memory>
#include <stdexcept>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ack_study.hpp"
#include "bottom_study/study.hpp"
#include "fec/codec.hpp"
#include "phy/soft_bits.hpp"
#include "sim/random.hpp"
#include "wire/ack_word.hpp"

using namespace ackstudy;

namespace {

std::vector<double> parseList(const std::string& s) {
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) v.push_back(std::stod(item));
    return v;
}

// A call's key and a random word sealed under it (wire's format), from the ACK's seed.
struct Sent {
    std::uint32_t key;
    std::array<std::uint8_t, ultra::wire::kAckBlockBytes> block;
};
Sent sentFor(std::uint64_t seed, const char* which) {
    ultra::sim::Random r = ultra::sim::Random(seed).child(which);
    const auto pair_key = static_cast<std::uint32_t>(r.next());
    const auto call_seq = static_cast<std::uint16_t>(r.next());
    const std::uint32_t key = ultra::wire::ackKey(pair_key, call_seq);
    ultra::wire::AckWord word{.type = ultra::wire::AckType::Ack,
                              .group = static_cast<std::uint8_t>(r.next() & 0x3F),
                              .frame_mask = static_cast<std::uint16_t>(r.next() & 0xFFFE),
                              .rung = ultra::kNoRung,
                              .drive = static_cast<ultra::wire::DriveAdvice>(r.next() & 3),
                              .move_epoch = static_cast<std::uint8_t>(r.next() & 3)};
    return {key, ultra::wire::sealAck(word, key)};
}

// Bit LLRs of 16-ary groups (natural labels, MSB first) from per-hypothesis log metrics, exact
// log-sum-exp (orthogonal signals: the labelling does not change the BICM information).
void demap16(std::span<const double> metric, std::span<float> llrs) {
    const std::size_t groups = metric.size() / 16;
    for (std::size_t g = 0; g < groups; ++g)
        for (int b = 0; b < 4; ++b) {
            double l0 = -1e300, l1 = -1e300;
            for (int h = 0; h < 16; ++h) {
                double& acc = ((h >> (3 - b)) & 1) ? l1 : l0;
                const double t = metric[g * 16 + h];
                acc = acc > t ? acc + std::log1p(std::exp(t - acc)) : t + std::log1p(std::exp(acc - t));
            }
            llrs[g * 4 + b] = static_cast<float>(std::clamp(l0 - l1, -60.0, 60.0));
        }
}

// The block's accepting seed: wire::ackAccepts takes it under exactly the keys whose low 24 bits
// equal crc24(content) XOR its stored CRC.
std::uint32_t acceptingSeed(const std::vector<std::uint8_t>& b) {
    if (b.size() != ultra::wire::kAckBlockBytes) return 0xFFFFFFFFU;
    const std::uint32_t stored = (std::uint32_t{b[4]} << 16) | (std::uint32_t{b[5]} << 8) | b[6];
    return ultra::wire::crc24(std::span(b).first(ultra::wire::kAckContentBytes)) ^ stored;
}

std::size_t distinctSeeds(const std::vector<std::vector<std::uint8_t>>& offered, const std::vector<std::uint8_t>* except) {
    std::set<std::uint32_t> seeds;
    for (const auto& b : offered)
        if (except == nullptr || b != *except) seeds.insert(acceptingSeed(b));
    return seeds.size();
}

struct Wilson {
    double lo, hi;
};
Wilson wilson(int k, int n) {
    const double p = static_cast<double>(k) / n, z = 1.96;
    const double c = (p + z * z / (2 * n)) / (1 + z * z / n);
    const double h = z * std::sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / (1 + z * z / n);
    return {std::max(0.0, c - h), std::min(1.0, c + h)};
}

template <class F>
void parallel(int trials, int jobs, F&& body) {
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    for (int j = 0; j < jobs; ++j)
        pool.emplace_back([&]() {
            for (;;) {
                const int t = next++;
                if (t >= trials) break;
                body(t);
            }
        });
    for (auto& th : pool) th.join();
}

int floorMode(const std::string& mode, std::size_t air, const std::vector<double>& ebn0s, int trials,
              std::uint64_t seed0, int jobs) {
    const ultra::fec::CodeSpec spec{.info_bits = kInfoBits, .air_bits = air};
    if (!ultra::fec::isValid(spec) || (mode == "fsk16" && air % 4 != 0)) {
        std::fprintf(stderr, "invalid code 56/%zu\n", air);
        return 2;
    }
    std::printf("# floor %s 56/%zu (rate %.4f): ideal metrics, the wire's check, seeds %llu+\n", mode.c_str(), air,
                56.0 / air, static_cast<unsigned long long>(seed0));
    std::printf("# ebn0_db esn0_db trials delivered missed wrong loss lo95 hi95\n");
    for (const double ebn0_db : ebn0s) {
        const double symbols = mode == "bpsk" ? double(air) : double(air) / 4;
        const double es = std::pow(10.0, ebn0_db / 10.0) * kInfoBits / symbols;
        std::atomic<int> ok{0}, wrong{0};
        parallel(trials, jobs, [&](int t) {
            const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(t);
            const Sent sent = sentFor(seed, "floor");
            ultra::fec::Codec codec(spec);
            std::vector<std::uint8_t> air_bytes(air / 8);
            codec.encode(sent.block, air_bytes);
            const std::vector<std::uint8_t> bits = unpackBits(air_bytes, air);
            ultra::sim::Random noise = ultra::sim::Random(seed).child("floor-noise");
            std::vector<float> llrs(air);
            if (mode == "bpsk") {
                for (std::size_t n = 0; n < air; ++n) {
                    const double x = bits[n] ? -1.0 : 1.0;
                    const double y = std::sqrt(es) * x + noise.gaussian() * std::sqrt(0.5);
                    llrs[n] = static_cast<float>(4.0 * std::sqrt(es) * y);
                }
            } else {
                const std::size_t groups = air / 4;
                std::vector<double> metric(groups * 16);
                for (std::size_t g = 0; g < groups; ++g) {
                    int s = 0;
                    for (int b = 0; b < 4; ++b) s = (s << 1) | bits[g * 4 + b];
                    const std::complex<double> line = std::polar(std::sqrt(es), 6.283185307 * noise.uniform());
                    for (int h = 0; h < 16; ++h) {
                        std::complex<double> y = noise.complexGaussian();
                        if (h == s) y += line;
                        metric[g * 16 + h] = ultra::phy::logBesselI0(2.0 * std::sqrt(es) * std::abs(y));
                    }
                }
                demap16(metric, llrs);
            }
            Check check{.key = sent.key, .refuse_all = false, .offered = {}};
            const ultra::fec::InfoCheck ic{
                .accepts = [](std::span<const std::uint8_t> b, const void* c) {
                    return (*const_cast<Check*>(static_cast<const Check*>(c)))(b);
                },
                .context = &check};
            std::vector<std::uint8_t> info(kInfoBits / 8);
            const auto out = codec.decode(llrs, ic, info);
            if (out.stop == ultra::fec::DecodeStop::Accepted) {
                if (std::equal(info.begin(), info.end(), sent.block.begin())) ++ok;
                else ++wrong;
            }
        });
        const int lost = trials - ok;
        const Wilson w = wilson(lost, trials);
        std::printf("%6.2f %6.2f %4d %4d %4d %4d %.4f %.4f %.4f\n", ebn0_db, 10 * std::log10(es), trials, ok.load(),
                    trials - ok - wrong, wrong.load(), double(lost) / trials, w.lo, w.hi);
        std::fflush(stdout);
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "ack_study miss|noise|mismatch|energy|floor ...\n");
        return 2;
    }
    const std::string mode = argv[1];
    WaveOptions wave;
    std::string channel = "awgn", log_path, floor_mode = "bpsk";
    std::vector<double> snrs{-12.0}, ebn0s{2.0};
    int trials = 200, jobs = 3;
    std::uint64_t seed0 = 56801;
    double clock_ppm = 100.0, dial = 7.3;
    std::size_t floor_air = 240;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (i + 1 >= argc) {
            std::fprintf(stderr, "%s needs a value\n", a.c_str());
            return 2;
        }
        const std::string v = argv[++i];
        if (a == "--wave") wave.kind = v;
        else if (a == "--air-bits") wave.air_bits = std::stoul(v);
        else if (a == "--slots") wave.slots = std::stoi(v);
        else if (a == "--sf") wave.sf = std::stoi(v);
        else if (a == "--pilot") wave.pilot = std::stoi(v);
        else if (a == "--candidates") wave.candidates = std::stoi(v);
        else if (a == "--passes") wave.passes = std::stoi(v);
        else if (a == "--cfo-search") wave.cfo_search_hz = std::stod(v);
        else if (a == "--dd-gate") wave.dd_gate = std::stod(v);
        else if (a == "--cv") wave.cv_min_only = v == "min";
        else if (a == "--channel") channel = v;
        else if (a == "--snr") snrs = parseList(v);
        else if (a == "--trials") trials = std::stoi(v);
        else if (a == "--seed0") seed0 = std::stoull(v);
        else if (a == "--jobs") jobs = std::stoi(v);
        else if (a == "--log") log_path = v;
        else if (a == "--clock-ppm") clock_ppm = std::stod(v);
        else if (a == "--dial") dial = std::stod(v);
        else if (a == "--mode") floor_mode = v;
        else if (a == "--air") floor_air = std::stoul(v);
        else if (a == "--ebn0") ebn0s = parseList(v);
        else {
            std::fprintf(stderr, "unknown argument %s\n", a.c_str());
            return 2;
        }
    }
    if (mode == "floor") return floorMode(floor_mode, floor_air, ebn0s, trials, seed0, jobs);
    std::unique_ptr<AckWave> w;
    try {
        w = makeWave(wave);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 2;
    }
    if (mode == "energy") {
        const Sent sent = sentFor(seed0, "ack");
        bs::printEnergy(w->name(), bs::measureEnergy(w->body(sent.block)));
        return 0;
    }
    if (mode != "miss" && mode != "noise" && mode != "mismatch") {
        std::fprintf(stderr, "unknown mode %s\n", mode.c_str());
        return 2;
    }
    const ChannelKind kind = parseChannel(channel);
    std::ofstream log;
    if (!log_path.empty()) {
        log.open(log_path, std::ios::app);
        log << "# " << w->name() << " " << mode << " " << channel << "\n"
            << "# snr seed result start_err_smp session_cfo_err_hz decision_cfo_err_hz chirp_tries clock_ppm "
               "candidates decodes offered distinct_seeds rx_ms\n";
    }
    std::printf("# %s: %s, %s, %zu air bits, body %.3f s; window %.3f s; dial %.1f Hz; clock +-%.0f ppm; seeds %llu+\n",
                w->name().c_str(), mode.c_str(), channel.c_str(), w->airBits(), w->bodySeconds(),
                kWindowSamples / kFs, dial, clock_ppm, static_cast<unsigned long long>(seed0));
    if (mode == "miss")
        std::printf("# snr trials delivered missed wrong loss lo95 hi95 decodes offered start_err_p95 session_cfo_rms rx_ms wrong_est\n");
    else
        std::printf("# snr windows offering offered_mean distinct_mean false_accept_per_turn stderr max_distinct decodes rx_ms\n");
    const std::vector<double> points = mode == "miss" || mode == "mismatch" ? snrs : std::vector<double>{snrs.front()};
    for (const double snr : points) {
        struct Row {
            char result[16] = "";
            double start_err = 0, cfo_err = 0, dcfo_err = 0, ppm = 0, rx_ms = 0;
            int tries = 0, candidates = 0, decodes = 0;
            std::size_t offered = 0, distinct = 0, wrong_distinct = 0;
        };
        std::vector<Row> rows(static_cast<std::size_t>(trials));
        parallel(trials, jobs, [&](int t) {
            const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(t);
            Scenario s{.snr_db = snr, .channel = kind, .seed = seed, .dial_hz = dial, .clock_ppm = clock_ppm};
            const Sent sent = sentFor(seed, "ack");
            std::size_t lead = 0;
            std::vector<float> keyed;
            if (mode != "noise") keyed = w->keyed(sent.block, &lead);
            const Heard heard = overTheAir(keyed, lead, s);
            // The receiver's check: the call's key; noise and a mismatched ACK meet one that never
            // matches, so the decoders run as they would against any other key.
            Check check{.key = sent.key, .refuse_all = mode != "miss", .offered = {}};
            const Decision d = w->receive(heard, check);
            Row& r = rows[static_cast<std::size_t>(t)];
            const std::vector<std::uint8_t> sent_vec(sent.block.begin(), sent.block.end());
            if (mode == "miss") {
                const bool right = d.accepted && d.block == sent_vec;
                std::snprintf(r.result, sizeof r.result, "%s", right ? "ok" : d.accepted ? "WRONG" : "miss");
                r.wrong_distinct = distinctSeeds(check.offered, &sent_vec);
            } else {
                std::snprintf(r.result, sizeof r.result, "%s", d.accepted ? "ACCEPTED" : "none");
            }
            r.start_err = d.timed ? d.start - heard.true_start : 1e9;
            r.cfo_err = heard.session_cfo_hz - heard.true_cfo_hz;
            r.dcfo_err = d.accepted ? d.cfo_hz - heard.true_cfo_hz : 0.0;
            r.ppm = heard.clock_ppm;
            r.tries = heard.chirp_tries;
            r.candidates = d.candidates;
            r.decodes = d.decodes;
            r.offered = check.offered.size();
            r.distinct = distinctSeeds(check.offered, nullptr);
            r.rx_ms = d.rx_ms;
        });
        if (log) {
            for (std::size_t t = 0; t < rows.size(); ++t) {
                const Row& r = rows[t];
                char line[300];
                std::snprintf(line, sizeof line, "%.2f %llu %s %.1f %.3f %.3f %d %.0f %d %d %zu %zu %.1f\n", snr,
                              static_cast<unsigned long long>(seed0 + t), r.result, r.start_err, r.cfo_err, r.dcfo_err,
                              r.tries, r.ppm, r.candidates, r.decodes, r.offered, r.distinct, r.rx_ms);
                log << line;
            }
            log.flush();
        }
        double decodes = 0, offered = 0, rx = 0, cfo2 = 0, distinct = 0, distinct2 = 0, wrong_est = 0;
        std::size_t max_distinct = 0;
        int ok = 0, wrong = 0, offering = 0;
        std::vector<double> start_errs;
        for (const Row& r : rows) {
            decodes += r.decodes;
            offered += static_cast<double>(r.offered);
            rx += r.rx_ms;
            cfo2 += r.cfo_err * r.cfo_err;
            distinct += static_cast<double>(r.distinct);
            distinct2 += static_cast<double>(r.distinct * r.distinct);
            max_distinct = std::max(max_distinct, r.distinct);
            offering += r.offered > 0 ? 1 : 0;
            wrong_est += static_cast<double>(r.wrong_distinct) / 16777216.0;
            if (std::string(r.result) == "ok") {
                ++ok;
                start_errs.push_back(std::abs(r.start_err));
            }
            if (std::string(r.result) == "WRONG" || std::string(r.result) == "ACCEPTED") ++wrong;
        }
        const double n = trials;
        if (mode == "miss") {
            std::sort(start_errs.begin(), start_errs.end());
            const double p95 = start_errs.empty() ? 0.0 : start_errs[static_cast<std::size_t>(0.95 * (start_errs.size() - 1))];
            const int lost = trials - ok;
            const Wilson wi = wilson(lost, trials);
            std::printf("%6.2f %4d %4d %4d %4d %.4f %.4f %.4f %5.2f %6.1f %7.1f %6.3f %7.1f %.2e\n", snr, trials, ok,
                        trials - ok - wrong, wrong, lost / n, wi.lo, wi.hi, decodes / n, offered / n, p95,
                        std::sqrt(cfo2 / n), rx / n, wrong_est / n);
        } else {
            const double mean = distinct / n;
            const double var = std::max(0.0, distinct2 / n - mean * mean);
            std::printf("%6.2f %4d %4d %7.1f %7.2f %.3e %.1e %3zu %5.2f %7.1f%s\n", mode == "noise" ? 0.0 : snr,
                        trials, offering, offered / n, mean, mean / 16777216.0,
                        std::sqrt(var / n) / 16777216.0, max_distinct, decodes / n, rx / n,
                        wrong > 0 ? "  (a window ACCEPTED: impossible under a refusing check)" : "");
        }
        std::fflush(stdout);
    }
    return 0;
}

std::unique_ptr<AckWave> ackstudy::makeWave(const WaveOptions& options) {
    if (options.kind == "tone") return makeToneAck(options);
    if (options.kind == "dsss") return makeDsssAck(options);
    throw std::invalid_argument("--wave tone|dsss");
}
