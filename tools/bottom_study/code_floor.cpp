// code_floor: the turbo code's FER on ideal symbol-level channels (no waveform, no estimation):
//   bpsk   coherent BPSK on AWGN, known channel
//   ncm    noncoherent M-ary orthogonal on AWGN, known Es (ln I0 metric), BICM (+ BICM-ID passes)
// Reports FER vs Eb/N0 (information bits, the 480-bit block) so a waveform's loss is its distance.
//   code_floor --mode bpsk|ncm --m 64 --air 1920 --ebn0 0,0.5 --frames 200 --passes 1

#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "phy/soft_bits.hpp"
#include "study.hpp"

using namespace bs;

int main(int argc, char** argv) {
    std::string mode = "bpsk";
    int m = 16, frames = 200, passes = 1, jobs = 10;
    std::size_t air = 1920;
    std::vector<double> ebn0s{0.0};
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (a == "--mode") mode = next();
        else if (a == "--m") m = std::stoi(next());
        else if (a == "--air") air = std::stoul(next());
        else if (a == "--frames") frames = std::stoi(next());
        else if (a == "--passes") passes = std::stoi(next());
        else if (a == "--jobs") jobs = std::stoi(next());
        else if (a == "--ebn0") {
            ebn0s.clear();
            std::stringstream ss(next());
            std::string it;
            while (std::getline(ss, it, ',')) ebn0s.push_back(std::stod(it));
        }
    }
    const int bits = static_cast<int>(std::lround(std::log2(m)));
    const fec::CodeSpec spec{.info_bits = kInfoBits, .air_bits = air};
    std::printf("# %s M=%d air=%zu rate=%.4f passes=%d\n# ebn0_db esn0_db frames fails fer\n", mode.c_str(), m, air,
                double(kInfoBits) / air, passes);
    for (double ebn0_db : ebn0s) {
        // Energy per information bit spread over the frame's symbols.
        const double symbols = mode == "bpsk" ? double(air) : double(air) / bits;
        const double es = std::pow(10.0, ebn0_db / 10.0) * kInfoBits / symbols;  // Es/N0 per symbol
        std::atomic<int> next{0}, fails{0};
        auto worker = [&]() {
            fec::Codec codec(spec);
            for (;;) {
                const int f = next++;
                if (f >= frames) break;
                sim::Random rnd = sim::Random(52201 + f).child("info");
                const Block block = makeBlock(codec, rnd);
                sim::Random noise = sim::Random(52201 + f).child("noise");
                bool ok = false;
                if (mode == "bpsk") {
                    std::vector<float> llrs(air);
                    for (std::size_t n = 0; n < air; ++n) {
                        const double x = block.air_bits[n] ? -1.0 : 1.0;
                        const double y = std::sqrt(es) * x + noise.gaussian() * std::sqrt(0.5);
                        llrs[n] = static_cast<float>(4.0 * std::sqrt(es) * y);
                    }
                    int it = 0;
                    ok = decodeOnce(codec, llrs, block, {}, &it);
                } else {
                    const std::size_t groups = air / bits;
                    std::vector<double> metric(groups * m);
                    for (std::size_t g = 0; g < groups; ++g) {
                        int s = 0;
                        for (int b = 0; b < bits; ++b) s = (s << 1) | block.air_bits[g * bits + b];
                        const std::complex<double> line = std::polar(std::sqrt(es), 6.283185307 * noise.uniform());
                        for (int h = 0; h < m; ++h) {
                            std::complex<double> y = noise.complexGaussian();
                            if (h == s) y += line;
                            metric[g * m + h] = ultra::phy::logBesselI0(2.0 * std::sqrt(es) * std::abs(y));
                        }
                    }
                    ok = decodeMary(codec, metric, bits, block, passes).ok;
                }
                if (!ok) ++fails;
            }
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j) pool.emplace_back(worker);
        for (auto& t : pool) t.join();
        std::printf("%6.2f %6.2f %4d %4d %.4f\n", ebn0_db, 10 * std::log10(es), frames, fails.load(),
                    double(fails.load()) / frames);
        std::fflush(stdout);
    }
}
