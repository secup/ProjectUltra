// INV-HANDSHAKE-COMBINE-001: joint noncoherent demodulation of K copies of the 16-FSK handshake
// frame (MultiCarrierDPSKDemodulator::jointMfskSoftBits). Measures, per PEP-referenced SNR (noise
// in 3 kHz, white over the whole 48 kHz band), how often one R1/2 codeword decodes from K copies
// with independent noise, and proves two contracts:
//   1. one copy through the joint path gives demodulateMfskSoft's bits exactly;
//   2. combining buys at least kMinGainDb (3 dB; 4-6 measured): K = 4 copies decode at least that
//      far below the SNR where one copy does.
#include "gui/modem/handshake_mfsk.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

MultiCarrierDPSKConfig handshakeMfskConfig() {
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::level8();
    cfg.samples_per_symbol = 1024;
    cfg.mfsk_tones = v2::kHandshakeMfskTones;
    return cfg;
}

struct Copy {
    std::vector<float> soft;
    MultiCarrierDPSKDemodulator::MfskObservation obs;
};

// Gaussian noise from std::mt19937's raw output (fully specified by the standard) by Box-Muller:
// std::normal_distribution differs between libc++, libstdc++ and MSVC, which would make this test's
// thresholds platform-dependent.
double gaussian(std::mt19937& rng) {
    constexpr double kTwoPi = 6.283185307179586;
    const double u1 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

Copy receive(const MultiCarrierDPSKConfig& cfg, const Samples& tx, double snr_db, std::mt19937& rng) {
    const double amp = cfg.getChirpConfig().amplitude;
    const double pep = amp * amp / 2.0;                       // a tone at the peak
    const double noise_3k = pep / std::pow(10.0, snr_db / 10.0);
    const double sigma = std::sqrt(noise_3k * (cfg.sample_rate / 2.0) / 3000.0);
    Samples rx(tx.size());
    for (size_t i = 0; i < tx.size(); ++i) rx[i] = static_cast<float>(tx[i] + sigma * gaussian(rng));
    MultiCarrierDPSKDemodulator demod(cfg);
    Copy c;
    c.soft = demod.demodulateMfskSoft(SampleSpan(rx.data(), rx.size()));
    c.obs = demod.lastMfskObservation();
    return c;
}

bool decodes(const std::vector<float>& soft, size_t frame_bits) {
    if (soft.size() < frame_bits) return false;
    std::vector<float> s(soft.begin(), soft.begin() + static_cast<std::ptrdiff_t>(frame_bits));
    return v2::decodeFixedFrame(s, v2::kHandshakeMfskRate, v2::kHandshakeMfskCodewords).allSuccess();
}

}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    const auto cfg = handshakeMfskConfig();
    const Bytes frame = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xFF, 0x00).serialize();
    // Exactly what the encoder sends: the M-FSK frame transformation (codeword count 1, CRCs).
    const Bytes coded = v2::encodeFixedFrame(ultra::gui::handshake_mfsk::wireBytes(frame),
                                             v2::kHandshakeMfskRate, v2::kHandshakeMfskCodewords);
    MultiCarrierDPSKModulator mod(cfg);
    const Samples tx = mod.modulate(coded);
    const size_t frame_bits = coded.size() * 8;
    const int bps = cfg.bitsPerSymbolTime();

    int failures = 0;
    // Contract 1: one copy, both paths, identical bits.
    {
        std::mt19937 rng(7);
        const Copy c = receive(cfg, tx, -8.0, rng);
        const auto joint = MultiCarrierDPSKDemodulator::jointMfskSoftBits({&c.obs}, bps);
        if (joint != c.soft) {
            std::printf("FAIL: one copy through the joint path differs from demodulateMfskSoft\n");
            ++failures;
        }
    }

    // Measurement: decode rate per SNR for K = 1, 2, 4, 8.
    constexpr int kTrials = 12;
    const int ks[] = {1, 2, 4, 8};
    std::printf(" SNR  |  K=1   K=2   K=4   K=8   (of %d, PEP-referenced, 3 kHz noise)\n", kTrials);
    double floor_db[4] = {99, 99, 99, 99};  // lowest SNR decoding >= 10/12
    for (int snr10 = -80; snr10 >= -200; snr10 -= 10) {
        const double snr = snr10 / 10.0;
        int ok[4] = {0, 0, 0, 0};
        for (int t = 0; t < kTrials; ++t) {
            std::mt19937 rng(1000u * static_cast<unsigned>(-snr10) + static_cast<unsigned>(t));
            std::vector<Copy> copies;
            for (int k = 0; k < 8; ++k) copies.push_back(receive(cfg, tx, snr, rng));
            for (int ki = 0; ki < 4; ++ki) {
                std::vector<const MultiCarrierDPSKDemodulator::MfskObservation*> group;
                for (int k = 0; k < ks[ki]; ++k) group.push_back(&copies[static_cast<size_t>(k)].obs);
                if (decodes(MultiCarrierDPSKDemodulator::jointMfskSoftBits(group, bps), frame_bits)) {
                    ++ok[ki];
                }
            }
        }
        std::printf("%5.1f | %4d  %4d  %4d  %4d\n", snr, ok[0], ok[1], ok[2], ok[3]);
        for (int ki = 0; ki < 4; ++ki) {
            if (ok[ki] * 6 >= kTrials * 5) floor_db[ki] = snr;
        }
        if (ok[3] == 0) break;
    }
    std::printf("floor (>= 10/12): K=1 %.1f  K=2 %.1f  K=4 %.1f  K=8 %.1f dB\n",
                floor_db[0], floor_db[1], floor_db[2], floor_db[3]);

    {
        const auto& sig = ultra::gui::handshake_mfsk::signature();
        std::printf("signature: %zu of %zu symbols carry a fixed tone\n", sig.known, sig.tones.size());
        auto sstats = [&](double snr, bool signal, unsigned seed0, int n) {
            std::vector<double> z;
            for (int t = 0; t < n; ++t) {
                std::mt19937 rng(seed0 + static_cast<unsigned>(t));
                Copy c = receive(cfg, signal ? tx : Samples(tx.size(), 0.0f), snr, rng);
                z.push_back(ultra::gui::handshake_mfsk::signatureZ(c.obs));
            }
            std::sort(z.begin(), z.end());
            double mean = 0.0;
            for (double v : z) mean += v;
            mean /= static_cast<double>(z.size());
            double var = 0.0;
            for (double v : z) var += (v - mean) * (v - mean);
            std::printf("signature z %-6s %6.1f dB: mean %6.2f sd %5.2f min %6.2f max %6.2f\n",
                        signal ? "signal" : "noise", snr, mean, std::sqrt(var / (z.size() - 1)),
                        z.front(), z.back());
            return z;
        };
        namespace hm = ultra::gui::handshake_mfsk;
        if (sig.known < 16) {
            std::printf("FAIL: the handshake signature learned only %zu symbols\n", sig.known);
            ++failures;
        }
        const auto noise = sstats(-10.0, false, 9000u, 2000);
        const double noise_store =
            static_cast<double>(std::count_if(noise.begin(), noise.end(),
                                              [](double z) { return z >= hm::kSignatureStoreZ; })) /
            static_cast<double>(noise.size());
        if (noise.back() >= hm::kSignatureFrameZ || noise_store > 0.01) {
            std::printf("FAIL: noise reads as a handshake frame (max z %.2f, %.2f%% kept)\n",
                        noise.back(), 100.0 * noise_store);
            ++failures;
        }
        for (double snr : {-12.0, -14.0, -16.0, -18.0, -20.0}) {
            const auto z = sstats(snr, true, 7000u, 300);
            const double kept = static_cast<double>(std::count_if(
                                    z.begin(), z.end(),
                                    [](double v) { return v >= hm::kSignatureStoreZ; })) /
                                static_cast<double>(z.size());
            if (snr >= -16.0 && kept < 0.95) {
                std::printf("FAIL: only %.0f%% of real frames at %.0f dB kept for combining\n",
                            100.0 * kept, snr);
                ++failures;
            }
        }
    }

    // Retry recognition (parity half): a DIFFERENT handshake frame between the same stations is never
    // the decoded frame, even noise-free; a real copy is, down to -15 dB.
    {
        namespace hm = ultra::gui::handshake_mfsk;
        const auto ref_tones = hm::codewordTones(frame);
        const std::vector<Bytes> others = {
            v2::ConnectFrame::makeConnect("BRAVO", "ALPHA", 0xFF, 0x00).serialize(),
            v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0x03, 0x00).serialize(),
            v2::ConnectFrame::makeConnect("CHARLIE", "BRAVO", 0xFF, 0x00).serialize(),
            v2::ConnectFrame::makeConnectAck("BRAVO", "ALPHA", 1, Modulation::QPSK, CodeRate::R1_2,
                                             5.0f, 0.3f, 1).serialize(),
            v2::ConnectFrame::makeConnectNak("BRAVO", "ALPHA").serialize()};
        double worst_other = -99.0;
        for (const auto& o : others) {
            const Bytes oc = v2::encodeFixedFrame(hm::wireBytes(o), v2::kHandshakeMfskRate,
                                                  v2::kHandshakeMfskCodewords);
            MultiCarrierDPSKModulator omod(cfg);
            const Samples otx = omod.modulate(oc);
            for (unsigned t = 0; t < 20; ++t) {
                std::mt19937 rng(300u + t);
                const Copy c = receive(cfg, otx, 20.0, rng);
                worst_other = std::max(worst_other, hm::parityAgreementZ(ref_tones, c.obs));
            }
        }
        int same_ok = 0;
        for (unsigned t = 0; t < 40; ++t) {
            std::mt19937 rng(600u + t);
            const Copy c = receive(cfg, tx, -15.0, rng);
            if (hm::parityAgreementZ(ref_tones, c.obs) >= hm::kSameFrameZ) ++same_ok;
        }
        std::printf("retry recognition: different frames max z %.2f (need < %.1f); same frame at -15 dB "
                    "recognized %d/40\n", worst_other, hm::kSameFrameZ, same_ok);
        if (!(worst_other < hm::kCopyCarriesFrameZ) || same_ok < 36) {
            std::printf("FAIL: retry recognition (different max %.2f, same %d/40)\n", worst_other, same_ok);
            ++failures;
        }
    }

    // A strong frame that is NOT 16-FSK (DBPSK / DQPSK, 8 carriers in every symbol) read through the
    // 16-FSK demodulator must not look like a handshake frame: it would take slots in the copy store.
    {
        namespace hm = ultra::gui::handshake_mfsk;
        double worst = -99.0;
        for (int bits : {1, 2}) {
            MultiCarrierDPSKConfig dcfg = mc_dpsk_presets::level8();
            dcfg.samples_per_symbol = 1024;
            dcfg.bits_per_symbol = bits;
            MultiCarrierDPSKModulator dmod(dcfg);
            const Samples dtx = dmod.modulate(coded);
            for (unsigned t = 0; t < 10; ++t) {
                std::mt19937 rng(900u + t);
                const Copy c = receive(cfg, dtx, 20.0, rng);
                worst = std::max(worst, hm::signatureZ(c.obs));
            }
        }
        std::printf("strong DPSK frames through the 16-FSK demodulator: max signature z %.2f (store "
                    "threshold %.1f)\n", worst, hm::kSignatureStoreZ);
        if (worst >= hm::kSignatureStoreZ) {
            std::printf("FAIL: a strong DPSK frame reads as a handshake frame\n");
            ++failures;
        }
    }

    // Contract 2: combining four copies buys at least kMinGainDb (measured 4-6 dB over 1 dB SNR
    // steps; the contract keeps a step of margin).
    constexpr double kMinGainDb = 3.0;
    if (!(floor_db[0] - floor_db[2] >= kMinGainDb)) {
        std::printf("FAIL: K=4 floor %.1f dB is not %.1f dB below K=1's %.1f dB\n", floor_db[2],
                    kMinGainDb, floor_db[0]);
        ++failures;
    }
    std::printf(failures ? "FAIL: MfskJointCombining\n" : "PASS: MfskJointCombining\n");
    return failures ? 1 : 0;
}
