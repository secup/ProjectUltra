// INV-RX-SILENCE-001: a symbol time the receiver heard as digital silence carries no evidence.
// A keyed receiver is fed exact zeros (INV-RX-KEYED-001), so a frame whose end falls under the
// receiver's own key-down arrives with a silent tail. Before 2026-12-12 the MC-DPSK demodulators read
// that silence as maximally confident coin flips (|LLR| 20): a frame cut 15 % short decoded 0 of 40
// times on DBPSK and DQPSK, 25 of 40 on 16-FSK at -8 dB. Contracts:
//   1. every bit of a silent symbol is an erasure (LLR exactly 0), the output as long as without it;
//   2. the heard symbols' bits are exactly those of demodulating the heard span alone (no statistic
//      reads the silence);
//   3. a frame cut 15 % short decodes as often as the erasure model allows (>= 38/40 here, where the
//      uncut frame decodes 40/40);
//   4. DPSK: a span that ends silent leaves the next span's first symbol without a reference (an
//      erasure); a fresh reference (setReference) restores it;
//   5. 16-FSK: the observation spans the whole frame with its silent symbols marked, and a copy cut
//      40 % short still adds its heard symbols to a whole copy (jointMfskSoftBits): at -11 dB the
//      whole copy alone decodes 15/20, the two 20/20.
#include "gui/modem/handshake_mfsk.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/logging.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

// Box-Muller over std::mt19937's raw output (fully specified, unlike std::normal_distribution).
double gaussian(std::mt19937& rng) {
    const double u1 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
}

struct Case {
    const char* name;
    MultiCarrierDPSKConfig cfg;
    bool mfsk;
    double snr_db;  // PEP over noise in 3 kHz
};

Bytes codedFrame() {
    const Bytes frame = v2::ConnectFrame::makeConnect("W1AW", "VE2ABC", 0xFF, 0x00).serialize();
    return v2::encodeFixedFrame(gui::handshake_mfsk::wireBytes(frame), CodeRate::R1_2, 1);
}

Samples received(const Case& c, const Samples& tx, std::mt19937& rng) {
    const double amp = c.cfg.getChirpConfig().amplitude;
    const double pep = amp * amp / 2.0;
    const double sigma =
        std::sqrt(pep / std::pow(10.0, c.snr_db / 10.0) * (c.cfg.sample_rate / 2.0) / 3000.0);
    Samples rx(tx.size());
    for (size_t i = 0; i < tx.size(); ++i) rx[i] = static_cast<float>(tx[i] + sigma * gaussian(rng));
    return rx;
}

std::vector<float> demod(const Case& c, const Samples& x) {
    MultiCarrierDPSKDemodulator d(c.cfg);
    return c.mfsk ? d.demodulateMfskSoft(SampleSpan(x.data(), x.size()))
                  : d.demodulateSoft(SampleSpan(x.data(), x.size()));
}

bool decodes(std::vector<float> soft, size_t nbits) {
    soft.resize(nbits, 0.0f);
    return v2::decodeFixedFrame(soft, CodeRate::R1_2, 1).allSuccess();
}

// The first symbol-aligned sample of the silent tail cutting `frac` of the span.
size_t cutAt(const Samples& x, const MultiCarrierDPSKConfig& cfg, double frac) {
    const size_t n = static_cast<size_t>(cfg.samples_per_symbol);
    return (static_cast<size_t>((1.0 - frac) * static_cast<double>(x.size())) / n) * n;
}

void testCase(const Case& c) {
    const Bytes coded = codedFrame();
    const size_t nbits = coded.size() * 8;
    MultiCarrierDPSKModulator mod(c.cfg);
    const Samples tx = mod.modulate(coded);
    const size_t n = static_cast<size_t>(c.cfg.samples_per_symbol);
    const size_t bps = static_cast<size_t>(c.cfg.bitsPerSymbolTime());
    const std::string tag = std::string(c.name) + " at " + std::to_string(static_cast<int>(c.snr_db)) + " dB";

    // 1 + 2 on one realization.
    {
        std::mt19937 rng(5);
        const Samples rx = received(c, tx, rng);
        const std::vector<float> whole = demod(c, rx);
        const size_t z0 = cutAt(rx, c.cfg, 0.3);
        Samples cut = rx;
        for (size_t i = z0; i < cut.size(); ++i) cut[i] = 0.0f;
        const std::vector<float> bits = demod(c, cut);
        check(bits.size() == whole.size(), tag + ": a silent tail leaves the output length unchanged");
        bool zero = true;
        for (size_t i = (z0 / n) * bps; i < bits.size(); ++i) zero = zero && bits[i] == 0.0f;
        check(zero, tag + ": every bit of a silent symbol is an erasure (LLR 0)");
        const Samples heard(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(z0));
        const std::vector<float> alone = demod(c, heard);
        bool same = alone.size() <= bits.size();
        for (size_t i = 0; same && i < alone.size(); ++i) same = bits[i] == alone[i];
        check(same, tag + ": the heard symbols' bits are those of the heard span alone");
    }
    // 3: decode rate with a 15 % silent tail.
    int ok_whole = 0, ok_cut = 0;
    constexpr int kSeeds = 40;
    for (int seed = 0; seed < kSeeds; ++seed) {
        std::mt19937 rng(1000 + seed);
        const Samples rx = received(c, tx, rng);
        ok_whole += decodes(demod(c, rx), nbits);
        Samples cut = rx;
        for (size_t i = cutAt(rx, c.cfg, 0.15); i < cut.size(); ++i) cut[i] = 0.0f;
        ok_cut += decodes(demod(c, cut), nbits);
    }
    std::printf("  %s: whole %d/%d, last 15 %% silent %d/%d\n", tag.c_str(), ok_whole, kSeeds, ok_cut, kSeeds);
    check(ok_whole == kSeeds && ok_cut >= kSeeds - 2,
          tag + ": a frame whose last 15 % is silent decodes as an erasure-limited frame (>= 38/40)");
}

void testDifferentialReference() {
    const Case c{"DQPSK", mc_dpsk_presets::robust(), false, 20.0};
    const Bytes coded = codedFrame();
    MultiCarrierDPSKModulator mod(c.cfg);
    const Samples tx = mod.modulate(coded);
    std::mt19937 rng(9);
    const Samples rx = received(c, tx, rng);
    const size_t n = static_cast<size_t>(c.cfg.samples_per_symbol);
    const size_t bps = static_cast<size_t>(c.cfg.bitsPerSymbolTime());
    const size_t half = (rx.size() / (2 * n)) * n;
    // Span A: heard, then its last 4 symbols silent; span B: heard.
    Samples a(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(half));
    for (size_t i = a.size() - 4 * n; i < a.size(); ++i) a[i] = 0.0f;
    const Samples b(rx.begin() + static_cast<std::ptrdiff_t>(half), rx.end());
    MultiCarrierDPSKDemodulator d(c.cfg);
    d.demodulateSoft(SampleSpan(a.data(), a.size()));
    const auto saved = d.continuationState();
    const std::vector<float> bb = d.demodulateSoft(SampleSpan(b.data(), b.size()));
    bool first_erased = bb.size() > bps;
    for (size_t i = 0; first_erased && i < bps; ++i) first_erased = bb[i] == 0.0f;
    bool second_heard = false;
    for (size_t i = bps; i < 2 * bps && i < bb.size(); ++i) second_heard = second_heard || bb[i] != 0.0f;
    check(first_erased && second_heard,
          "DQPSK: after a span that ends silent, the next span's first symbol is an erasure, its second is not");
    check(saved.reference_silent, "DQPSK: the continuation state carries the silent reference");
    MultiCarrierDPSKDemodulator e(c.cfg);
    e.setReference(SampleSpan(rx.data(), n));
    const std::vector<float> eb = e.demodulateSoft(SampleSpan(b.data(), b.size()));
    bool heard = false;
    for (size_t i = 0; i < bps && i < eb.size(); ++i) heard = heard || eb[i] != 0.0f;
    check(heard, "DQPSK: a heard reference symbol is a reference");
    Samples silent_ref(n, 0.0f);
    MultiCarrierDPSKDemodulator f(c.cfg);
    f.setReference(SampleSpan(silent_ref.data(), n));
    const std::vector<float> fb = f.demodulateSoft(SampleSpan(b.data(), b.size()));
    bool erased = fb.size() > bps;
    for (size_t i = 0; erased && i < bps; ++i) erased = fb[i] == 0.0f;
    check(erased, "DQPSK: a silent reference symbol is no reference");
}

// Where one whole copy decodes only part of the time (15/20 here): a cut copy must add evidence.
constexpr double kJointSnrDb = -11.0;

void testMfskObservationAndJoint() {
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::level8();
    cfg.samples_per_symbol = 1024;
    cfg.mfsk_tones = v2::kHandshakeMfskTones;
    const Case c{"16-FSK", cfg, true, kJointSnrDb};
    const Bytes coded = codedFrame();
    const size_t nbits = coded.size() * 8;
    MultiCarrierDPSKModulator mod(cfg);
    const Samples tx = mod.modulate(coded);
    const size_t n = static_cast<size_t>(cfg.samples_per_symbol);
    const int bps = cfg.bitsPerSymbolTime();
    int joint_ok = 0, whole_ok = 0;
    bool marked = true;
    constexpr int kSeeds = 20;
    for (int seed = 0; seed < kSeeds; ++seed) {
        std::mt19937 rng(3000 + seed);
        Samples cut = received(c, tx, rng);
        const Samples whole = received(c, tx, rng);
        const size_t z0 = cutAt(cut, cfg, 0.4);
        for (size_t i = z0; i < cut.size(); ++i) cut[i] = 0.0f;
        MultiCarrierDPSKDemodulator d1(cfg), d2(cfg);
        d1.demodulateMfskSoft(SampleSpan(cut.data(), cut.size()));
        const auto o1 = d1.lastMfskObservation();
        const auto bits2 = d2.demodulateMfskSoft(SampleSpan(whole.data(), whole.size()));
        const auto o2 = d2.lastMfskObservation();
        const size_t nsym = whole.size() / n;
        marked = marked && o1.symbols == nsym && o1.silent.size() == nsym && o1.silentAt(nsym - 1) &&
                 !o1.silentAt(0) && o1.silentAt(z0 / n) && !o1.silentAt(z0 / n - 1);
        whole_ok += decodes(bits2, nbits);
        joint_ok += decodes(MultiCarrierDPSKDemodulator::jointMfskSoftBits({&o1, &o2}, bps), nbits);
    }
    std::printf("  16-FSK at %.0f dB: whole copy %d/%d, joint with a 40 %%-silent copy %d/%d\n", kJointSnrDb, whole_ok,
                kSeeds, joint_ok, kSeeds);
    check(marked, "16-FSK: the observation spans the frame, its silent symbols marked");
    check(whole_ok < kSeeds && joint_ok > whole_ok && joint_ok >= kSeeds - 1,
          "16-FSK: a copy 40 % silent still adds its heard symbols (joint beats the whole copy alone)");
}

}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    MultiCarrierDPSKConfig fsk = mc_dpsk_presets::level8();
    fsk.samples_per_symbol = 1024;
    fsk.mfsk_tones = v2::kHandshakeMfskTones;
    testCase({"16-FSK", fsk, true, -8.0});
    testCase({"DBPSK", mc_dpsk_presets::robust_mid(), false, 2.0});
    testCase({"DQPSK", mc_dpsk_presets::robust(), false, 6.0});
    testDifferentialReference();
    testMfskObservationAndJoint();
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
