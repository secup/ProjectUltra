// test_snr_sanity_levels.cpp - the SNR-SANITY test compares a frame's reading with physical
// readings of its own level (BUG-SNR-SANITY-CROSS-LEVEL, INV-SNR-READING-001).
//
// A physical reading is the power of its own frame's span over the noise, so frames sent at
// different levels read one channel at different values. An MC-DPSK session that climbs from
// 16-FSK-F to DQPSK fills the decoder's physical ring with 16-FSK-F frames; a DQPSK DATA frame,
// clipped at the data headroom, reads ~4 dB above them on the same channel (GUI AWGN 1 dB: -0.6
// against -4.6). Judged against that ring, every DQPSK reading was "meter suspect" and dropped from
// rate selection, and the waveform follow judged the DQPSK spell on the last 16-FSK-F reading.
//
// One receiver hears three 16-FSK-F bursts, then three DQPSK bursts, at a white-noise level where the
// session runs DQPSK (a CONNECT reads ~-4 dB); every DQPSK frame must reach the protocol with its
// MC-DPSK reading.

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/snr_reading.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kRadioPeak = 0.8f;
// In-band noise +2 dB re the modem reference RMS 0.3048: a CONNECT at this peak reads ~-4 dB, the
// channel where a GUI session climbs from 16-FSK-F to DQPSK.
constexpr float kNoiseRms = 0.3048f * 1.2589f;

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

std::vector<float> onAir(std::vector<float> burst, std::mt19937& rng) {
    sim::normalizeTxBurstForHardware(burst, kRadioPeak);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    std::normal_distribution<float> g(0.0f, static_cast<float>(kNoiseRms / std::sqrt(frac)));
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 240000, 0.0f);  // 5 s: the last frame decodes
    for (float& v : air) v += g(rng);
    return air;
}

struct Delivered {
    SnrReading reading;
};

std::vector<Delivered> receive(ModemEngine& rx, const std::vector<float>& air) {
    std::vector<Delivered> out;
    rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading& r) { out.push_back({r}); });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    float m = 0.0f, sd = 0.0f;
    const size_t n = rx.physicalSnrStats(m, sd);
    std::printf("  ring: %zu samples, mean %.2f dB, spread %.2f dB\n", n, m, sd);
    return out;
}

std::vector<float> dataBurst(ModemEngine& tx, uint16_t group) {
    return tx.transmitBurst(
        {v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(1 + 2 * group), "sanity a").serialize(),
         v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(2 + 2 * group), "sanity b").serialize()},
        group);
}

}  // namespace

int main() {
    setLogLevel(std::getenv("SANITY_VERBOSE") ? LogLevel::INFO : LogLevel::WARN);
    std::mt19937 rng(20261210);

    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);

    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::MFSK16_FAST, CodeRate::R1_4, 3, 8, 1024);

    // 16-FSK-F spell: its frames fill the physical ring at their own level.
    int fsk_physical = 0;
    double fsk_physical_lin = 0.0;
    uint16_t group = 0;
    for (int b = 0; b < 3; ++b, ++group) {
        for (const auto& d : receive(rx, onAir(dataBurst(tx, group), rng))) {
            std::printf("16-FSK-F frame: %6.2f dB %-14s physical %6.2f dB\n", d.reading.db,
                        snrSourceToString(d.reading.source), d.reading.physical_db);
            if (std::isfinite(d.reading.physical_db)) {
                ++fsk_physical;
                fsk_physical_lin += std::pow(10.0, d.reading.physical_db / 10.0);
            }
        }
    }
    check(fsk_physical >= 3, "the 16-FSK-F spell puts >= 3 physical readings in the ring");

    // The receiver climbs to DQPSK (the sender switches between bursts; the receiver re-demodulates a
    // failed first frame at the other rungs).
    tx.setDataMode(Modulation::DQPSK, CodeRate::R1_4);
    int dqpsk_frames = 0, dqpsk_kept = 0, dqpsk_physical = 0;
    double dqpsk_sum = 0.0, dqpsk_physical_sum = 0.0;
    for (int b = 0; b < 3; ++b, ++group) {
        for (const auto& d : receive(rx, onAir(dataBurst(tx, group), rng))) {
            // Every frame of these bursts is DQPSK (an excluded reading loses its waveform tag).
            ++dqpsk_frames;
            std::printf("DQPSK frame:    %6.2f dB %-14s physical %6.2f dB\n", d.reading.db,
                        snrSourceToString(d.reading.source), d.reading.physical_db);
            dqpsk_sum += d.reading.db;  // the reading, whatever source it was routed as
            if (d.reading.source == SNRSource::MCDPSK_IN_BAND) ++dqpsk_kept;
            if (std::isfinite(d.reading.physical_db)) {
                ++dqpsk_physical;
                dqpsk_physical_sum += d.reading.physical_db;
            }
        }
    }
    const double fsk_physical_db = fsk_physical > 0 ? 10.0 * std::log10(fsk_physical_lin / fsk_physical) : NAN;
    std::printf("16-FSK-F physical mean %.2f dB; DQPSK readings kept %d of %d (all: mean %.2f dB)\n",
                fsk_physical_db, dqpsk_kept, dqpsk_frames,
                dqpsk_frames > 0 ? dqpsk_sum / dqpsk_frames : NAN);
    check(dqpsk_frames >= 2, "the DQPSK bursts decode (>= 2 frames)");
    // The case under test: a DQPSK reading above the 16-FSK-F ring by more than the test's margin.
    check(dqpsk_frames > 0 && dqpsk_sum / dqpsk_frames > fsk_physical_db + 2.5,
          "DQPSK reads > 2.5 dB above the 16-FSK-F physical ring (the case the old test convicted)");
    check(dqpsk_frames > 0 && dqpsk_kept == dqpsk_frames,
          "every DQPSK frame reaches the protocol with its MC-DPSK reading");
    // A decoded frame's physical SNR stands below the 3 dB presence test (its CRC answered presence):
    // these DQPSK spans measure ~0 dB physical, which the presence test refused, so no DQPSK burst
    // at in-band 1-3 dB carried a physical reading and the follow never crossed up from DQPSK
    // (BUG-PHYSICAL-SNR-PRESENCE-GATE-ON-DECODED). The physical reading and the data-aided one measure
    // the same span here; they agree within the physical cap's margin (kPhysicalEntryCapMarginDb).
    const double dqpsk_physical_mean =
        dqpsk_physical > 0 ? dqpsk_physical_sum / dqpsk_physical : NAN;
    std::printf("DQPSK physical readings %d of %d, mean %.2f dB\n", dqpsk_physical, dqpsk_frames,
                dqpsk_physical_mean);
    check(dqpsk_frames > 0 && dqpsk_physical == dqpsk_frames,
          "every decoded DQPSK frame carries its physical SNR");
    check(dqpsk_physical > 0 && std::fabs(dqpsk_physical_mean - dqpsk_sum / dqpsk_frames) <= 2.0,
          "the DQPSK physical SNR agrees with the reading within 2 dB");

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
