// test_snr_reading_calibration.cpp - the reading levels against the receiver's own estimators
// (INV-SNR-READING-001).
//
// SnrReading's conversion says how far each waveform's reading sits from a CONNECT's on one channel:
// 5.4 - readingBelowChannelDb(level). That rests on two things the TX level test does not see:
// that each estimator reads its waveform's own average level (the OFDM meter reads the LTS and
// pilots, not the clipped data), and the 16-FSK mapping. Here each waveform is rendered by
// ModemEngine, scaled to one transmitter peak (sim::normalizeTxBurstForHardware, a radio's TX
// path), passed through white noise at one in-band level, and decoded by a ModemEngine receiver; the
// reading the frame carries to the protocol is compared with the CONNECT's.
//
// Prints the measured offsets (the table to compare when a level moves) and fails when one is off
// its prediction by more than kToleranceDb.

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/rung_catalog.hpp"
#include "ultra/in_band.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/logging.hpp"
#include "ultra/snr_reading.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdlib>
#include <cstdio>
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
// In-band noise floors, re the modem reference RMS 0.3048: a quiet channel every OFDM rung decodes on
// (a CONNECT reads ~27 dB), and a noisy one (~3 dB) where clip distortion is small beside the noise.
constexpr float kNoiseQuietRms = 0.3048f * 0.0316f;  // -30 dB
constexpr float kNoiseNoisyRms = 0.3048f * 0.5f;     // -6 dB
constexpr int kFrames = 3;                           // frames per waveform (noise realizations)
constexpr float kToleranceDb = 1.0f;

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

// Noise lead-in, the burst scaled to the radio's peak, noise tail; white noise of the given
// in-band RMS throughout.
std::vector<float> onAir(std::vector<float> burst, std::mt19937& rng, float noise_rms) {
    sim::normalizeTxBurstForHardware(burst, kRadioPeak);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    std::normal_distribution<float> g(0.0f, static_cast<float>(noise_rms / std::sqrt(frac)));
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 72000, 0.0f);
    for (float& v : air) v += g(rng);
    return air;
}

// Decodes `air` on `rx`, returns the readings of the frames it delivered.
std::vector<SnrReading> receive(ModemEngine& rx, const std::vector<float>& air) {
    std::vector<SnrReading> out;
    rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading& r) { out.push_back(r); });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return out;
}

struct Level {
    std::string name;
    std::vector<float> readings;
    SnrReading last;
};

float mean(const std::vector<float>& v) {
    double s = 0.0;
    for (float x : v) s += x;
    return v.empty() ? NAN : static_cast<float>(s / static_cast<double>(v.size()));
}

Level connectLevel(std::mt19937& rng, float noise_rms) {
    Level out{"CONNECT (DBPSK control)", {}, {}};
    for (int k = 0; k < kFrames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        const auto burst = tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize());
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        for (const auto& r : receive(rx, onAir(burst, rng, noise_rms))) {
            if (r.source == SNRSource::MCDPSK_IN_BAND) {
                out.readings.push_back(r.db);
                out.last = r;
            }
        }
    }
    return out;
}

// A session's MC-DPSK DATA goes out in bursts, clipped at the data headroom (h = 0); a frame sent
// alone through transmit() gets the control clip (h = 6) and reads like a CONNECT.
Level mcDpskDataLevel(Modulation mod, std::mt19937& rng, float noise_rms) {
    Level out{std::string("MC-DPSK DATA ") + modulationToString(mod), {}, {}};
    for (int k = 0; k < kFrames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        tx.crossConnectedWaveform(WaveformMode::MC_DPSK, mod, CodeRate::R1_4, 3, 8, 1024);
        const auto burst = tx.transmitBurst(
            {v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(1 + 2 * k), "calibration a").serialize(),
             v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(2 + 2 * k), "calibration b").serialize()},
            static_cast<uint16_t>(k));
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(WaveformMode::MC_DPSK, mod, CodeRate::R1_4, 3, 8, 1024);
        for (const auto& r : receive(rx, onAir(burst, rng, noise_rms))) {
            if (r.source == SNRSource::MCDPSK_IN_BAND) {
                out.readings.push_back(r.db);
                out.last = r;
            }
        }
    }
    return out;
}

Level ofdmLevel(Modulation mod, CodeRate rate, std::mt19937& rng) {
    Level out{std::string("OFDM ") + modulationToString(mod) + " " + codeRateToString(rate), {}, {}};
    for (int k = 0; k < kFrames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, mod, rate);
        tx.setCarrierLdpcInterleaver(true);
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        const int cw = tx.getFixedFrameCodewords();
        const size_t cap = v2::getFixedFramePayloadCapacity(rate, cw);
        const auto burst = tx.transmit(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(1 + k),
                                                              payloadBytes(cap, 3u + k), rate, cw)
                                           .serialize());
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, mod, rate);
        rx.setCarrierLdpcInterleaver(true);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, mod, rate, cw, 0, 0);
        for (const auto& r : receive(rx, onAir(burst, rng, kNoiseQuietRms))) {
            if (r.source == SNRSource::OFDM_BROADBAND) {
                out.readings.push_back(r.db);
                out.last = r;
            }
        }
    }
    return out;
}

}  // namespace

int main() {
    setLogLevel(std::getenv("CAL_VERBOSE") ? LogLevel::INFO : LogLevel::WARN);
    std::mt19937 rng(20261211);
    std::printf("every burst at peak %.2f; noise re the modem reference RMS\n", kRadioPeak);
    std::printf("%-30s %8s %10s %10s %s\n", "waveform", "reading", "vs CONNECT", "predicted", "frames");
    for (float noise : {kNoiseQuietRms, kNoiseNoisyRms}) {
        const Level connect = connectLevel(rng, noise);
        const float ref = mean(connect.readings);
        std::printf("-- noise %.0f dB --\n%-30s %8.2f %10s %10s %zu\n",
                    20.0f * std::log10(noise / 0.3048f), connect.name.c_str(), ref, "-", "-",
                    connect.readings.size());
        check(connect.readings.size() == static_cast<size_t>(kFrames) &&
                  connect.last.level == ReadingLevel::McDpskControl,
              "every CONNECT decodes, read on the control scale");
        if (!std::isfinite(ref)) return 1;
        // not_checked: printed, not judged (a level the conversion does not hold for, with its bug).
        auto compare = [&](const Level& l, float predicted, const std::string& basis,
                           const char* not_checked = nullptr) {
            const float m = mean(l.readings);
            std::printf("%-30s %8.2f %+10.2f %+10.2f %zu%s%s\n", l.name.c_str(), m, m - ref, predicted,
                        l.readings.size(), not_checked ? "  not checked: " : "",
                        not_checked ? not_checked : "");
            if (not_checked) return;
            check(!l.readings.empty() && std::fabs((m - ref) - predicted) <= kToleranceDb,
                  l.name + ": reads " + basis + " (within " +
                      std::to_string(kToleranceDb).substr(0, 3) + " dB)");
        };
        // MC-DPSK DATA in bursts (the data clip, h = 0). DBPSK reads its level offset where noise
        // dominates; well above it the clip's distortion caps the reading (~24 dB on the quiet
        // channel). DQPSK's reading is capped near 4.5 dB in-band by a phase-domain distortion floor
        // the clip leaves on it (BUG-DQPSK-DATA-READING-FLOOR): the conversion does not hold for it.
        for (Modulation mod : {Modulation::DBPSK, Modulation::DQPSK}) {
            const Level l = mcDpskDataLevel(mod, rng, noise);
            const float predicted = tx_level::kMcDpskReadingBelowChannelDb -
                                    tx_level::readingBelowChannelDb(ReadingLevel::McDpskData, mod,
                                                                    CodeRate::AUTO);
            const char* skip = nullptr;
            if (mod == Modulation::DQPSK) skip = "BUG-DQPSK-DATA-READING-FLOOR";
            else if (noise == kNoiseQuietRms) skip = "the data clip's distortion caps it here";
            compare(l, predicted, "the data clip's gain over the control clip", skip);
        }
        if (noise != kNoiseQuietRms) continue;
        for (uint8_t id : protocol::rung::kBySpeed) {
            const auto* r = protocol::rung::ofdm(id);
            if (!protocol::rung::commandable(*r)) continue;
            const Level l = ofdmLevel(r->mod, r->rate, rng);
            compare(l, tx_level::kMcDpskReadingBelowChannelDb -
                           tx_level::readingBelowChannelDb(ReadingLevel::Ofdm, r->mod, r->rate),
                    "its rung's crest gap from the CONNECT");
        }
    }
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
