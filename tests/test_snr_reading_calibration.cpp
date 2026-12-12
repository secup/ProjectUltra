// test_snr_reading_calibration.cpp - the reading levels against the receiver's own estimators.
//
// Each waveform's reading (its DECODING SNR) should sit from a CONNECT's on one channel by its TX
// level gap (readingOverConnectDb below): the data clip's gain over the control clip for MC-DPSK
// DATA, the crest table (ultra/tx_level.hpp) for each OFDM rung. That rests on two things the TX
// level test does not see: that each estimator reads its waveform's own average level (the OFDM
// meter reads the LTS and pilots, not the clipped data), and the 16-FSK mapping (a 16-FSK DATA frame
// reads on the control scale, like a CONNECT). (Until 2026-12-11 the same gaps converted readings to
// the channel scale, INV-SNR-READING-001's channelSnrDb; the channel SNR is now measured per span,
// INV-SNR-SCALE-001, and these readings stay the decoders' own.) Covered: the CONNECT, MC-DPSK DATA on DBPSK / DQPSK / 16-FSK / 16-FSK-F,
// every commandable wideband OFDM rung and three 500 Hz rungs. Here each waveform is rendered by
// ModemEngine, scaled to one transmitter peak (radio::normalizeTxBurstForHardware, a radio's TX
// path), passed through white noise at one in-band level, and decoded by a ModemEngine receiver; the
// reading the frame carries to the protocol is compared with the CONNECT's.
//
// Prints the measured offsets (the table to compare when a level moves) and fails when one is off
// its prediction by more than kToleranceDb.

#include "gui/modem/modem_engine.hpp"
#include "phy/core/snr_scale.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/rung_catalog.hpp"
#include "ultra/in_band.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/logging.hpp"
#include "ultra/snr_reading.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/tx_level.hpp"

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <random>
#include <string>
#include <utility>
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
// (a CONNECT reads ~27 dB), a noisy one (a CONNECT reads ~4.5 dB) where clip distortion is small beside
// the noise, and a weak one (~-1.5 dB) in the range a session runs 16-FSK.
constexpr float kNoiseQuietRms = 0.3048f * 0.0316f;  // -30 dB
constexpr float kNoiseNoisyRms = 0.3048f * 0.5f;     // -6 dB
constexpr float kNoiseWeakRms = 0.3048f;             // 0 dB
constexpr int kFrames = 3;                           // frames per waveform (noise realizations)
constexpr float kToleranceDb = 1.0f;

// How far a reading on `level` sits above a CONNECT's on one channel, at one transmitter peak: the
// waveforms' TX level gaps. NaN for an OFDM rung not in the crest table, or an unknown level.
float readingOverConnectDb(ReadingLevel level, Modulation mod, CodeRate rate) {
    switch (level) {
        case ReadingLevel::McDpskData: return snr_scale::mcDpskDbpskDataOverControlReadingDb();
        case ReadingLevel::Ofdm: return -tx_level::ofdmBelowHandshakeDb(mod, rate);
        case ReadingLevel::McDpskControl: return 0.0f;
        case ReadingLevel::Unknown:
        default: return NAN;
    }
}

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
    radio::normalizeTxBurstForHardware(burst, kRadioPeak);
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

Level ofdmLevel(WaveformMode mode, Modulation mod, CodeRate rate, std::mt19937& rng,
                float noise_rms = kNoiseQuietRms) {
    Level out{std::string(mode == WaveformMode::OFDM_NARROW ? "OFDM 500 Hz " : "OFDM ") +
                  modulationToString(mod) + " " + codeRateToString(rate),
              {}, {}};
    for (int k = 0; k < kFrames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(mode, mod, rate);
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
        rx.joinConnectedSession(mode, mod, rate);
        rx.setCarrierLdpcInterleaver(true);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(mode, mod, rate, cw, 0, 0);
        for (const auto& r : receive(rx, onAir(burst, rng, noise_rms))) {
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
    for (float noise : {kNoiseQuietRms, kNoiseNoisyRms, kNoiseWeakRms}) {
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
        // 16-FSK is constant-envelope (the clip leaves it whole) and its readings are mapped onto the
        // control scale (snr_scale::kMfskOverDbpskReadingDb, the TX level gap measured on the render): it
        // reads like a CONNECT. On the quiet channel it is past its estimator's range: the tones' image
        // cross-talk floors a 16-FSK reading at ~28 dB before the mapping (CTest SnrTruth).
        for (Modulation mod : {Modulation::DBPSK, Modulation::DQPSK, Modulation::MFSK16,
                               Modulation::MFSK16_FAST}) {
            const Level l = mcDpskDataLevel(mod, rng, noise);
            const ReadingLevel level = mcDpskReadingLevel(mod, /*data_frame=*/true);
            const float predicted = readingOverConnectDb(level, mod, CodeRate::AUTO);
            const char* skip = nullptr;
            if (mod == Modulation::DQPSK) skip = "BUG-DQPSK-DATA-READING-FLOOR";
            else if (mod == Modulation::DBPSK && noise == kNoiseQuietRms)
                skip = "the data clip's distortion caps it here";
            else if (isMfskModulation(mod) && noise == kNoiseQuietRms)
                skip = "above the 16-FSK estimator's range";
            check(l.readings.empty() || l.last.level == level,
                  l.name + ": carries its level (" + readingLevelToString(level) + ")");
            compare(l, predicted,
                    level == ReadingLevel::McDpskData ? "the data clip's gain over the control clip"
                                                      : "the CONNECT's level",
                    skip);
        }
        if (noise == kNoiseWeakRms) continue;  // below the OFDM rungs judged here
        // Wideband: every rung on the quiet channel, printed - the CONNECT's reading there is its
        // decoding SNR, capped by its own control clip (CTest SnrTruth: -1.0 dB at a 28 dB span), so a
        // gap from it is not the TX level gap. Judged on the noisy channel, where both readings are
        // inside their certified ranges, on the rungs that decode there.
        for (uint8_t id : protocol::rung::kBySpeed) {
            const auto* r = protocol::rung::ofdm(id);
            if (!protocol::rung::commandable(*r)) continue;
            const bool decodes_noisy = r->mod == Modulation::QPSK &&
                                       (r->rate == CodeRate::R1_4 || r->rate == CodeRate::R1_2);
            if (noise == kNoiseNoisyRms && !decodes_noisy) continue;
            const Level l = ofdmLevel(WaveformMode::OFDM_CHIRP, r->mod, r->rate, rng, noise);
            compare(l, readingOverConnectDb(ReadingLevel::Ofdm, r->mod, r->rate),
                    "its rung's crest gap from the CONNECT",
                    noise == kNoiseQuietRms ? "the CONNECT's reading is clip-limited here" : nullptr);
        }
        // 500 Hz (OFDM_NARROW, 21 carriers): the same in-band convention (noise in 3 kHz, the
        // transmitter's peak), so the same conversion must hold. Its connect pick reads the
        // narrowband handshake; a 500 Hz frame's reading on the channel scale is what the climb's
        // decisions and the monitor compare.
        // The rung catalog holds the WIDEBAND rungs' crest gaps; a 500 Hz rung rides lower (CTest
        // SnrTruthOfdm measures QPSK R1/2 3.9 dB and 16QAM R2/3 2.2 dB under the CONNECT, against the
        // wideband 2.7 and 0.7): printed, not judged, until the one-scale span table carries 500 Hz.
        // (Its QPSK and 8PSK readings flattened near 26 dB until 2026-12-10: the LTS meter's guard
        // bins held the TX clip's regrowth, BUG-NARROW-PSK-READING-CEILING.)
        for (const auto& [mod, rate] : {std::pair{Modulation::QPSK, CodeRate::R1_2},
                                        std::pair{Modulation::QAM8, CodeRate::R2_3},
                                        std::pair{Modulation::QAM16, CodeRate::R2_3}}) {
            const bool psk = mod != Modulation::QAM16;
            if (!psk && noise != kNoiseQuietRms) continue;
            const Level l = ofdmLevel(WaveformMode::OFDM_NARROW, mod, rate, rng, noise);
            compare(l, readingOverConnectDb(ReadingLevel::Ofdm, mod, rate),
                    "its rung's crest gap from the CONNECT", "no 500 Hz level in the rung catalog");
        }
    }
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
