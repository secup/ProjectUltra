// The responder's tone CONNECT_ACK is keyed on the ACK staircase's rung for the CONNECT it answers
// (INV-HANDSHAKE-TONE-ACK-001, BUG-CONNECT-ACK-TONE-STALE-STAIRCASE). The staircase is fed each decoded
// frame's reading by StationCore; until 2026-12-09 the shared binding fed it AFTER the protocol had
// handled the frame, and the CONNECT_ACK is keyed inside that handling: a station's first CONNECT_ACK
// went out on the staircase's start value, the 25 ms baseline (850 ms), whatever the CONNECT read. GUI
// gate at AWGN -10 dB: the CONNECT read -15.7 dB, the 25 ms tone went unheard in 3 of 4 runs, and each
// connect waited one more CONNECT for the frame (+28 s).
//
// A StationCore station (ModemEngine + ProtocolEngine, the GUI's and the TNC's shared core) hears a
// wideband CONNECT that asks for a tone CONNECT_ACK, at an SNR whose channel SNR puts the staircase on
// another rung than its 25 ms start value; the audio it keys must be the tone on that frame's rung.
// Since 2026-12-11 the staircase reads the channel SNR (the dial, INV-SNR-SCALE-001), on which a
// CONNECT that still decodes lands on the 25 ms rung at the bottom: the test runs high, where the
// CONNECT's rung is 12 ms (the precondition fails if that moves, and the SNR needs moving).

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "gui/modem/tone_ack_staircase.hpp"
#include "protocol/connect_ack_tone.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
namespace tba = ultra::waveform::tone_burst_ack;
using protocol::ConnectionState;
using protocol::WaveformMode;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

constexpr size_t kFs = 48000;
constexpr size_t kChunk = 960;  // 20 ms, the GUI's receive cadence

// The burst at `snr_db` in-band: white noise whose power in a 3 kHz band (of the 24 kHz the samples
// carry) is the burst's mean power over its keyed span, scaled down by the SNR.
std::vector<float> onAirAt(const std::vector<float>& burst, double snr_db, uint32_t seed) {
    double p = 0.0;
    size_t first = burst.size(), last = 0;
    for (size_t i = 0; i < burst.size(); ++i) {
        if (burst[i] != 0.0f) {
            first = std::min(first, i);
            last = i;
        }
        p += static_cast<double>(burst[i]) * burst[i];
    }
    const size_t keyed = last >= first ? last - first + 1 : 1;
    p /= static_cast<double>(keyed);
    const double in_band_share = 3000.0 / (kFs / 2.0);
    const double sigma = std::sqrt(p / std::pow(10.0, snr_db / 10.0) / in_band_share);
    std::vector<float> air(kFs / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + 6 * kFs, 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, sigma);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

void responderKeysTheToneOnTheConnectsRung() {
    ModemEngine caller;
    caller.setLogPrefix("ALPHA");
    auto connect = v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO",
        protocol::ModeCapabilities::ALL | protocol::ModeCapabilities::PHY_MASK_V1,
        static_cast<uint8_t>(WaveformMode::AUTO));
    connect.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
    const auto burst = caller.transmit(connect.serialize());

    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(true);
    protocol::ConnectionConfig cfg;
    protocol::ProtocolEngine p(cfg);
    p.setLocalCallsign("BRAVO");
    StationCore core(m, p);
    std::vector<std::vector<float>> keyed;
    StationFrontend fe;
    fe.queue_tx = [&](const std::vector<float>& samples, const char*, bool, bool) {
        keyed.push_back(samples);
        return true;
    };
    fe.tx_active = [] { return false; };
    core.install(std::move(fe));

    // The CONNECT's channel SNR, as the binding hands it to the staircase.
    snr_scale::ChannelSnr connect_channel;
    m.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success && r.frame_type == v2::FrameType::CONNECT) connect_channel = r.channel_snr;
    });
    const auto air = onAirAt(burst, 20.0, 51);
    for (size_t i = 0; i < air.size(); i += kChunk) {
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        m.processRxBuffer();
        core.tick();  // ticks the protocol on the station clock (the audio fed)
    }
    check(p.getState() == ConnectionState::CONNECTED, "the station answers the CONNECT at 20 dB");

    // The rung the CONNECT's own channel SNR gives (a fresh staircase: nothing but this frame).
    check(connect_channel.estimated(), "the CONNECT carries a channel SNR");
    ToneAckStaircase fresh;
    fresh.noteFrame(connect_channel.db, m.hasFadingIndex() ? m.getFadingIndex() : NAN);
    const uint32_t rung_ms = fresh.choose().symbol_ms;
    std::printf("CONNECT channel SNR %.1f dB: the %u ms rung\n", connect_channel.db, rung_ms);
    check(rung_ms != tba::kBaselineSymbolMs,
          "precondition: the CONNECT's channel SNR is off the 25 ms rung (else this test proves nothing)");

    ModemEngine ref;
    const auto tone_at_rung = ref.transmitConnectAckTone(
        v2::connectAckTonePayload(v2::packConnectAckWord(v2::ConnectAckTone{})), rung_ms,
        v2::connectAckCrcDomain(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO")), false);
    const auto tone_at_baseline = ref.transmitConnectAckTone(
        v2::connectAckTonePayload(v2::packConnectAckWord(v2::ConnectAckTone{})),
        tba::kBaselineSymbolMs,
        v2::connectAckCrcDomain(v2::hashCallsign("ALPHA"), v2::hashCallsign("BRAVO")), false);
    std::printf("keyed %zu burst(s), the last %zu samples (the rung's tone %zu, the 25 ms tone %zu)\n",
                keyed.size(), keyed.empty() ? size_t{0} : keyed.back().size(), tone_at_rung.size(),
                tone_at_baseline.size());
    check(keyed.size() == 1 && keyed.back().size() == tone_at_rung.size(),
          "the tone CONNECT_ACK is keyed on the rung of the CONNECT it answers, not the 25 ms start value");
    p.abort();
}

}  // namespace

int main() {
    responderKeysTheToneOnTheConnectsRung();
    std::printf("%s\n", failures == 0 ? "ConnectAckToneStation: PASS" : "ConnectAckToneStation: FAIL");
    return failures == 0 ? 0 : 1;
}
