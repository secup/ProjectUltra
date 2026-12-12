// test_mcdpsk_cfo_step.cpp - BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND (INV-CFO-007).
//
// A connected MC-DPSK session holds a measured CFO (setKnownCFO, as ModemEngine seeds it at
// connect). The link's frequency then steps by 4 Hz - inside the 4.8 Hz wideband chirp phantom
// bound, so the connected 1 Hz clamp replaces every chirp reading with the held value and no chirp
// rule ever moves it; MC-DPSK has no LTS stage to correct it. At -3 dB a DQPSK burst then fails
// (the 4 Hz error costs ~2.5 dB). The rule under test: a frame that FAILED at the held CFO is
// demodulated once more at its own chirp's reading (the continuation frames at their burst's), and
// only a CRC pass there moves the session's CFO.
//   1. step: the burst decodes, the step is adopted (tracked CFO and session reference ~11.3 Hz);
//   2. no step: no frame asks for a second demodulation;
//   3. step, payload silenced: the hypothesis is tried and fails, the held CFO stays;
//   4. a failed frame whose chirp reading the tracker took (0.5 Hz, inside the clamp): no
//      second demodulation;
//   5. frames that decode at the held CFO despite the step (DBPSK, 4 Hz, 0 dB): no second
//      demodulation and no step - a passing frame never pays.
// The signal chain is lowsnr_floor's (the GUI gate's --snr-db scale): a 0.5-peak transmitter, AWGN
// and the receiver's band-limiting filter.

#include "ultra/in_band.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

int g_fail = 0;
void check(bool ok, const char* msg) {
    std::printf("%s %s\n", ok ? "ok:  " : "FAIL:", msg);
    if (!ok) ++g_fail;
}

constexpr int kFrames = 3;

struct Outcome {
    int decoded = 0;
    uint32_t redecodes = 0;
    uint32_t adopted = 0;
    float tracked_hz = 0.0f;
    float reference_hz = 0.0f;
};

std::vector<float> bandLimit(const std::vector<float>& x) {
    const auto& taps = ultra::in_band::coefficients();
    std::vector<float> y(x.size(), 0.0f);
    const size_t L = taps.size(), d = L / 2;
    for (size_t n = 0; n < x.size(); ++n) {
        double acc = 0.0;
        for (size_t k = 0; k < L; ++k) {
            const long idx = long(n) + long(d) - long(k);
            if (idx >= 0 && idx < long(x.size())) acc += double(taps[k]) * x[size_t(idx)];
        }
        y[n] = float(acc);
    }
    return y;
}

Outcome runBurst(float channel_cfo_hz, float held_cfo_hz, float snr_db, bool silence_payload,
                 uint64_t seed, Modulation mod = Modulation::DQPSK) {
    auto cfg = mc_dpsk_presets::level8();
    cfg.samples_per_symbol = 1024;
    const CodeRate rate = CodeRate::R1_4;
    std::vector<Bytes> frames;
    for (int f = 0; f < kFrames; ++f) {
        Bytes payload(52, 0x5A);
        payload[0] = static_cast<uint8_t>(f);
        auto df = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(7 + f), payload,
                                          rate);
        if (f + 1 < kFrames) df.flags |= v2::Flags::MORE_FRAG;
        frames.push_back(df.serialize());
    }
    gui::StreamingEncoder enc;
    enc.setMode(protocol::WaveformMode::MC_DPSK);
    enc.setMCDPSKConfig(cfg);
    enc.setDataMode(mod, rate);
    enc.setFixedFrameCodewords(3);
    enc.setMcDpskCompactFrames(true);
    auto burst = enc.encodeBurstLight(frames);
    (void)radio::normalizeTxBurstForHardware(burst, 0.5f);
    if (silence_payload) {
        // Keep the dual chirp (its reading is the hypothesis), silence the frames' data.
        const size_t keep = std::min(burst.size(), size_t(48000) * 2);
        std::fill(burst.begin() + static_cast<std::ptrdiff_t>(keep), burst.end(), 0.0f);
    }
    std::vector<float> audio(24000, 0.0f);
    audio.insert(audio.end(), burst.begin(), burst.end());
    audio.resize(audio.size() + 96000, 0.0f);
    ota_channel_core::SimulatedChannel ch;
    ch.setSeed(seed);
    ch.configure(snr_db, ota_channel_core::ChannelType::AWGN);
    ch.setTxCFO(channel_cfo_hz);
    ch.transmitFromA(audio);
    audio = bandLimit(ch.receiveForB(audio.size()));

    gui::StreamingDecoder dec;
    dec.setLogPrefix("STEP");
    dec.setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/true);
    dec.setMCDPSKConfig(cfg);
    dec.setDataMode(mod, rate);
    dec.setFixedFrameCodewords(3);
    dec.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    dec.setKnownCFO(held_cfo_hz);
    std::vector<bool> got(kFrames, false);
    auto drain = [&]() {
        while (dec.hasFrame()) {
            auto r = dec.getFrame();
            if (!r.success) continue;
            const auto d = v2::DataFrame::deserialize(r.frame_data);
            if (!d || d->payload.empty()) continue;
            const int f = d->payload[0];
            if (f >= 0 && f < kFrames && d->seq == 7 + f) got[static_cast<size_t>(f)] = true;
        }
    };
    for (size_t pos = 0; pos < audio.size(); pos += 4800) {
        dec.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
        dec.processBuffer();
        drain();
    }
    Outcome out;
    out.decoded = static_cast<int>(std::count(got.begin(), got.end(), true));
    out.redecodes = dec.cfoStepRedecodesForTesting();
    out.adopted = dec.cfoStepsAdoptedForTesting();
    out.tracked_hz = dec.getLastCFO();
    out.reference_hz = dec.sessionReferenceCFOForTesting();
    return out;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    char m[240];
    for (uint64_t seed : {11ull, 23ull, 43ull}) {
        const auto step = runBurst(11.3f, 7.3f, -3.0f, false, seed);
        std::snprintf(m, sizeof(m),
                      "seed %llu, held 7.3 Hz, link 11.3 Hz, -3 dB: %d/%d frames, %u re-decodes, "
                      "%u adopted, tracked %.2f Hz, reference %.2f Hz",
                      static_cast<unsigned long long>(seed), step.decoded, kFrames, step.redecodes,
                      step.adopted, step.tracked_hz, step.reference_hz);
        check(step.decoded >= kFrames - 1 && step.adopted == 1 &&
                  std::abs(step.tracked_hz - 11.3f) < 0.3f &&
                  std::abs(step.reference_hz - 11.3f) < 0.3f,
              m);

        const auto none = runBurst(7.3f, 7.3f, -3.0f, false, seed);
        std::snprintf(m, sizeof(m), "seed %llu, no step: %d/%d frames, %u re-decodes, %u adopted",
                      static_cast<unsigned long long>(seed), none.decoded, kFrames, none.redecodes,
                      none.adopted);
        check(none.redecodes == 0 && none.adopted == 0 && none.decoded >= kFrames - 1, m);

        const auto dead = runBurst(11.3f, 7.3f, -3.0f, true, seed);
        std::snprintf(m, sizeof(m),
                      "seed %llu, step, payload silenced: %d frames, %u re-decodes, %u adopted, "
                      "tracked %.2f Hz",
                      static_cast<unsigned long long>(seed), dead.decoded, dead.redecodes,
                      dead.adopted, dead.tracked_hz);
        check(dead.decoded == 0 && dead.redecodes >= 1 && dead.adopted == 0 &&
                  std::abs(dead.tracked_hz - 7.3f) < 0.05f,
              m);

        const auto taken = runBurst(7.8f, 7.3f, -3.0f, true, seed);
        std::snprintf(m, sizeof(m),
                      "seed %llu, 0.5 Hz off (chirp reading taken), payload silenced: %u re-decodes",
                      static_cast<unsigned long long>(seed), taken.redecodes);
        check(taken.decoded == 0 && taken.redecodes == 0 && taken.adopted == 0, m);

        const auto pass = runBurst(11.3f, 7.3f, 0.0f, false, seed, Modulation::DBPSK);
        std::snprintf(m, sizeof(m),
                      "seed %llu, DBPSK decodes through the step at 0 dB: %d/%d frames, %u "
                      "re-decodes, %u adopted",
                      static_cast<unsigned long long>(seed), pass.decoded, kFrames, pass.redecodes,
                      pass.adopted);
        check(pass.decoded == kFrames && pass.redecodes == 0 && pass.adopted == 0, m);
    }
    if (g_fail == 0) {
        std::printf("PASS: MC-DPSK CFO step\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_fail);
    return 1;
}
