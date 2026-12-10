// test_airtime.cpp - the airtime model (include/ultra/airtime.hpp, INV-AIRTIME-001) against what
// ModemEngine actually emits, sample for sample.
//
// Every shape is rendered through the production engine (the TX golden harness's session setup):
//   - wideband OFDM, every coherent ladder rung: a session's first three bursts (the joined session's
//     first descriptor forced full, so bursts 1 and 2 carry the descriptor's chirp and burst 3 none),
//     a data turn's first burst (forceNextFrameFullPreamble: the descriptor's chirp), a resend
//     (full anchors forced), the burst after it, a lone frame, a control frame with and without its
//     anchor (a light turn token: wideband only, a 500 Hz control frame keeps its chirp);
//   - 500 Hz OFDM, every narrowband ladder rung: the same, plus a steady group without its descriptor;
//   - MC-DPSK, every data rung: bursts of 1, 2 and 3 frames, a session control frame (on the
//     session's constellation);
//   - the wideband and 500 Hz CONNECT; the tone ACK at every staircase step.
// Each is compared with emittedSamples({lead, tail}, model); a mismatch prints both.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/airtime.hpp"
#include "ultra/logging.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
namespace cp = ultra::protocol::connection_policy;
namespace tba = ultra::waveform::tone_burst_ack;
namespace at = ultra::airtime;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";

int failures = 0;
int checks = 0;

void expectSamples(const std::string& name, size_t actual, uint64_t model_waveform, int lead_ms = -1) {
    ++checks;
    at::Keying k;
    k.lead_ms = static_cast<uint32_t>(lead_ms >= 0 ? lead_ms : cp::configuredTxLeadInMs());
    k.tail_ms = static_cast<uint32_t>(cp::configuredTxTailMs());
    const uint64_t expected = at::emittedSamples(k, model_waveform);
    const bool ok = actual == expected;
    if (!ok) ++failures;
    std::printf("%s: %-44s emitted %8zu model %8llu%s\n", ok ? "PASS" : "FAIL", name.c_str(), actual,
                static_cast<unsigned long long>(expected),
                ok ? "" : (" (diff " + std::to_string(static_cast<long long>(actual) -
                                                       static_cast<long long>(expected)) + ")")
                              .c_str());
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

std::unique_ptr<ModemEngine> freshEngine() {
    auto m = std::make_unique<ModemEngine>();
    m->setLogPrefix("AIRTIME");
    m->setLocalCallsign(kLocal);
    return m;
}

void joinMcDpsk(ModemEngine& m, const cp::LadderRung& rung) {
    m.setMCDPSKProfile(rung.num_carriers, rung.samples_per_symbol,
                       MultiCarrierDPSKConfig::bitsPerSymbolFor(rung.modulation));
    m.joinConnectedSession(protocol::WaveformMode::MC_DPSK, rung.modulation, rung.code_rate);
    m.setDataMode(rung.modulation, rung.code_rate);
    m.setFixedFrameCodewords(rung.cw_count);
    m.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
}

void joinOfdm(ModemEngine& m, protocol::WaveformMode mode, Modulation mod, CodeRate rate) {
    if (mode == protocol::WaveformMode::OFDM_NARROW) m.setNarrowbandControl(true);
    m.joinConnectedSession(mode, mod, rate);
    m.setCarrierLdpcInterleaver(true);
    m.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
}

std::vector<Bytes> mcDpskFrames(const cp::LadderRung& rung, int count, uint16_t seq0) {
    const size_t cap = protocol::mcdpsk_frame::payloadCapacity(rung.cw_count, rung.code_rate);
    std::vector<Bytes> frames;
    for (int i = 0; i < count; ++i) {
        frames.push_back(v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(seq0 + i),
                                                 payloadBytes(cap, seq0 + i))
                             .serialize());
    }
    return frames;
}

std::vector<Bytes> ofdmFrames(ModemEngine& m, CodeRate rate, int count, uint16_t seq0) {
    const int cw = m.getFixedFrameCodewords();
    const size_t cap = v2::getFixedFramePayloadCapacity(rate, cw);
    std::vector<Bytes> frames;
    for (int i = 0; i < count; ++i) {
        frames.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(seq0 + i),
                                                payloadBytes(cap, 100u + seq0 + i), rate, cw)
                             .serialize());
    }
    return frames;
}

at::BurstShape ofdmBurst(at::Waveform w, Modulation mod, CodeRate rate, int cw, size_t frames, bool chirp,
                         bool descriptor, bool full_group_start) {
    at::BurstShape b;
    b.frame.waveform = w;
    b.frame.modulation = mod;
    b.frame.rate = rate;
    b.frame.codewords = cw;
    b.frames = frames;
    b.chirp = chirp;
    b.descriptor = descriptor;
    b.full_group_start = full_group_start;
    return b;
}

// A session's bursts on one engine, as a sender runs them.
void checkOfdmSession(protocol::WaveformMode mode, Modulation mod, CodeRate rate) {
    const bool narrow = mode == protocol::WaveformMode::OFDM_NARROW;
    const at::Waveform w = narrow ? at::Waveform::OfdmNarrow : at::Waveform::OfdmWide;
    const std::string tag = std::string(narrow ? "500Hz " : "wide ") + modulationToString(mod) + " " +
                            codeRateToString(rate);
    auto m = freshEngine();
    joinOfdm(*m, mode, mod, rate);
    const int cw = m->getFixedFrameCodewords();
    const int n = narrow ? static_cast<int>(cp::narrowOFDMBurstFrames(cw)) : 3;
    uint16_t seq = 1;
    auto burst = [&](BurstAnchorOptions opt = {}) {
        auto frames = ofdmFrames(*m, rate, n, seq);
        seq = static_cast<uint16_t>(seq + n);
        return m->transmitBurst(frames, seq, opt).size();
    };
    // The joined session's first descriptor is not warm, so burst 2's is not warm-after-warm either.
    expectSamples(tag + " burst 1 (entry)", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, false)));
    expectSamples(tag + " burst 2", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, false)));
    expectSamples(tag + " burst 3 (warm)", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, false, true, false)));
    if (narrow) {
        BurstAnchorOptions steady;
        steady.steady_delivery = true;
        expectSamples(tag + " burst 4 (steady)", burst(steady),
                      at::burstSamples(ofdmBurst(w, mod, rate, cw, n, false, false, false)));
    }
    // A data turn's first burst (StationCore: setDataTurnAcquiredCallback -> forceNextFrameFullPreamble):
    // the descriptor is the next frame and takes the full anchor; the group start stays light.
    m->forceNextFrameFullPreamble();
    expectSamples(tag + " turn's first burst", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, false)));
    expectSamples(tag + " after it", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, false)));
    BurstAnchorOptions resend;
    resend.force_full_group_start = true;
    resend.force_full_descriptor = true;
    expectSamples(tag + " resend", burst(resend), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, true)));
    expectSamples(tag + " after resend", burst(), at::burstSamples(ofdmBurst(w, mod, rate, cw, n, true, true, false)));

    at::FrameShape lone;
    lone.waveform = w;
    lone.modulation = mod;
    lone.rate = rate;
    lone.codewords = cw;
    expectSamples(tag + " lone frame", m->transmitBurst(ofdmFrames(*m, rate, 1, seq), seq).size(),
                  at::loneFrameSamples(lone));
    expectSamples(tag + " control frame", m->transmit(v2::ControlFrame::makeDisconnect(kLocal, kPeer).serialize()).size(),
                  at::anchorSamples(w) + at::controlFrameSamples(w));
    m->transmitNextLight();
    expectSamples(tag + " turn token, light request",
                  m->transmit(v2::ControlFrame::makeTurnover(kLocal, kPeer).serialize()).size(),
                  (narrow ? at::anchorSamples(w) : 0) + at::controlFrameSamples(w));
}

void checkMcDpskRung(protocol::LadderRungId id) {
    const cp::LadderRung rung = cp::ladderRungForId(id);
    const std::string tag = std::string("MC-DPSK ") + rung.name + " " + modulationToString(rung.modulation);
    at::FrameShape f;
    f.waveform = at::Waveform::McDpsk;
    f.modulation = rung.modulation;
    f.rate = rung.code_rate;
    f.codewords = rung.cw_count;
    f.mc_dpsk_carriers = rung.num_carriers;
    f.mc_dpsk_samples_per_symbol = rung.samples_per_symbol;
    for (int n = 1; n <= 3; ++n) {
        auto m = freshEngine();
        joinMcDpsk(*m, rung);
        at::BurstShape b;
        b.frame = f;
        b.frames = static_cast<size_t>(n);
        expectSamples(tag + " burst x" + std::to_string(n),
                      m->transmitBurst(mcDpskFrames(rung, n, 4), 5).size(), at::burstSamples(b));
    }
    auto m = freshEngine();
    joinMcDpsk(*m, rung);
    expectSamples(tag + " control frame", m->transmit(v2::ControlFrame::makeDisconnect(kLocal, kPeer).serialize()).size(),
                  at::anchorSamples(at::Waveform::McDpsk) +
                      at::controlFrameSamples(at::Waveform::McDpsk, 1, rung.modulation));
}

tba::ToneBurstAckPayload ackPayload() {
    tba::ToneBurstAckPayload p;
    p.group_seq = 17;
    p.frame_mask = 0xB5F3;
    p.rate_hint = 5;
    p.rung_cmd = 1;
    return p;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);

    for (const auto& row : protocol::kWideCoherentLadder) {
        checkOfdmSession(protocol::WaveformMode::OFDM_CHIRP, row.mod, row.rate);
    }
    for (const auto& row : protocol::kNarrowCoherentLadder) {
        checkOfdmSession(protocol::WaveformMode::OFDM_NARROW, row.mod, row.rate);
    }
    for (auto id : {protocol::LadderRungId::ROBUST_LOW, protocol::LadderRungId::ROBUST_MID,
                    protocol::LadderRungId::ROBUST, protocol::LadderRungId::STANDARD}) {
        checkMcDpskRung(id);
    }

    // The first CONNECT of a call: two LDPC codewords on the control profile, with the preamble.
    {
        auto m = freshEngine();
        expectSamples("wide CONNECT", m->transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()).size(),
                      at::anchorSamples(at::Waveform::McDpsk) + at::controlFrameSamples(at::Waveform::McDpsk, 2));
    }
    {
        auto m = freshEngine();
        m->setNarrowbandControl(true);
        expectSamples("500 Hz CONNECT", m->transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()).size(),
                      at::anchorSamples(at::Waveform::McDpskNarrow) + at::controlFrameSamples(at::Waveform::McDpskNarrow, 2));
    }

    // The tone ACK at every staircase step (its own lead-in; the default is the modem's).
    for (uint32_t ms : tba::kStaircaseSymbolMs) {
        auto m = freshEngine();
        joinOfdm(*m, protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        expectSamples("tone ACK " + std::to_string(ms) + " ms", m->transmitToneBurstAck(ackPayload(), ms).size(),
                      at::toneAckSamples(ms));
    }
    ++checks;
    if (at::longestToneAckSamples() != at::toneAckSamples(tba::kStaircaseSymbolMs.back())) ++failures;

    std::printf("%s: %d/%d checks\n", failures == 0 ? "PASS" : "FAIL", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}
