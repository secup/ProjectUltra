#pragma once
// M-FSK handshake frames: the CONNECT / CONNECT_ACK / CONNECT_NAK frame sent as
// kHandshakeMfskTones-FSK, one kHandshakeMfskRate codeword (protocol/frame_v2.hpp). Shared by the
// encoder (what to send) and the decoder (what to try on a failed DBPSK CONNECT).
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

namespace ultra {
namespace gui {
namespace handshake_mfsk {

// The M-FSK demodulation reports its reading DBPSK-equivalent (kMfskOverDbpskReadingDb,
// psk/multi_carrier_dpsk.hpp), so the connect pick's thresholds hold for an M-FSK CONNECT.

inline MultiCarrierDPSKConfig configFor(const MultiCarrierDPSKConfig& profile) {
    MultiCarrierDPSKConfig cfg = profile;
    cfg.mfsk_tones = protocol::v2::kHandshakeMfskTones;
    return cfg;
}

// The M-FSK frame replaces the DBPSK one only where it is the same span after the chirp (so the
// handshake's timers and the receiver's frame window hold) and its tones are orthogonal with margin
// (spacing >= 2 symbol rates; a residual CFO of a few Hz then costs nothing). The 8-carrier wideband
// profile: 162 = 162 symbols, 133 Hz >= 94 Hz. The 4-carrier narrowband profile (420 Hz) fails the
// spacing and keeps DBPSK.
inline bool fits(const MultiCarrierDPSKConfig& profile) {
    const MultiCarrierDPSKConfig mfsk = configFor(profile);
    constexpr int kBits = protocol::v2::LDPC_CODEWORD_BITS;
    const int dbpsk_carriers = std::max(1, profile.num_carriers);  // DBPSK: 1 bit per carrier
    const int dbpsk_symbols =
        (protocol::v2::kConnectFrameCodewords * kBits + dbpsk_carriers - 1) / dbpsk_carriers;
    const int bps = mfsk.bitsPerSymbolTime();
    const int mfsk_symbols = (protocol::v2::kHandshakeMfskCodewords * kBits + bps - 1) / bps;
    const float spacing = (mfsk.freq_high - mfsk.freq_low) /
                          static_cast<float>(std::max(1, mfsk.mfsk_tones - 1));
    return dbpsk_symbols == mfsk_symbols && spacing >= 2.0f * mfsk.getSymbolRate();
}

// The handshake frame's bytes as the M-FSK frame carries them: the header's codeword count says
// kHandshakeMfskCodewords, both CRCs recomputed. The encoder sends exactly these.
inline Bytes wireBytes(const Bytes& frame_data) {
    Bytes tx = frame_data;
    if (tx.size() >= protocol::v2::DataFrame::HEADER_SIZE + 2 &&
        tx[12] != protocol::v2::kHandshakeMfskCodewords) {
        tx[12] = static_cast<uint8_t>(protocol::v2::kHandshakeMfskCodewords);
        const uint16_t hcrc = protocol::v2::ControlFrame::calculateCRC(tx.data(), 15);
        tx[15] = (hcrc >> 8) & 0xFF;
        tx[16] = hcrc & 0xFF;
        const size_t fcrc_offset = tx.size() - 2;
        const uint16_t fcrc = protocol::v2::ControlFrame::calculateCRC(tx.data(), fcrc_offset);
        tx[fcrc_offset] = (fcrc >> 8) & 0xFF;
        tx[fcrc_offset + 1] = fcrc & 0xFF;
    }
    return tx;
}

// FAST HANDSHAKE FRAME (2026-12-04, ULTRA_FAST_HANDSHAKE): the same one-codeword R1/2 handshake frame
// (wireBytes + encodeFixedFrame(kHandshakeMfskRate, kHandshakeMfskCodewords)) on the DBPSK control carriers
// instead of 16-FSK tones: half the symbols of the 2-codeword R1/4 DBPSK frame (wideband 81 vs 162, 500 Hz
// 162 vs 324). An initiator sends its FIRST CONNECT fast only when the PONG it heard read a large in-band
// margin; the answer mirrors the CONNECT. A receiver that fails the R1/4 first-codeword peek tries this
// frame on the same soft bits (both CRCs gate it) - always, whatever this knob says: the knob gates SENDING
// only, so every receiver of this version reads a peer's fast frame. 0 = off, 1 = auto (PONG margin,
// the default), 2 = always (tests).
inline int fastHandshakeMode() {
    static const int mode = [] {
        const char* e = std::getenv("ULTRA_FAST_HANDSHAKE");
        if (e == nullptr || e[0] == '\0') return 1;  // auto by default since 2026-12-04
        return std::clamp(std::atoi(e), 0, 2);
    }();
    return mode;
}

inline int bitsPerTone() {
    int bps = 0;
    for (int t = protocol::v2::kHandshakeMfskTones; t > 1; t >>= 1) ++bps;
    return bps;
}

// The tone of every symbol of a handshake frame's M-FSK codeword, as the encoder sends it.
inline std::vector<int> codewordTones(const Bytes& frame_bytes) {
    namespace v2 = protocol::v2;
    const Bytes coded = v2::encodeFixedFrame(wireBytes(frame_bytes), v2::kHandshakeMfskRate,
                                             v2::kHandshakeMfskCodewords);
    const int bps = bitsPerTone();
    std::vector<int> tones;
    int acc = 0, nbits = 0;
    for (uint8_t byte : coded) {
        for (int b = 7; b >= 0; --b) {
            acc = (acc << 1) | ((byte >> b) & 1);
            if (++nbits == bps) {
                tones.push_back(acc);
                acc = 0;
                nbits = 0;
            }
        }
    }
    return tones;
}

// The symbols that carry the codeword's information bits. The LDPC code is systematic (the learned
// signature's fixed symbols all fall here), so symbols from infoSymbols() on carry parity only.
inline size_t infoSymbols() {
    const double info_bits = static_cast<double>(protocol::v2::LDPC_CODEWORD_BITS) *
                             static_cast<double>(getCodeRateValue(protocol::v2::kHandshakeMfskRate));
    return static_cast<size_t>(info_bits) / static_cast<size_t>(bitsPerTone());
}

// How far a demodulated frame's tone decisions agree with a known codeword's beyond the 1/M chance
// rate, in standard deviations, over the PARITY symbols only. Two different handshake frames between
// the same stations share most of their information symbols (magic, hashes, callsigns: 49-78 of 162
// tones agree between a CONNECT, its call-back CONNECT and its CONNECT_ACK) but any content change
// scrambles the parity (2-7 of 81 agree, chance 5). A real copy of the same frame at -15 dB agrees on
// ~30 of 81 parity tones.
inline double parityAgreementZ(const std::vector<int>& codeword_tones,
                               const MultiCarrierDPSKDemodulator::MfskObservation& o) {
    const size_t start = infoSymbols();
    if (o.tones < 2 || o.symbols != codeword_tones.size() || o.symbols <= start ||
        o.E.size() != o.symbols * static_cast<size_t>(o.tones)) {
        return 0.0;
    }
    const size_t m_sz = static_cast<size_t>(o.tones);
    size_t agree = 0;
    for (size_t s = start; s < o.symbols; ++s) {
        const auto b = o.E.begin() + static_cast<std::ptrdiff_t>(s * m_sz);
        const auto best =
            static_cast<int>(std::max_element(b, b + static_cast<std::ptrdiff_t>(m_sz)) - b);
        if (best == codeword_tones[s]) ++agree;
    }
    const double n = static_cast<double>(o.symbols - start);
    const double p = 1.0 / static_cast<double>(m_sz);
    return (static_cast<double>(agree) - n * p) / std::sqrt(n * p * (1.0 - p));
}

// kSameFrameZ: a failed copy IS an already-decoded frame (its retry): ~3e-7 for a different frame.
// kCopyCarriesFrameZ: a combined decode is accepted only if the NEW copy carries the decoded frame
// (held copies of an older frame must not decode as that frame when a different one arrives).
inline constexpr double kSameFrameZ = 5.0;
inline constexpr double kCopyCarriesFrameZ = 3.0;

// The tones every M-FSK handshake frame sends whatever its content (INV-HANDSHAKE-COMBINE-001).
// Learned, not hand-listed: K frames with every variable field drawn at random (type CONNECT /
// CONNECT_ACK / CONNECT_NAK, both callsigns and so both hashes, every payload byte) are encoded
// exactly as the encoder does, and the symbols whose tone never moved are the signature (the magic,
// seq 0, the codeword count, the payload length, the fixed-seed pad: systematic LDPC information
// bits). tones[s] = that tone, or -1. A frame layout change re-learns itself.
struct Signature {
    std::vector<int> tones;
    size_t known = 0;
};

inline const Signature& signature() {
    static const Signature sig = [] {
        namespace v2 = protocol::v2;
        constexpr int kFrames = 32;
        uint32_t state = 0x9E3779B9u;  // fixed seed: the signature is deterministic
        auto next = [&state]() {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            return state;
        };
        auto callsign = [&]() {
            static const char kChars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
            std::string c;
            const int len = 3 + static_cast<int>(next() % 7);
            for (int i = 0; i < len; ++i) c.push_back(kChars[next() % 36]);
            return c;
        };
        Signature out;
        std::vector<int> first;
        std::vector<bool> fixed;
        for (int f = 0; f < kFrames; ++f) {
            v2::ConnectFrame frame;
            const std::string src = callsign();
            const std::string dst = callsign();
            switch (f % 3) {
                case 0:
                    frame = v2::ConnectFrame::makeConnect(src, dst, static_cast<uint8_t>(next()),
                                                          static_cast<uint8_t>(next()));
                    break;
                case 1:
                    frame = v2::ConnectFrame::makeConnectAck(
                        src, dst, static_cast<uint8_t>(next()), Modulation::QPSK, CodeRate::R1_2,
                        static_cast<float>(next() % 40) - 10.0f, (next() % 100) / 100.0f,
                        static_cast<uint8_t>(1 + next() % 8));
                    break;
                default:
                    frame = v2::ConnectFrame::makeConnectNak(src, dst);
                    break;
            }
            frame.mode_capabilities = static_cast<uint8_t>(next());
            frame.negotiated_mode = static_cast<uint8_t>(next());
            frame.initial_modulation = static_cast<uint8_t>(next());
            frame.initial_code_rate = static_cast<uint8_t>(next());
            frame.measured_snr = static_cast<uint8_t>(next());
            frame.data_frame_cw_count = static_cast<uint8_t>(next());
            frame.tx_release_10ms = static_cast<uint8_t>(next());
            const std::vector<int> tones = codewordTones(frame.serialize());
            if (f == 0) {
                first = tones;
                fixed.assign(tones.size(), true);
            } else {
                for (size_t s = 0; s < tones.size() && s < first.size(); ++s) {
                    if (tones[s] != first[s]) fixed[s] = false;
                }
            }
        }
        out.tones.assign(first.size(), -1);
        for (size_t s = 0; s < first.size(); ++s) {
            if (fixed[s]) {
                out.tones[s] = first[s];
                ++out.known;
            }
        }
        return out;
    }();
    return sig;
}

// How strongly a demodulated M-FSK frame carries the handshake signature: the summed energy at the
// signature's tones over the frame's mean tone energy (the noise level, slightly inflated by any
// signal - conservative), standardized. Under noise each term is exponential with mean 1, so the
// sum over the K signature symbols has mean K and spread sqrt(K): z ~ 0 +- 1. A real handshake frame
// adds K a^2/s2 (about +12 at -14 dB, where its per-symbol Es/N0 is ~+4 dB).
// Thresholds on signatureZ, from its measured distributions (test MfskJointCombining: 2000 noise
// spans read 0.01 +- 0.98, max 4.8; real frames 15.8 at -12 dB, 10.8 at -14, 7.2 at -16, 4.7 at -18):
//   kSignatureStoreZ:   a failed frame is kept for combining. A noise span let in costs one slot
//                       (~0.1 %); a real copy kept is worth up to +10 log10(K) dB (99 % at -16 dB).
//   kSignatureFrameZ:   a failed frame is a handshake frame, never a PING (no PONG for it). A noise
//                       span called a frame would leave a real re-PING unanswered, so ~1e-6; a real
//                       frame missed only costs the PONG the receiver sent before.
inline constexpr double kSignatureStoreZ = 3.0;
inline constexpr double kSignatureFrameZ = 6.0;

inline double signatureZ(const MultiCarrierDPSKDemodulator::MfskObservation& o) {
    const Signature& sig = signature();
    if (sig.known == 0 || o.symbols != sig.tones.size() || o.E.empty() || o.tones < 2) return 0.0;
    const size_t m_sz = static_cast<size_t>(o.tones);
    double mean = 0.0;
    for (double e : o.E) mean += e;
    mean /= static_cast<double>(o.E.size());
    if (!(mean > 0.0)) return 0.0;
    double sum = 0.0;
    for (size_t s = 0; s < o.symbols; ++s) {
        const int t = sig.tones[s];
        if (t >= 0 && static_cast<size_t>(t) < m_sz) sum += o.E[s * m_sz + static_cast<size_t>(t)] / mean;
    }
    const double k = static_cast<double>(sig.known);
    return (sum - k) / std::sqrt(k);
}

}  // namespace handshake_mfsk
}  // namespace gui
}  // namespace ultra
