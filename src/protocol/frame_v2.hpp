#pragma once
// How a v2 frame becomes coded air bits: the codeword split, LDPC and turbo fixed frames, the
// OFDM control-frame whitening, the burst descriptor's known bits and the fixed-frame capacities.
// The frames' byte layouts, wire codes and their serializers and parsers are wire/v2_frame.hpp
// (and wire/callsign.hpp, wire/compact_frame.hpp), included here for every user of this header.

#include "ultra/types.hpp"
#include "fec/ldpc_rate_blocks.hpp"
#include "wire/callsign.hpp"
#include "wire/compact_frame.hpp"
#include "wire/v2_frame.hpp"
#include <string>
#include <string_view>
#include <optional>
#include <cstdint>
#include <vector>
#include <array>
#include <algorithm>
#include <cctype>

namespace ultra {
namespace protocol {

namespace v2 {

// ============================================================================
// Codeword-aware encoder/decoder helpers
// ============================================================================

// Split serialized frame into codewords (20 bytes each, last may be padded)
std::vector<Bytes> splitIntoCodewords(const Bytes& frame_data);
std::vector<Bytes> splitIntoCodewords(const Bytes& frame_data, CodeRate rate);

// Reassemble codewords into frame data (strips padding from last)
Bytes reassembleCodewords(const std::vector<Bytes>& codewords, size_t expected_size);

// Track per-codeword decode status
struct CodewordStatus {
    std::vector<bool> decoded;  // true = LDPC succeeded for this CW
    std::vector<Bytes> data;    // Decoded data for each CW (20 bytes each)
    std::vector<int> iterations;             // Final LDPC iteration count per CW
    std::vector<int> unsatisfied_checks;     // Final syndrome weight per CW
    std::vector<uint8_t> used_perturbation;  // Non-zero if perturbation retry decoded this CW
    std::vector<int> harq_attempts;          // Soft-combine attempts contributing to this CW
    bool fixed_frame = false;   // true for OFDM fixed-CW frames without CW1+ markers

    // Check if all codewords decoded successfully
    bool allSuccess() const;

    // True if ANY codeword only decoded after the perturbation retry. The
    // false-positive block treats perturbation as a false-positive marker
    // (it refuses CRC recovery when it fired); any consumer that needs "these bits
    // are certainly what was transmitted" must refuse the frame for the same reason.
    bool usedAnyPerturbation() const {
        for (uint8_t p : used_perturbation) {
            if (p != 0) return true;
        }
        return false;
    }

    // Reassemble successfully decoded codewords into frame data
    // Returns empty if critical codewords missing
    Bytes reassemble() const;
};

// ============================================================================
// LDPC Integration (codeword-aware encoding/decoding)
// ============================================================================

// LDPC parameters
constexpr size_t LDPC_CODEWORD_BITS = 648;  // n = total bits per codeword (all rates)
constexpr size_t LDPC_CODEWORD_BYTES = 81;  // n/8 = bytes per encoded codeword

// R1/4 info bits (control frames)
constexpr size_t LDPC_INFO_BITS = 162;      // k = info bits per codeword (R1/4)

// Encode a v2 frame into LDPC codewords (R1/4 - for control frames)
// Input: serialized frame bytes
// Output: vector of LDPC-encoded codewords (81 bytes each)
std::vector<Bytes> encodeFrameWithLDPC(const Bytes& frame_data);

// Encode a v2 frame into LDPC codewords with specified rate (for DATA frames)
std::vector<Bytes> encodeFrameWithLDPC(const Bytes& frame_data, CodeRate rate);

// ============================================================================
// OFDM control-frame whitening (INV-FRAME-WHITEN-001)
// ============================================================================
//
// An OFDM control frame (BURST_HEADER descriptor, ACK, MODE_CHANGE, TURNOVER, ...) is the 20-byte
// ControlFrame LDPC-encoded at R1/4 in ONE codeword with no interleaving, so its first OFDM symbols
// carry the frame's systematic bits. Unscrambled, the fixed header bytes put the same QPSK point on
// most carriers of a symbol (measured: 34 of 59 in the BURST_HEADER's first symbol); those carriers
// add in phase and the symbol peaks 15.3 dB over the burst RMS, above anything in the data that
// follows (12.3-13.3 dB over a 5-6 s burst). A peak-limited transmitter scales the whole burst to
// that one peak, so unwhitened the descriptor alone holds every OFDM data burst 2.0-2.9 dB down.
//
// The sender XORs the 20 frame bytes with this fixed sequence before LDPC encoding. LDPC decoding
// does not depend on the whitening, so the receiver decodes as before and recognizes a whitened
// frame by its whitened magic (unwhitenControlCodeword); a raw-magic codeword (MC-DPSK control
// frames, data-frame CW0, an older unwhitened sender) is left untouched. The 20 bytes are the
// definition: no generator or seed was recorded with them (d8c56c1d), and no SplitMix64 seed gives
// them as 8-byte draws. Not the turbo info-block whitening (fec/turbo_codec.cpp) nor any pad fill.
inline constexpr std::array<uint8_t, 20> kControlFrameWhitening = {
    0x6D, 0x1C, 0x6C, 0x15, 0x56, 0x31, 0x80, 0x77, 0x84, 0xFA,
    0x83, 0xF6, 0x90, 0x9B, 0x85, 0xEC, 0xE6, 0x1F, 0xCF, 0x65};
inline constexpr uint8_t kWhitenedMagic0 =
    static_cast<uint8_t>(((MAGIC_V2 >> 8) & 0xFF) ^ kControlFrameWhitening[0]);
inline constexpr uint8_t kWhitenedMagic1 =
    static_cast<uint8_t>((MAGIC_V2 & 0xFF) ^ kControlFrameWhitening[1]);
// A whitened frame must never read as a raw header, a data codeword or a PHY mask header.
static_assert(kControlFrameWhitening[0] != 0 || kControlFrameWhitening[1] != 0,
              "whitened magic must differ from the raw magic");
static_assert(kWhitenedMagic0 != DATA_CW_MARKER,
              "whitened magic must not look like a data codeword");
static_assert(!(kWhitenedMagic0 == 0x50 && kWhitenedMagic1 == 0x4D),
              "whitened magic must not look like a PHY mask header");

// Receivers accept both the whitened and the raw (unscrambled) forms.

// The 20 frame bytes XORed with the sequence (bytes beyond 20 are left as they are).
inline Bytes whitenControlFrame(Bytes frame) {
    const size_t n = std::min(frame.size(), kControlFrameWhitening.size());
    for (size_t i = 0; i < n; ++i) frame[i] ^= kControlFrameWhitening[i];
    return frame;
}

// After a successful LDPC decode: restores a whitened control frame in place and returns true;
// returns false (bytes untouched) for anything that does not start with the whitened magic.
inline bool unwhitenControlCodeword(Bytes& info_bytes) {
    if (info_bytes.size() < kControlFrameWhitening.size() ||
        info_bytes[0] != kWhitenedMagic0 || info_bytes[1] != kWhitenedMagic1) {
        return false;
    }
    for (size_t i = 0; i < kControlFrameWhitening.size(); ++i) {
        info_bytes[i] ^= kControlFrameWhitening[i];
    }
    return true;
}

// ============================================================================
// Burst descriptor known bits (INV-DESC-KNOWN-001)
// ============================================================================
//
// A BURST_HEADER descriptor is ONE R1/4 LDPC codeword (162 information bits), and most of it is
// fixed by the protocol: the magic, the type, the flags byte (VERSION_V2), the descriptor
// identity's two callsign hashes (every descriptor is sent with kBurstDescriptorIdentity), and
// the codeword's two pad bits - 82 bits. Only seq, the six geometry bytes and the CRC vary.
// A receiver whose plain decode failed decodes the codeword again with those bits pinned to
// their (whitened) values: a shortened (566, 80) code from the same air bits. Measured offline
// (QPSK, two-path Rayleigh with 0.5 ms delay, perfect channel knowledge): FER at Es/N0 5 dB
// 10.4 % -> 5.2 %, about 2 dB; on AWGN about 1.5 dB. The wire is unchanged: a codeword that does
// not match the pinned pattern simply fails the second decode.

struct KnownCodewordBit {
    uint16_t position;  // bit index in the codeword (information bits come first, MSB-first)
    uint8_t value;      // 0 or 1, after whitening
};

// The descriptor's protocol-fixed information bits in a whitened codeword (computed once).
const std::vector<KnownCodewordBit>& burstDescriptorKnownBits();

// ============================================================================
// Fixed-Codeword Frames
// ============================================================================
//
// A fixed frame spans a configured number of 648-bit air blocks ("codewords", cw); peers carry
// the count in connection state while a v2 header still advertises TOTAL_CW.
//
// OFDM DATA frames are ONE turbo codeword over the whole frame (encodeTurboFixedFrame; compact
// layout inside a session, protocol/ofdm_data_frame.hpp): cw x 648 air bits carrying
// cw x getBytesPerCodeword(rate) information bytes. Turbo is the only OFDM data-frame code.
//
// The LDPC fixed frame (encodeFixedFrame / decodeFixedFrame: N LDPC codewords, coded bits
// interleaved across them by the FrameInterleaver) carries the MC-DPSK CONNECT family (R1/4,
// kConnectFrameCodewords) and the 16-FSK handshake frame (kHandshakeMfskRate).
//
// v2-layout payload capacity (getFixedFramePayloadCapacity), default 4 CWs:
//   R1/4: 4 × 20 bytes = 80 bytes - 19 overhead = 61 bytes usable
//   R1/2: 4 × 40 bytes = 160 bytes - 19 overhead = 141 bytes usable
//   R2/3: 4 × 54 bytes = 216 bytes - 19 overhead = 197 bytes usable
//   R3/4: 4 × 60 bytes = 240 bytes - 19 overhead = 221 bytes usable
// A session's compact OFDM frame carries 11 bytes more (ofdmSessionPayloadCapacity).
//
// ============================================================================

// Fixed frame constants (the codeword-count limits are wire/v2_frame.hpp's)
inline constexpr int kDefaultFixedFrameCodewords = 4;
// The same handshake frame as M-FSK (low SNR): 16 tones over the profile's band,
// constant envelope, noncoherent; ONE R1/2 codeword (40 bytes >= 34). 648 coded bits / 4 bits per
// symbol = 162 symbols, exactly the 2 x 648 / 8 symbols of the DBPSK frame on the 8-carrier profile:
// the same airtime and the same span after the chirp, so every handshake timer holds and a receiver
// demodulates the one span both ways (the CRC decides). On a peak-limited transmitter the payload
// carries the full PEP (the DBPSK frame averages ~6 dB below its peak after the h = 6 clip) and the
// noncoherent detector needs ~4 dB less Eb/N0 than the differential one at R1/4: tools/lowsnr_floor
// (production encoder/decoder, AWGN, 0.5 peak, 7.3 Hz) 16-FSK R1/2 decodes 10/10 at the gate's
// -10 dB where DBPSK R1/4 decodes 0/10 (3/10 at -8).
inline constexpr int kHandshakeMfskTones = 16;
inline constexpr CodeRate kHandshakeMfskRate = CodeRate::R1_2;
inline constexpr int kHandshakeMfskCodewords = 1;
static_assert(DataFrame::HEADER_SIZE + ConnectFrame::PAYLOAD_SIZE + DataFrame::CRC_SIZE <=
                  static_cast<size_t>(kHandshakeMfskCodewords) * 40,
              "a ConnectFrame must fit its M-FSK R1/2 frame");

/**
 * Get payload capacity for fixed frame at given code rate and CW count.
 *
 * @param rate Code rate (determines info bytes per codeword)
 * @param cw_count Codewords per frame, clamped to supported fixed-frame range
 * @return Maximum payload bytes that fit in a fixed frame
 */
inline size_t getFixedFramePayloadCapacity(CodeRate rate, int cw_count) {
    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const size_t total_info_bytes = static_cast<size_t>(cw_count) * getBytesPerCodeword(rate);
    return total_info_bytes > static_cast<size_t>(FIXED_FRAME_OVERHEAD)
        ? total_info_bytes - FIXED_FRAME_OVERHEAD
        : 0;
}

/**
 * Backward-compatible default fixed-frame capacity (4 CWs).
 */
inline size_t getFixedFramePayloadCapacity(CodeRate rate) {
    return getFixedFramePayloadCapacity(rate, kDefaultFixedFrameCodewords);
}

/**
 * Encode an LDPC fixed frame: pad to cw codewords' worth of information bytes (deterministic
 * PRBS), LDPC-encode each codeword, interleave the coded bits across the cw codewords
 * (FrameInterleaver; none for cw == 1). Returns cw x 648 coded bits. Used by the MC-DPSK CONNECT
 * family and the 16-FSK handshake frame; OFDM DATA frames are turbo (encodeTurboFixedFrame).
 */
Bytes encodeFixedFrame(const Bytes& frame_data, CodeRate rate, int cw_count);

/**
 * Decode an LDPC fixed frame (the inverse of encodeFixedFrame): frame-deinterleave, LDPC-decode
 * each codeword with the full retry schedule, then validate the reassembled frame's header and
 * CRC (a syndrome-valid but CRC-invalid frame is re-decoded under other min-sum factors, else
 * failed). Returns the per-codeword status of all cw codewords.
 */
CodewordStatus decodeFixedFrame(const std::vector<float>& interleaved_soft, CodeRate rate,
                                int cw_count);

/** Pads frame_data to total_info_bytes with the deterministic fixed-frame PRBS. */
Bytes padFixedFrameInfo(const Bytes& frame_data, size_t total_info_bytes);

/** Information bytes of an OFDM fixed frame: cw x the rate's information bytes per air block. */
size_t ofdmFixedFrameInfoBytes(CodeRate rate, int cw_count);

/**
 * OFDM DATA frame layouts (INV-OFDM-FRAME-001). Inside a session the sender uses the compact
 * layout (protocol/ofdm_data_frame.hpp; its 8-byte header, ofdm_frame::layout in
 * wire/compact_frame.hpp, carries the frame's physical position, the CRC seeded from the callsign
 * hashes); a burst pad frame keeps the v2 layout, and a session DATA frame that does not fit the
 * compact one is refused (StreamingEncoder::encodeFrameBytes), never sent in the v2 layout or
 * truncated. Outside a session (no addresses: ultra ptx) DATA keeps the v2 layout. Receivers
 * accept both.
 */
inline constexpr size_t kOfdmCompactHeaderBytes = ofdm_frame::kHeaderBytes;

/**
 * Payload bytes one OFDM DATA frame of a session carries at (rate, cw): what the chunker cuts
 * and the ARQ accepts - the compact layout's, cw x getBytesPerCodeword(rate) - 8.
 */
size_t ofdmSessionPayloadCapacity(CodeRate rate, int cw_count);

/**
 * Turbo encode of an OFDM data frame: ONE turbo codeword (fec/turbo_codec.hpp) over the whole
 * frame, cw x 648 coded bits in air order. The only OFDM DATA-frame code; control frames,
 * BURST_HEADER, ACK and the MC-DPSK fixed CONNECT are LDPC.
 */
Bytes encodeTurboFixedFrame(const Bytes& frame_data, CodeRate rate, int cw_count);

/**
 * Turbo decode of an OFDM data frame. CodewordStatus contract (vectors have length
 * cw so every per-air-block consumer keeps its indexing): success => decoded all true,
 * data[0] = the full de-whitened info bytes, data[1..] empty; failure => all false.
 * iterations[] carries the turbo iteration count, unsatisfied_checks[] = 0 on
 * success / 1 on failure.
 */
CodewordStatus decodeTurboFixedFrame(const std::vector<float>& air_soft, CodeRate rate,
                                     int cw_count, Bytes* hard_info_bytes = nullptr);

/** The status of a turbo data frame before its decode (vectors sized cw, every entry failed). */
CodewordStatus turboFrameStatusShell(int cw_count);

/**
 * Create a fixed-size data frame.
 *
 * If payload is smaller than capacity, it's zero-padded.
 * If payload is larger, it's truncated (caller should chunk).
 *
 * @param src Source callsign
 * @param dst Destination callsign
 * @param seq Sequence number
 * @param payload Payload bytes
 * @param rate Code rate (determines capacity)
 * @param cw_count Codewords per fixed frame (default 4)
 * @return DataFrame with total_cw set to the fixed-frame CW count
 */
DataFrame makeFixedDataFrame(const std::string& src, const std::string& dst,
                              uint16_t seq, const Bytes& payload, CodeRate rate,
                              int cw_count = kDefaultFixedFrameCodewords,
                              // payload limit; 0 = the v2 layout's capacity (the ARQ passes
                              // ofdmSessionPayloadCapacity: a compact frame carries more)
                              size_t payload_capacity = 0);

} // namespace v2

} // namespace protocol
} // namespace ultra
