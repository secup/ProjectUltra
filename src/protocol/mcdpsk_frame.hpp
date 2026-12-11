#pragma once
// Compact MC-DPSK DATA frame (INV-MCDPSK-FRAME-001): ONE turbo codeword per frame, a 4-byte header.
//
// Why. A v2 MC-DPSK DATA frame is a chain of 648-bit LDPC codewords: a 17-byte header in the
// first, a 2-byte marker on every other, a 2-byte frame CRC. A 3-codeword DBPSK frame (61 info
// bytes) carries 37 bytes of data (40 % overhead), and the receiver learns a frame's length only
// from its first codeword, so a failed frame also loses every frame after it in the burst.
//
// Format. The frame occupies `codewords` x 648 air bits (the session's frame size, fixed for the
// session, so the receiver knows every frame's length before decoding it). One turbo codeword
// (fec::turbo, the code wideband OFDM data frames already use) carries:
//   byte 0      the v2 flags byte, verbatim (MORE_FRAG, FINAL, PHYSICAL_BURST_END, COMPRESSED,
//               move-epoch bits: the protocol's semantics are unchanged)
//   bytes 1-2   seq (big-endian)
//   byte 3      payload length
//   bytes 4..   payload, zero-padded to the codeword's information size
// and the codec's CRC-32C, seeded from the direction's callsign hashes: a frame from another
// session fails the check (2^-32), so addressing costs no byte. The type is implicit (DATA).
// 3 codewords at R1/4: 56 information bytes, 52 of them payload (a v2 frame carries 37).
//
// The receiver rebuilds the v2 DATA frame (with the session's hashes), so the protocol layer
// above the modem sees exactly what it saw before.
#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace ultra {
namespace protocol {
namespace mcdpsk_frame {

constexpr int kCodewordAirBits = 648;
constexpr size_t kHeaderBytes = 4;

inline int airBitsFor(int codewords) { return kCodewordAirBits * codewords; }

// The air bits of a frame of `codewords` at the session rung `mod`. Every rung carries the same
// information block (infoBytesFor(codewords, session rate)), so a frame cut for one rung resends at
// any other unchanged. MFSK16_FAST sends it in half the air bits (code rate ~1/2), rounded up to the
// turbo codec's 8-bit granularity: 3 codewords -> 976 air bits, 244 16-FSK symbols, against
// MFSK16's 1944 (486). The PHY is MFSK16's; only the frame's length differs.
inline int airBitsFor(int codewords, Modulation mod) {
    if (mod == Modulation::MFSK16_FAST) {
        const int half = (kCodewordAirBits * codewords + 1) / 2;
        return (half + 7) / 8 * 8;
    }
    return airBitsFor(codewords);
}

// Information bytes in the turbo codeword: floor(air_bits x rate / 8) minus the codec's 4-byte
// CRC. 0 when the frame is too small to carry a header.
size_t infoBytesFor(int codewords, CodeRate rate);

// Payload bytes a frame carries (capped at 255, the length byte).
size_t payloadCapacity(int codewords, CodeRate rate);

// Whether the rung `mod` can carry the session's information block (infoBytesFor(codewords, rate))
// in its air bits. Every full-length rung can; 16-FSK-F halves the air bits, so it exists only
// below a session rate of ~1/2 (R1/4 and R1/3; at R1/2 and above its code rate would reach 1).
// encode() refuses, and decode() fails, a rung that cannot - never a throw from the turbo codec.
bool carries(int codewords, CodeRate rate, Modulation mod);

// CRC seed for the direction src -> dst (24-bit callsign hashes); never 0.
uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash);

// The v2 DATA frame a receiver rebuilds from this frame's compact air form (decode()'s output, built
// by rebuildFrame from encode()'s information block): flags, seq and payload as sent, with the
// frame's addresses and the session's codeword count. A sender's frame can differ from it in
// total_cw; the TX ledger hashes this form, so a sent frame and its decode match by value
// (tools/replay_score.py). nullopt when encode() would refuse the frame.
std::optional<Bytes> wireFrame(ByteSpan v2_data_frame, int codewords, CodeRate rate, Modulation mod);

// Encode a serialized v2 DATA frame into the frame's air bits, packed MSB-first
// (airBitsFor(codewords) / 8 bytes). nullopt when the bytes are not a valid v2 DATA frame or
// the payload does not fit.
std::optional<Bytes> encode(ByteSpan v2_data_frame, int codewords, CodeRate rate);
// The same at the session rung `mod`: air bits airBitsFor(codewords, mod).
std::optional<Bytes> encode(ByteSpan v2_data_frame, int codewords, CodeRate rate, Modulation mod);

struct DecodeResult {
    bool ok = false;
    Bytes v2_frame;                    // the rebuilt, serialized v2 DATA frame when ok
    int iterations = 0;
    float extrinsic_agreement = 0.5f;  // ~0.5 on noise, near 1 on a real (even failed) codeword
};

// Decode one frame from its air LLRs (positive = bit 0, air order; at least
// airBitsFor(codewords) values). src_hash/dst_hash: the direction the frame travelled.
DecodeResult decode(std::span<const float> air_llrs, int codewords, CodeRate rate,
                    uint32_t src_hash, uint32_t dst_hash);
DecodeResult decode(std::span<const float> air_llrs, int codewords, CodeRate rate, Modulation mod,
                    uint32_t src_hash, uint32_t dst_hash);

// ─── Monitor only (joining an MC-DPSK session mid-QSO; INV-MONITOR-SEED-001, BUG-MONITOR-MCDPSK-NO-JOIN) ───
// A listener that holds no session addresses decodes against the direction seeds it knows and, where
// none verifies, solves the frame's own seed (fec::turbo DecodeOptions::solve_crc_seed). A station
// never calls these.

// The v2 DATA frame a compact frame's information bytes carry, addressed src -> dst (decode()'s
// rebuild). nullopt when the bytes are not a frame of `codewords` at `rate`.
std::optional<Bytes> rebuildFrame(const Bytes& info, int codewords, CodeRate rate, uint32_t src_hash,
                                  uint32_t dst_hash);

// The candidate test a solved seed must pass, all a compact frame carries without its CRC (it has no
// header CRC): the v2 flags byte's VERSION_V2 bit, a length that fits, and every byte after the
// payload zero (the encoder's pad). Measured 2026-12-10 (tools/mcdpsk_seed_junk): it rejected every
// converged wrong codeword (112 of 112, 0 of ~23,000 junk decodes passed).
bool candidateFrameShape(const Bytes& info, int codewords, CodeRate rate);

struct SeedHypothesis {
    uint32_t seed = 0;      // sessionCrcSeed(src, dst) (MC-DPSK)
    uint32_t src_hash = 0;  // the hashes a verified frame is rebuilt with (placeholders allowed)
    uint32_t dst_hash = 0;
};

struct SeedSearchResult {
    DecodeResult decoded;       // ok: verified with hypotheses[matched]
    int matched = -1;
    bool candidate = false;     // converged, no hypothesis verified, candidateFrameShape holds
    uint32_t candidate_seed = 0;
    Bytes candidate_info;       // de-whitened information bytes (header, payload, pad)
};

// One turbo decode testing every hypothesis; with `solve`, a converged codeword that none verifies
// and that passes candidateFrameShape is returned as a candidate (never as a decode).
SeedSearchResult decodeSeedSearch(std::span<const float> air_llrs, int codewords, CodeRate rate,
                                  Modulation mod, std::span<const SeedHypothesis> hypotheses,
                                  bool solve);

}  // namespace mcdpsk_frame
}  // namespace protocol
}  // namespace ultra
