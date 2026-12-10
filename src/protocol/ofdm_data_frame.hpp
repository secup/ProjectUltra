#pragma once
// Compact OFDM DATA frame (INV-OFDM-FRAME-001): the session's turbo data frame with an
// 8-byte header that says where the frame sits in its physical turn.
//
// Why. A v2 OFDM DATA frame inside the one-codeword turbo frame spends 19 bytes on framing (a
// 17-byte header with the magic, type, both callsign hashes, codeword count and header CRC, plus a
// 2-byte frame CRC) although the turbo codec already carries a CRC-32C - 24 % of a QPSK R1/4
// 4-codeword frame (80 information bytes). And nothing in a frame tells the receiver how long the
// burst it belongs to is: that comes only from the group's descriptor (lost ~40 % of the time at
// ITU Good 5 dB without the known-bit decode) or from the last frame's end-of-turn flag, so a group
// whose descriptor and tail were lost could not be acknowledged even when its middle decoded.
//
// Format. Same air geometry, same turbo code, same information size as the v2 turbo frame
// (cw x the rate's information bytes per 648-bit block):
//   byte 0      the v2 flags byte, verbatim (MORE_FRAG, FINAL, PHYSICAL_BURST_END, COMPRESSED,
//               move-epoch bits: the protocol's semantics are unchanged)
//   bytes 1-2   seq (big-endian)
//   byte 3      physical position: (index << 4) | (count - 1) - this frame is number `index` of
//               the `count` DATA frames (1..16) of its physical turn; 0xF0 = not known
//   bytes 4-5   payload length (big-endian)
//   bytes 6-7   header CRC-16 over bytes 0-5 (XOR the session seed's low 16 bits): a FAILED
//               decode's hard decisions still identify the frame for chase combining, as the v2
//               header's CRC did
//   bytes 8..   payload, padded with the fixed-frame PRBS
// and the codec's CRC-32C, seeded from the direction's callsign hashes: a frame from another
// session fails the check (2^-32), so addressing costs no byte. The type is implicit (DATA).
// Payload per frame = information bytes - 8 (v2: - 19): QPSK R1/4 cw 4 61 -> 72 bytes (+18 %),
// QPSK R1/2 cw 5 181 -> 192 (+6 %), 16QAM R2/3 cw 8 413 -> 424 (+3 %).
//
// The receiver accepts both layouts in one turbo decode (the CRC seed tells them apart: seeded =
// compact, plain = v2), rebuilds the v2 frame (with the session's hashes), so the protocol above
// the modem sees exactly what it saw before. The sender uses the compact layout inside a session
// (ModemEngine has the session's addresses) when the data frames are turbo.
#include "frame_v2.hpp"
#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace ultra {
namespace protocol {
namespace ofdm_frame {

constexpr size_t kHeaderBytes = v2::kOfdmCompactHeaderBytes;
constexpr uint8_t kPositionUnknown = 0xF0;  // index 15 of a 1-frame turn: impossible

struct Position {
    int index = -1;  // 0-based index of this DATA frame in its physical turn
    int count = 0;   // DATA frames in the turn; 0 = not known
    bool known() const { return count > 0 && index >= 0 && index < count; }
};

uint8_t packPosition(const Position& pos);
Position unpackPosition(uint8_t byte);

// CRC seed for the direction src -> dst (24-bit callsign hashes); never 0, and distinct from the
// MC-DPSK compact frame's seed for the same pair.
uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash);
// The OFDM seed of the direction whose MC-DPSK seed (mcdpsk_frame::sessionCrcSeed) is `mcdpsk_seed`,
// and back: sessionCrcSeed is the MC-DPSK seed XOR this constant ("OFDM"). A monitor keeps every
// direction in the OFDM seed space, so one session's OFDM and MC-DPSK frames confirm each other
// (BUG-MONITOR-MCDPSK-NO-JOIN). The 0 -> 1 remap both seeds share makes the inverse ambiguous for
// one seed in 2^32.
inline constexpr uint32_t kOfdmSeedTweak = 0x4F46444Du;
inline uint32_t ofdmSeedOfMcDpskSeed(uint32_t mcdpsk_seed) {
    const uint32_t seed = mcdpsk_seed ^ kOfdmSeedTweak;
    return seed != 0 ? seed : 1u;
}
inline uint32_t mcDpskSeedOfOfdmSeed(uint32_t ofdm_seed) { return ofdm_seed ^ kOfdmSeedTweak; }

// Information bytes of the turbo codeword (the CRC-32C excluded): identical to the v2 turbo frame.
size_t infoBytesFor(CodeRate rate, int cw_count);

// True when `v2_data_frame` is a v2 DATA frame whose payload fits the compact layout at this rate.
bool fits(ByteSpan v2_data_frame, CodeRate rate, int cw_count);

// Encode a serialized v2 DATA frame into the frame's air bits (cw x 648 bits, packed MSB-first,
// air order). nullopt when the bytes are not a v2 DATA frame or the payload does not fit.
std::optional<Bytes> encode(ByteSpan v2_data_frame, CodeRate rate, int cw_count,
                            const Position& position);

struct Header {
    uint8_t flags = 0;
    uint16_t seq = 0;
    Position position;
    uint16_t length = 0;
    uint16_t header_crc = 0;
};

// The compact header of `info` (decoded or hard-decision information bytes) when its header CRC
// passes for the direction src -> dst and the length fits; nullopt otherwise.
std::optional<Header> parseHeader(const Bytes& info, CodeRate rate, int cw_count,
                                  uint32_t src_hash, uint32_t dst_hash);

struct DecodeResult {
    bool ok = false;
    bool compact = false;  // the decoded frame used the compact layout
    Bytes frame;           // ok: compact -> the rebuilt v2 frame; v2 -> the info bytes as sent
    Position position;     // compact frames only
    Bytes hard_info;       // de-whitened hard decisions (valid or not)
    int iterations = 0;
};

// One turbo decode that accepts the compact layout for the direction src -> dst (when
// `session_known`) and the v2 layout. src_hash: the sender (the receiver's peer); dst_hash: us.
DecodeResult decode(std::span<const float> air_llrs, CodeRate rate, int cw_count,
                    uint32_t src_hash, uint32_t dst_hash, bool session_known);

// ---------------------------------------------------------------------------------------------
// Monitor only (INV-MONITOR-SEED-001; src/gui/modem/monitor_seed_book.hpp). A listener that tuned
// in mid-QSO heard no CONNECT, so it holds no callsign hashes to seed the CRC with. It decodes
// against the direction seeds it knows, and - for a frame none of them verifies - solves the seed
// the frame was sent with. A solved seed is a CANDIDATE: any converged codeword yields one, so the
// frame proves nothing until a second, independent frame verifies the same seed by its full
// CRC-32C (or the seed is sessionCrcSeed of a pair of hashes actually heard).
// ---------------------------------------------------------------------------------------------
struct SeedHypothesis {
    uint32_t seed = 0;      // sessionCrcSeed(src, dst) of the direction (OFDM)
    uint32_t src_hash = 0;  // the hashes a verified frame is rebuilt with (a monitor may use
    uint32_t dst_hash = 0;  //   placeholder labels for a direction it has not identified)
};

struct SeedSearchResult {
    DecodeResult decoded;  // ok: verified as v2 (plain CRC) or with hypotheses[matched]
    int matched = -1;      // the hypothesis that verified (compact), -1: none / v2
    // The seed solve: the decoder converged, no seed verified, and the frame's own header
    // verifies with the solved seed (its CRC-16 XOR the seed's low 16 bits, a length that fits,
    // the fixed-frame pad after the payload). Still only a candidate.
    bool candidate = false;
    uint32_t candidate_seed = 0;
    Header candidate_header;
    Bytes candidate_info;  // the de-whitened information bytes (header, payload, pad)
};

// One turbo decode testing the plain CRC (the v2 layout) and every hypothesis; with `solve`, a
// frame none verifies is checked as a seed candidate.
SeedSearchResult decodeSeedSearch(std::span<const float> air_llrs, CodeRate rate, int cw_count,
                                  std::span<const SeedHypothesis> hypotheses, bool solve);

// The compact header of `info` checked with an explicit seed (parseHeader's test).
std::optional<Header> parseHeaderWithSeed(const Bytes& info, CodeRate rate, int cw_count,
                                          uint32_t seed);
// True when the bytes after the header's payload are the fixed-frame pad (v2::padFixedFrameInfo).
bool padMatches(const Bytes& info, const Header& header);
// The v2 DATA frame a compact frame's information bytes carry, addressed src -> dst.
Bytes rebuildFrame(const Bytes& info, const Header& header, int cw_count, uint32_t src_hash,
                   uint32_t dst_hash);

// decodeSeedSearch in decodeStatus's contract (a candidate is a failed decode: status not success).
v2::CodewordStatus decodeStatusSeedSearch(const std::vector<float>& air_soft, CodeRate rate,
                                          int cw_count, std::span<const SeedHypothesis> hypotheses,
                                          bool solve, SeedSearchResult* detail);

// The decoder's view: decode() wrapped in the LDPC-era CodewordStatus contract of
// v2::decodeTurboFixedFrame (success => every entry decoded, data[0] = the v2 frame).
v2::CodewordStatus decodeStatus(const std::vector<float>& air_soft, CodeRate rate, int cw_count,
                                uint32_t src_hash, uint32_t dst_hash,
                                bool session_known, DecodeResult* detail = nullptr);

}  // namespace ofdm_frame
}  // namespace protocol
}  // namespace ultra
