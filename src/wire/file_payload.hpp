#pragma once
// The payload layouts inside a DATA frame: the payload type that leads it, the text / binary object
// prefix and its resume, FILE_START and FILE_DATA (the transfer id in the top byte of their 32-bit
// field), and the file flags. The controllers that build and read them: protocol/file_transfer.*,
// Connection's message reassembly (connection_handlers.cpp), the monitor (monitor_traffic.cpp).
//
// Part of the wire home (src/wire/, ARCHITECTURE_PLAN Layer 4): every byte and bit layout on the
// air lives in src/wire/, with static_asserts on its sizes and offsets.

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra {
namespace protocol {

// Payload type discriminator (first byte of DATA frame payload)
enum class PayloadType : uint8_t {
    TEXT_MESSAGE = 0x00,  // Legacy bare text object (no identity) — RX-only
    FILE_START   = 0x01,  // File metadata: flags, size, crc32, filename
    FILE_DATA    = 0x02,  // File chunk: offset + data
    // Reserved, never reuse: the single-frame file block (metadata + whole file in one variable-
    // length OFDM frame) has no sender or receiver. Every file is FILE_START + FILE_DATA in burst
    // groups; a payload led by 0x03 is no file payload.
    FILE_BLOCK   = 0x03,
    // Text message object carrying a logical identity: {0x04, object_id, text...}.
    // The id makes a re-send IDEMPOTENT, which is what lets a mandatory geometry
    // escape re-fragment an in-flight message instead of destroying it
    // (BUG-MESSAGE-LOST-ON-FORCED-DEMOTE). The sender cannot know whether the peer
    // already holds the object — the classic ARQ ambiguity — so the receiver, which
    // CAN know, drops the duplicate.
    //
    // Deliberately NOT in the fixed-frame header: HEADER_SIZE feeds
    // FIXED_FRAME_OVERHEAD, CONNECT sizing and the RX framer, so a header byte would
    // ripple into control frames and capacity math. This prefix is parsed only by the
    // message reassembly path.
    TEXT_MESSAGE_OBJECT = 0x04,
    // A binary block (a TNC data-port block) with the same identity: {0x05, object_id, bytes...},
    // carried in plain DATA frames like a text object, so a geometry change (waveform follow,
    // forced demote) mid-block re-grids it instead of dropping it silently
    // (BUG-BINARY-LOST-ON-GEOMETRY-CHANGE). A receiver still accepts a bare block in
    // DATA_START/DATA_CONT/DATA_END frames from an older sender (no duplicate suppression there).
    BINARY_OBJECT = 0x05,
    // The rest of a text/binary object after a geometry change (BUG-OBJECT-REGRID-RESTARTS):
    // {0x06, object type, object_id, offset (24 bit BE), the object's wire bytes from
    // that offset on}. The offset is into the object's wire bytes ({type, id, content}) and is a
    // prefix the receiver already holds: the sender counts only fragments retired in order, and
    // the receiver keeps its partial prefix across the move-epoch change. Re-sending the whole
    // object from byte 0 at every crossing would never complete a long block on a link that
    // crosses every 30-40 s (ITU Good 8 dB).
    OBJECT_RESUME = 0x06,
};

// {type, object_id} — see PayloadType::TEXT_MESSAGE_OBJECT.
constexpr size_t kMessageObjectPrefixBytes = 2;
// {OBJECT_RESUME, type, object_id, offset[3]} — see PayloadType::OBJECT_RESUME.
constexpr size_t kObjectResumeHeaderBytes = 6;
constexpr uint32_t kObjectResumeMaxOffset = 0xFFFFFFu;
// The largest message / binary object on the wire, its {type, object_id} prefix included: what
// OBJECT_RESUME's 24-bit offset can address (a file stops at 16 MiB too). A sender refuses a larger
// one; a receiver discards a reassembly that grows past it (a peer streaming MORE_FRAG) and goes on;
// the monitor drops one (BUG-REASSEMBLY-UNBOUNDED, INV-OFFAIR-001).
constexpr size_t kMaxObjectWireBytes = size_t{1} << 24;
// Leads the bytes of an object that cannot be resumed (its prefix is gone): no payload type, so
// the completed "object" is discarded as an unknown discriminator, and never re-enters the resume.
constexpr uint8_t kUnresumableObjectMarker = 0xFF;
// Leads the payload of an OFDM burst pad frame (physical-only padding, addressed away from every
// station): no payload type, so a pad that a hash collision ever delivers is discarded.
constexpr uint8_t kBurstPadPayloadMarker = 0x7F;

// Byte offsets inside a DATA frame payload (multi-byte fields big-endian).
namespace file_payload {
inline constexpr size_t kType = 0;  // PayloadType
// FILE_START: {type, flags, size field (transfer id << 24 | original size), CRC32, filename...}
namespace start {
inline constexpr size_t kFlags = 1;      // FileFlags
inline constexpr size_t kSizeField = 2;  // 4: fileTransferIdOf / fileTransferValueOf
inline constexpr size_t kCrc32 = 6;      // 4: fileCrc32 of the original file
inline constexpr size_t kFilename = 10;  // the rest
inline constexpr size_t kFixedBytes = kFilename;
static_assert(kFlags == kType + 1 && kSizeField == kFlags + 1 && kCrc32 == kSizeField + 4 &&
                  kFilename == kCrc32 + 4,
              "FILE_START's fields tile its 10 fixed bytes");
}  // namespace start
// FILE_DATA: {type, offset field (transfer id << 24 | offset), data...}
namespace data {
inline constexpr size_t kOffsetField = 1;  // 4
inline constexpr size_t kData = 5;
inline constexpr size_t kFixedBytes = kData;
static_assert(kOffsetField == kType + 1 && kData == kOffsetField + 4,
              "FILE_DATA's fields tile its 5 fixed bytes");
}  // namespace data
// TEXT_MESSAGE_OBJECT / BINARY_OBJECT: {type, object_id, content...}
namespace object {
inline constexpr size_t kObjectId = 1;
inline constexpr size_t kContent = 2;
static_assert(kContent == kMessageObjectPrefixBytes, "the object prefix is {type, object_id}");
}  // namespace object
// OBJECT_RESUME: {OBJECT_RESUME, the object's type, its object_id, offset (24 bit), wire bytes...}
namespace resume {
inline constexpr size_t kObjectType = 1;
inline constexpr size_t kObjectId = 2;
inline constexpr size_t kOffset = 3;  // 3
inline constexpr size_t kBytes = 6;
static_assert(kObjectType == kType + 1 && kObjectId == kObjectType + 1 && kOffset == kObjectId + 1 &&
                  kBytes == kOffset + 3 && kBytes == kObjectResumeHeaderBytes,
              "OBJECT_RESUME's header fields tile its 6 bytes");
static_assert(kObjectResumeMaxOffset == (uint32_t{1} << (8 * (kBytes - kOffset))) - 1,
              "the resume offset is the 24-bit field's largest value");
}  // namespace resume
}  // namespace file_payload

// Transfer identity (BUG-FILE-CHUNK-CROSSES-TRANSFERS): the top byte of FILE_DATA's
// 32-bit offset and of FILE_START's original-size field names the transfer; the low
// 24 bits are the offset / size (a transfer is at most 16 MiB - 7 h at 5 kbps). 0 = an older sender
// without identity. A late copy of a finished transfer's frame (an ARQ resend below the window, an
// era change's salvage) would be staged as the NEXT file's first bytes and corrupt it. The
// receiver drops frames of the transfers it already finished.
constexpr uint32_t kFileTransferFieldMask = 0x00FFFFFFu;
constexpr uint32_t kFileTransferMaxBytes = kFileTransferFieldMask;
inline uint8_t fileTransferIdOf(uint32_t field) { return static_cast<uint8_t>(field >> 24); }
inline uint32_t fileTransferValueOf(uint32_t field) { return field & kFileTransferFieldMask; }
// The transfer a FILE_START / FILE_DATA payload belongs to (0: not a file frame, or an older sender's).
inline uint8_t filePayloadTransferId(const std::vector<uint8_t>& payload) {
    namespace fp = file_payload;
    if (payload.size() >= fp::start::kSizeField + 4 &&
        payload[fp::kType] == static_cast<uint8_t>(PayloadType::FILE_START)) {
        return payload[fp::start::kSizeField];  // the size field's top byte
    }
    if (payload.size() >= fp::data::kData &&
        payload[fp::kType] == static_cast<uint8_t>(PayloadType::FILE_DATA)) {
        return payload[fp::data::kOffsetField];  // the offset field's top byte
    }
    return 0;
}

// File transfer flags (in FILE_START payload)
namespace FileFlags {
    constexpr uint8_t NONE       = 0x00;
    constexpr uint8_t COMPRESSED = 0x01;  // File data is deflate-compressed
}

}  // namespace protocol
}  // namespace ultra
