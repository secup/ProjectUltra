// The v2 frames on the air - see v2_frame.hpp.
#include "wire/v2_frame.hpp"

#include "ultra/logging.hpp"  // LOG_MODEM
#include <algorithm>
#include <bit>
#include <cstring>

namespace ultra {
namespace protocol {

// ============================================================================
// Shared Protocol Types Implementation
// ============================================================================

const char* waveformModeToString(WaveformMode mode) {
    switch (mode) {
        case WaveformMode::OTFS_EQ:    return "OTFS-EQ";
        case WaveformMode::OTFS_RAW:   return "OTFS-RAW";
        case WaveformMode::MFSK:       return "MFSK";
        case WaveformMode::MC_DPSK:    return "MC-DPSK";
        case WaveformMode::OFDM_CHIRP: return "OFDM-CHIRP";
        case WaveformMode::OFDM_NARROW: return "OFDM-NARROW";
        case WaveformMode::AUTO:       return "AUTO";
        default:                       return "UNKNOWN";
    }
}

Bytes ChannelReport::encode() const {
    Bytes data(5);
    // SNR: 0-50 dB mapped to 0-250 (0.2 dB resolution)
    data[0] = static_cast<uint8_t>(std::min(250.0f, std::max(0.0f, snr_db * 5.0f)));
    // Delay spread: 0-25 ms mapped to 0-250 (0.1 ms resolution)
    data[1] = static_cast<uint8_t>(std::min(250.0f, std::max(0.0f, delay_spread_ms * 10.0f)));
    // Doppler: 0-25 Hz mapped to 0-250 (0.1 Hz resolution)
    data[2] = static_cast<uint8_t>(std::min(250.0f, std::max(0.0f, doppler_spread_hz * 10.0f)));
    // Recommended mode
    data[3] = static_cast<uint8_t>(recommended_mode);
    // Capabilities
    data[4] = capabilities;
    return data;
}

ChannelReport ChannelReport::decode(const Bytes& data) {
    ChannelReport report;
    if (data.size() >= 5) {
        report.snr_db = static_cast<float>(data[0]) / 5.0f;
        report.delay_spread_ms = static_cast<float>(data[1]) / 10.0f;
        report.doppler_spread_hz = static_cast<float>(data[2]) / 10.0f;
        report.recommended_mode = static_cast<WaveformMode>(data[3]);
        report.capabilities = data[4];
    }
    return report;
}

namespace v2 {

// ============================================================================
// Frame type to string
// ============================================================================
const char* frameTypeToString(FrameType type) {
    switch (type) {
        case FrameType::PROBE:       return "PROBE";
        case FrameType::PROBE_ACK:   return "PROBE_ACK";
        case FrameType::CONNECT:     return "CONNECT";
        case FrameType::CONNECT_ACK: return "CONNECT_ACK";
        case FrameType::CONNECT_NAK: return "CONNECT_NAK";
        case FrameType::DISCONNECT:  return "DISCONNECT";
        case FrameType::KEEPALIVE:   return "KEEPALIVE";
        case FrameType::MODE_CHANGE: return "MODE_CHANGE";
        case FrameType::IDENT:       return "IDENT";
        case FrameType::ACK:         return "ACK";
        case FrameType::NACK:        return "NACK";
        case FrameType::TURNOVER:    return "TURNOVER";
        case FrameType::TURN_REQUEST: return "TURN_REQUEST";
        case FrameType::FILE_CANCEL: return "FILE_CANCEL";
        case FrameType::BEACON:      return "BEACON";
        case FrameType::DATA:        return "DATA";
        case FrameType::DATA_START:  return "DATA_START";
        case FrameType::DATA_CONT:   return "DATA_CONT";
        case FrameType::DATA_END:    return "DATA_END";
        default:                     return "UNKNOWN";
    }
}

// ============================================================================
// CRC-16 CCITT (same as v1 for compatibility)
// ============================================================================
uint16_t ControlFrame::calculateCRC(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// ============================================================================
// PHYMaskHeader implementation
// ============================================================================

Bytes PHYMaskHeader::serialize() const {
    namespace pm = layout::phy_mask;
    Bytes out(SIZE, 0);

    out[pm::kMagic] = MAGIC0;
    out[pm::kMagic + 1] = MAGIC1;
    out[pm::kVersionScheme] = packVersionScheme(version, scheme);
    out[pm::kFlags] = flags;
    out[pm::kPayloadProfile] = payload_profile;
    out[pm::kInterleaverId] = interleaver_id;
    out[pm::kMaskCount] = mask_count;
    out[pm::kReserved] = reserved;

    for (size_t i = 0; i < sizeof(active_mask); ++i) {  // little-endian
        out[pm::kActiveMask + i] = static_cast<uint8_t>((active_mask >> (8 * i)) & 0xFF);
    }

    const uint16_t crc = ControlFrame::calculateCRC(out.data(), pm::kCrc);
    const uint16_t inverted_crc = static_cast<uint16_t>(crc ^ 0xFFFF);
    layout::putBe16(out.data() + pm::kCrc, crc);
    layout::putBe16(out.data() + pm::kInvertedCrc, inverted_crc);

    return out;
}

bool PHYMaskHeader::validateFields() const {
    if (version != VERSION_V1 || scheme != SCHEME_BITMAP_INTERLEAVER_V1) {
        return false;
    }
    if (flags != 0 || reserved != 0) {
        return false;
    }
    if (interleaver_id != INTERLEAVER_CARRIER_LDPC_V1) {
        return false;
    }
    if (mask_count < MIN_MASK_COUNT || mask_count > MAX_MASK_COUNT) {
        return false;
    }
    if ((active_mask & ~ACTIVE_CARRIER_MASK) != 0) {
        return false;
    }
    return std::popcount(active_mask) == DATA_CARRIER_COUNT - mask_count;
}

std::optional<PHYMaskHeader> PHYMaskHeader::deserialize(ByteSpan data) {
    namespace pm = layout::phy_mask;
    if (data.size() < SIZE) {
        return std::nullopt;
    }

    if (data[pm::kMagic] != MAGIC0 || data[pm::kMagic + 1] != MAGIC1) {
        return std::nullopt;
    }

    const uint16_t received_crc = layout::getBe16(data.data() + pm::kCrc);
    const uint16_t calculated_crc = ControlFrame::calculateCRC(data.data(), pm::kCrc);
    if (received_crc != calculated_crc) {
        return std::nullopt;
    }

    const uint16_t received_inverted_crc = layout::getBe16(data.data() + pm::kInvertedCrc);
    if (received_inverted_crc != static_cast<uint16_t>(received_crc ^ 0xFFFF)) {
        return std::nullopt;
    }

    PHYMaskHeader h;
    h.version = static_cast<uint8_t>((data[pm::kVersionScheme] >> 4) & 0x0F);
    h.scheme = static_cast<uint8_t>(data[pm::kVersionScheme] & 0x0F);
    h.flags = data[pm::kFlags];
    h.payload_profile = data[pm::kPayloadProfile];
    h.interleaver_id = data[pm::kInterleaverId];
    h.mask_count = data[pm::kMaskCount];
    h.reserved = data[pm::kReserved];
    h.active_mask = 0;
    for (size_t i = 0; i < sizeof(h.active_mask); ++i) {
        h.active_mask |= static_cast<uint64_t>(data[pm::kActiveMask + i]) << (8 * i);
    }
    h.crc16 = received_crc;
    h.inverted_crc16 = received_inverted_crc;

    if (!h.validateFields()) {
        return std::nullopt;
    }
    return h;
}

// ============================================================================
// ControlFrame implementation
// ============================================================================

ControlFrame ControlFrame::makeAck(const std::string& src, const std::string& dst, uint16_t seq) {
    ControlFrame f;
    f.type = FrameType::ACK;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    return f;
}

bool isDisconnectAck(const ControlFrame& frame) {
    return frame.type == FrameType::ACK && frame.seq == DISCONNECT_SEQ &&
           (frame.flags & Flags::STATION_ID) != 0 &&
           (unpackCallsignBase48(frame.payload).has_value() || isLongCallsignMarker48(frame.payload));
}

std::optional<std::string> stationIdOf(const ControlFrame& frame) {
    const bool carries = frame.type == FrameType::IDENT ||
        ((frame.flags & Flags::STATION_ID) != 0 &&
         (frame.type == FrameType::DISCONNECT ||
          (frame.type == FrameType::ACK && frame.seq == DISCONNECT_SEQ)));
    if (!carries) return std::nullopt;
    if (frame.type == FrameType::IDENT) {
        uint8_t call64[kCallsign64Bytes];
        layout::putBe16(call64, frame.seq);
        std::memcpy(call64 + layout::kIdentCallsignSeqBytes, frame.payload, ControlFrame::PAYLOAD_SIZE);
        auto call = unpackCallsign64(call64);
        if (!call || hashCallsign(*call) != frame.src_hash) return std::nullopt;
        return call;
    }
    // A DISCONNECT / close ACK names the base (call48); the SSID is the one the source hash is of.
    const auto base = unpackCallsignBase48(frame.payload);
    if (!base) return std::nullopt;
    for (int ssid = -1; ssid <= kMaxCallsignSsid; ++ssid) {
        const std::string text = Callsign{*base, ssid}.text();
        if (hashCallsign(text) == frame.src_hash) return text;
    }
    return std::nullopt;
}

bool isDisconnectTeardownFrame(const Bytes& frame_data) {
    const auto header = parseHeader(frame_data);
    if (!header.valid || header.seq != DISCONNECT_SEQ) return false;
    if (header.type == FrameType::DISCONNECT) return true;
    if (header.type != FrameType::ACK) return false;
    const auto ctrl = ControlFrame::deserialize(frame_data);
    return ctrl && isDisconnectAck(*ctrl);
}

ControlFrame ControlFrame::makeNack(const std::string& src, const std::string& dst,
                                     uint16_t seq, uint32_t cw_bitmap) {
    ControlFrame f;
    f.type = FrameType::NACK;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);

    NackPayload np;
    np.frame_seq = seq;
    np.cw_bitmap = cw_bitmap;
    np.encode(f.payload);

    return f;
}

ControlFrame ControlFrame::makeTurnover(const std::string& src, const std::string& dst) {
    ControlFrame f;
    f.type = FrameType::TURNOVER;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    return f;
}

ControlFrame ControlFrame::makeTurnRequest(const std::string& src, const std::string& dst) {
    ControlFrame f;
    f.type = FrameType::TURN_REQUEST;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    return f;
}

ControlFrame ControlFrame::makeFileCancel(const std::string& src, const std::string& dst,
                                          uint8_t transfer_id) {
    ControlFrame f;
    f.type = FrameType::FILE_CANCEL;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    f.payload[layout::file_cancel::kTransferId] = transfer_id;
    return f;
}

ControlFrame ControlFrame::makeBurstHeader(const std::string& src, const std::string& dst,
                                           uint16_t seq, uint8_t group_size,
                                           uint8_t cw_per_frame, Modulation mod, CodeRate rate,
                                           uint8_t interleave_flags) {
    ControlFrame f;
    f.type = FrameType::BURST_HEADER;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    namespace bh = layout::burst_header;
    f.payload[bh::kGroupSize] = group_size;
    f.payload[bh::kCwPerFrame] = cw_per_frame;
    f.payload[bh::kModulation] = static_cast<uint8_t>(mod);
    f.payload[bh::kCodeRate] = static_cast<uint8_t>(rate);
    f.payload[bh::kFlags] = interleave_flags;
    // The LDPC lifting size of every data codeword (Z=27, n=648); receivers do not read it.
    f.payload[bh::kLiftingZ] = bh::kLiftingZValue;
    return f;
}

namespace {
// The v2 header's first 12 bytes (layout::header), written and read by every frame's codec.
void writeCommonHeader(uint8_t* out, FrameType type, uint8_t flags, uint16_t seq, uint32_t src_hash,
                       uint32_t dst_hash) {
    namespace hd = layout::header;
    layout::putBe16(out + hd::kMagic, MAGIC_V2);
    out[hd::kType] = static_cast<uint8_t>(type);
    out[hd::kFlags] = flags;
    layout::putBe16(out + hd::kSeq, seq);
    layout::putBe24(out + hd::kSrcHash, src_hash);
    layout::putBe24(out + hd::kDstHash, dst_hash);
}

struct CommonHeader {
    FrameType type;
    uint8_t flags;
    uint16_t seq;
    uint32_t src_hash;
    uint32_t dst_hash;
};

CommonHeader readCommonHeader(const uint8_t* in) {
    namespace hd = layout::header;
    return CommonHeader{static_cast<FrameType>(in[hd::kType]), in[hd::kFlags],
                        layout::getBe16(in + hd::kSeq), layout::getBe24(in + hd::kSrcHash),
                        layout::getBe24(in + hd::kDstHash)};
}

// The station-identification payload of a DISCONNECT / close ACK: Flags::STATION_ID and the base
// (call48), or the long-callsign marker for a base call48 cannot hold. A sender with no valid callsign
// leaves the payload zero and the flag clear.
void stampStationId(ControlFrame& f, const std::string& src) {
    std::memset(f.payload, 0, ControlFrame::PAYLOAD_SIZE);
    if (packCallsignBase48(src, f.payload)) {
        f.flags |= Flags::STATION_ID;
    } else if (isValidCallsign(src)) {
        packLongCallsignMarker48(f.payload);
        f.flags |= Flags::STATION_ID;
    }
}
}  // namespace

ControlFrame ControlFrame::makeDisconnect(const std::string& src, const std::string& dst) {
    ControlFrame f;
    f.type = FrameType::DISCONNECT;
    f.flags = Flags::VERSION_V2;
    f.seq = DISCONNECT_SEQ;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    stampStationId(f, src);
    return f;
}

ControlFrame ControlFrame::makeCloseAck(const std::string& src, const std::string& dst) {
    ControlFrame f = makeAck(src, dst, DISCONNECT_SEQ);
    stampStationId(f, src);
    return f;
}

ControlFrame ControlFrame::makeIdent(const std::string& src, const std::string& dst) {
    ControlFrame f;
    f.type = FrameType::IDENT;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    uint8_t call64[kCallsign64Bytes];
    if (packCallsign64(src, call64)) {
        f.seq = layout::getBe16(call64);
        std::memcpy(f.payload, call64 + layout::kIdentCallsignSeqBytes, PAYLOAD_SIZE);
        f.flags |= Flags::STATION_ID;
    }
    return f;
}

ControlFrame ControlFrame::makeModeChange(const std::string& src, const std::string& dst,
                                           uint16_t seq, Modulation new_mod, CodeRate new_rate,
                                           float snr_db, float fading_index, uint8_t reason,
                                           uint8_t cw_count,
                                           LadderRungId rung_id) {
    ControlFrame f;
    f.type = FrameType::MODE_CHANGE;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    namespace mc = layout::mode_change;
    f.payload[mc::kModulation] = static_cast<uint8_t>(new_mod);
    f.payload[mc::kCodeRate] = static_cast<uint8_t>(new_rate);
    f.payload[mc::kSnr] = encodeSNR(snr_db);
    f.payload[mc::kReason] = reason;
    f.payload[mc::kFadingIndex] = encodeFadingIndex(fading_index);
    f.payload[mc::kCwRung] = packCWCountAndRung(cw_count, rung_id);
    return f;
}

ControlFrame ControlFrame::makeConnectNak(const std::string& src, const std::string& dst) {
    ControlFrame f;
    f.type = FrameType::CONNECT_NAK;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    std::memset(f.payload, 0, PAYLOAD_SIZE);
    return f;
}

Bytes ControlFrame::serialize() const {
    Bytes out(SIZE);
    writeCommonHeader(out.data(), type, flags, seq, src_hash, dst_hash);
    std::memcpy(out.data() + layout::control::kPayload, payload, PAYLOAD_SIZE);
    // CRC-16 over every byte before it
    const uint16_t crc = calculateCRC(out.data(), layout::control::kCrc);
    layout::putBe16(out.data() + layout::control::kCrc, crc);
    return out;
}

std::optional<ControlFrame> ControlFrame::deserialize(ByteSpan data) {
    if (data.size() < SIZE) {
        return std::nullopt;
    }

    // Check magic
    if (layout::getBe16(data.data() + layout::header::kMagic) != MAGIC_V2) {
        return std::nullopt;
    }

    // Verify CRC
    const uint16_t received_crc = layout::getBe16(data.data() + layout::control::kCrc);
    const uint16_t calculated_crc = calculateCRC(data.data(), layout::control::kCrc);
    if (received_crc != calculated_crc) {
        return std::nullopt;
    }

    ControlFrame f;
    const CommonHeader h = readCommonHeader(data.data());
    f.type = h.type;
    f.flags = h.flags;
    f.seq = h.seq;
    f.src_hash = h.src_hash;
    f.dst_hash = h.dst_hash;
    std::memcpy(f.payload, data.data() + layout::control::kPayload, PAYLOAD_SIZE);

    // The two control frames that name a data mode carry one the protocol has (isWireDataMode).
    if (f.type == FrameType::MODE_CHANGE &&
        !isWireDataMode(static_cast<Modulation>(f.payload[layout::mode_change::kModulation]),
                        static_cast<CodeRate>(f.payload[layout::mode_change::kCodeRate]))) {
        return std::nullopt;
    }
    if (f.type == FrameType::BURST_HEADER &&
        !isWireDataMode(static_cast<Modulation>(f.payload[layout::burst_header::kModulation]),
                        static_cast<CodeRate>(f.payload[layout::burst_header::kCodeRate]))) {
        return std::nullopt;
    }
    // ... and a frame size it has (every sender sanitizes it, sanitizeFixedFrameCodewords): the
    // receiver sizes the next frame from it, raw - a forged 255 waited for a frame longer than its
    // ring and lost the group after it (BUG-DESCRIPTOR-CW-UNBOUNDED, INV-OFFAIR-001).
    if (f.type == FrameType::BURST_HEADER &&
        (f.payload[layout::burst_header::kCwPerFrame] < kMinFixedFrameCodewords ||
         f.payload[layout::burst_header::kCwPerFrame] > kMaxFixedFrameCodewords)) {
        return std::nullopt;
    }

    return f;
}

// ============================================================================
// DataFrame implementation
// ============================================================================

uint8_t DataFrame::calculateCodewords(size_t payload_size) {
    return calculateCodewords(payload_size, CodeRate::R1_4);
}

uint8_t DataFrame::calculateCodewords(size_t payload_size, CodeRate rate) {
    // Total frame size = header (17) + payload + frame_CRC (2)
    size_t total = HEADER_SIZE + payload_size + CRC_SIZE;

    size_t bytes_per_cw = getBytesPerCodeword(rate);
    if (total <= bytes_per_cw) {
        return 1;
    }

    size_t data_payload_size = bytes_per_cw - DATA_CW_HEADER_SIZE;
    size_t continuation_bytes = total - bytes_per_cw;
    size_t continuation_cw = (continuation_bytes + data_payload_size - 1) / data_payload_size;

    return static_cast<uint8_t>(1 + continuation_cw);
}

DataFrame DataFrame::makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const Bytes& data) {
    DataFrame f;
    f.type = FrameType::DATA;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    f.payload = data;
    f.payload_len = static_cast<uint16_t>(data.size());
    f.total_cw = calculateCodewords(data.size());
    return f;
}

DataFrame DataFrame::makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const std::string& text) {
    Bytes data(text.begin(), text.end());
    return makeData(src, dst, seq, data);
}

DataFrame DataFrame::makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const Bytes& data, CodeRate cw1_rate) {
    DataFrame f;
    f.type = FrameType::DATA;
    f.flags = Flags::VERSION_V2;
    f.seq = seq;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);
    f.payload = data;
    f.payload_len = static_cast<uint16_t>(data.size());
    f.total_cw = calculateCodewords(data.size(), cw1_rate);
    return f;
}

DataFrame DataFrame::makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const std::string& text, CodeRate cw1_rate) {
    Bytes data(text.begin(), text.end());
    return makeData(src, dst, seq, data, cw1_rate);
}

Bytes DataFrame::serialize() const {
    namespace hd = layout::header;
    // Total size = header + payload + CRC
    size_t total_size = HEADER_SIZE + payload.size() + CRC_SIZE;
    Bytes out(total_size);

    writeCommonHeader(out.data(), type, flags, seq, src_hash, dst_hash);
    out[hd::kTotalCw] = total_cw;
    layout::putBe16(out.data() + hd::kPayloadLen, payload_len);

    // Header CRC (2 bytes) - CRC of the header bytes before it
    const uint16_t hcrc = ControlFrame::calculateCRC(out.data(), hd::kHeaderCrc);
    layout::putBe16(out.data() + hd::kHeaderCrc, hcrc);

    // Payload
    if (!payload.empty()) {
        std::memcpy(out.data() + HEADER_SIZE, payload.data(), payload.size());
    }

    // Frame CRC (2 bytes) - CRC of entire frame except last 2 bytes
    const uint16_t fcrc = ControlFrame::calculateCRC(out.data(), total_size - CRC_SIZE);
    layout::putBe16(out.data() + total_size - CRC_SIZE, fcrc);

    return out;
}

std::optional<DataFrame> DataFrame::deserialize(ByteSpan data) {
    namespace hd = layout::header;
    if (data.size() < HEADER_SIZE + CRC_SIZE) {
        return std::nullopt;
    }

    // Check magic
    if (layout::getBe16(data.data() + hd::kMagic) != MAGIC_V2) {
        return std::nullopt;
    }

    // Verify header CRC
    const uint16_t received_hcrc = layout::getBe16(data.data() + hd::kHeaderCrc);
    const uint16_t calculated_hcrc = ControlFrame::calculateCRC(data.data(), hd::kHeaderCrc);
    if (received_hcrc != calculated_hcrc) {
        return std::nullopt;
    }

    // Parse header
    DataFrame f;
    const CommonHeader h = readCommonHeader(data.data());
    f.type = h.type;
    f.flags = h.flags;
    f.seq = h.seq;
    f.src_hash = h.src_hash;
    f.dst_hash = h.dst_hash;
    f.total_cw = data[hd::kTotalCw];
    f.payload_len = layout::getBe16(data.data() + hd::kPayloadLen);

    // Check we have enough data
    size_t expected_size = HEADER_SIZE + f.payload_len + CRC_SIZE;
    if (data.size() < expected_size) {
        return std::nullopt;
    }

    // Verify frame CRC
    const uint16_t received_fcrc = layout::getBe16(data.data() + expected_size - CRC_SIZE);
    const uint16_t calculated_fcrc = ControlFrame::calculateCRC(data.data(), expected_size - CRC_SIZE);
    if (received_fcrc != calculated_fcrc) {
        return std::nullopt;
    }

    // Extract payload
    if (f.payload_len > 0) {
        f.payload.assign(data.begin() + HEADER_SIZE, data.begin() + HEADER_SIZE + f.payload_len);
    }

    return f;
}

std::string DataFrame::payloadAsText() const {
    return std::string(payload.begin(), payload.end());
}

// ============================================================================
// ConnectFrame implementation (ham-compliant with full callsigns)
// ============================================================================

ConnectFrame ConnectFrame::makeConnect(const std::string& src, const std::string& dst,
                                        uint8_t mode_caps, uint8_t forced_waveform,
                                        uint8_t forced_modulation, uint8_t forced_code_rate,
                                        uint8_t forced_cw_count) {
    ConnectFrame f;
    f.type = FrameType::CONNECT;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);

    // Copy callsigns (null-terminated, max 9 chars)
    f.setSrcCallsign(src);

    f.mode_capabilities = mode_caps;
    f.negotiated_mode = forced_waveform;        // 0xFF = AUTO, else forced
    f.initial_modulation = forced_modulation;   // 0xFF = AUTO, else forced
    f.initial_code_rate = forced_code_rate;     // 0xFF = AUTO, else forced
    f.measured_snr = 0;                         // Not used in CONNECT
    f.data_frame_cw_count = forced_cw_count;    // 0=AUTO, else 1..8 forced
    f.ladder_rung_id = LadderRungId::UNKNOWN;
    f.phy_mask_v1_capability = ultra::protocol::hasPhyMaskV1Capability(f.mode_capabilities);
    return f;
}

ConnectFrame ConnectFrame::makeConnectAck(const std::string& src, const std::string& dst,
                                           uint8_t neg_mode, Modulation init_mod, CodeRate init_rate,
                                           float snr_db, float fading_index,
                                           uint8_t cw_count,
                                           LadderRungId rung_id) {
    ConnectFrame f;
    f.type = FrameType::CONNECT_ACK;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);

    f.setSrcCallsign(src);

    // CONNECT_ACK reuses this byte to carry responder fading index.
    f.mode_capabilities = encodeFadingIndex(fading_index);
    f.negotiated_mode = neg_mode;

    // Initial data mode - eliminates separate MODE_CHANGE after connect
    f.initial_modulation = static_cast<uint8_t>(init_mod);
    f.initial_code_rate = static_cast<uint8_t>(init_rate);
    f.measured_snr = encodeSNR(snr_db);
    f.data_frame_cw_count = cw_count;  // Final negotiated CW count (1..8)
    f.ladder_rung_id = rung_id;
    f.phy_mask_v1_capability = false;
    return f;
}

ConnectFrame ConnectFrame::makeConnectNak(const std::string& src, const std::string& dst) {
    ConnectFrame f;
    f.type = FrameType::CONNECT_NAK;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = hashCallsign(dst);

    f.setSrcCallsign(src);

    f.mode_capabilities = 0;
    f.negotiated_mode = 0;
    f.ladder_rung_id = LadderRungId::UNKNOWN;
    f.phy_mask_v1_capability = false;
    return f;
}

ConnectFrame ConnectFrame::makeConnectAckByHash(const std::string& src, uint32_t dst_hash,
                                                 uint8_t neg_mode, Modulation init_mod, CodeRate init_rate,
                                                 float snr_db, float fading_index,
                                                 uint8_t cw_count,
                                                 LadderRungId rung_id) {
    ConnectFrame f;
    f.type = FrameType::CONNECT_ACK;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = dst_hash & 0xFFFFFF;

    f.setSrcCallsign(src);

    f.mode_capabilities = encodeFadingIndex(fading_index);
    f.negotiated_mode = neg_mode;

    // Initial data mode - eliminates separate MODE_CHANGE after connect
    f.initial_modulation = static_cast<uint8_t>(init_mod);
    f.initial_code_rate = static_cast<uint8_t>(init_rate);
    f.measured_snr = encodeSNR(snr_db);
    f.data_frame_cw_count = cw_count;  // Final negotiated CW count (1..8)
    f.ladder_rung_id = rung_id;
    f.phy_mask_v1_capability = false;
    return f;
}

ConnectFrame ConnectFrame::makeConnectNakByHash(const std::string& src, uint32_t dst_hash) {
    ConnectFrame f;
    f.type = FrameType::CONNECT_NAK;
    f.flags = Flags::VERSION_V2;
    f.seq = 0;
    f.src_hash = hashCallsign(src);
    f.dst_hash = dst_hash & 0xFFFFFF;

    f.setSrcCallsign(src);

    f.mode_capabilities = 0;
    f.negotiated_mode = 0;
    f.phy_mask_v1_capability = false;
    return f;
}

Bytes ConnectFrame::serialize() const {
    namespace hd = layout::header;
    namespace cn = layout::connect;
    // DATA frame format: header (17B) + payload (15B) + CRC (2B) = 34 bytes, sent as a fixed
    // kConnectFrameCodewords R1/4 frame with frame-level interleaving.
    Bytes out(DataFrame::HEADER_SIZE + PAYLOAD_SIZE + DataFrame::CRC_SIZE, 0);

    writeCommonHeader(out.data(), type, flags, seq, src_hash, dst_hash);
    // Total codewords (1 byte): the fixed handshake frame's codeword count
    out[hd::kTotalCw] = static_cast<uint8_t>(kConnectFrameCodewords);
    layout::putBe16(out.data() + hd::kPayloadLen, static_cast<uint16_t>(PAYLOAD_SIZE));
    const uint16_t hcrc = ControlFrame::calculateCRC(out.data(), hd::kHeaderCrc);
    layout::putBe16(out.data() + hd::kHeaderCrc, hcrc);

    // Payload (layout::connect): the sender's call64 (all zero: no callsign), then one byte each
    // for caps, waveform, modulation, rate, SNR, cw/rung and the tx release. The destination is
    // dst_hash only.
    uint8_t* p = out.data() + DataFrame::HEADER_SIZE;
    packCallsign64(getSrcCallsign(), p + cn::kCallsign);
    p[cn::kCapabilities] = mode_capabilities;
    p[cn::kWaveform] = negotiated_mode;
    p[cn::kModulation] = initial_modulation;
    p[cn::kCodeRate] = initial_code_rate;
    p[cn::kSnr] = measured_snr;
    p[cn::kCwRung] = packCWCountAndRung(
        data_frame_cw_count,
        type == FrameType::CONNECT_ACK ? ladder_rung_id : LadderRungId::UNKNOWN,
        type == FrameType::CONNECT_ACK && phy_mask_v1_capability);
    p[cn::kTxRelease] = tx_release_10ms;

    // Frame CRC (2 bytes)
    const size_t fcrc_offset = out.size() - DataFrame::CRC_SIZE;
    const uint16_t fcrc = ControlFrame::calculateCRC(out.data(), fcrc_offset);
    layout::putBe16(out.data() + fcrc_offset, fcrc);

    return out;
}

std::optional<ConnectFrame> ConnectFrame::deserialize(ByteSpan data) {
    namespace hd = layout::header;
    namespace cn = layout::connect;
    constexpr size_t MIN_SIZE = DataFrame::HEADER_SIZE + PAYLOAD_SIZE + DataFrame::CRC_SIZE;
    if (data.size() < MIN_SIZE) {
        return std::nullopt;
    }

    // Verify magic
    if (layout::getBe16(data.data() + hd::kMagic) != MAGIC_V2) {
        return std::nullopt;
    }

    // Check type is CONNECT, CONNECT_ACK or CONNECT_NAK
    FrameType ftype = static_cast<FrameType>(data[hd::kType]);
    if (!isConnectFrame(ftype)) {
        return std::nullopt;
    }

    // Verify header CRC
    const uint16_t stored_hcrc = layout::getBe16(data.data() + hd::kHeaderCrc);
    const uint16_t calc_hcrc = ControlFrame::calculateCRC(data.data(), hd::kHeaderCrc);
    if (stored_hcrc != calc_hcrc) {
        return std::nullopt;
    }

    // Verify frame CRC
    const size_t fcrc_offset = DataFrame::HEADER_SIZE + PAYLOAD_SIZE;
    const uint16_t stored_fcrc = layout::getBe16(data.data() + fcrc_offset);
    const uint16_t calc_fcrc = ControlFrame::calculateCRC(data.data(), fcrc_offset);
    if (stored_fcrc != calc_fcrc) {
        return std::nullopt;
    }

    ConnectFrame f;
    const CommonHeader h = readCommonHeader(data.data());
    f.type = ftype;
    f.flags = h.flags;
    f.seq = h.seq;
    f.src_hash = h.src_hash;
    f.dst_hash = h.dst_hash;

    // Parse payload (layout::connect, after the data frame header)
    const uint8_t* p = data.data() + DataFrame::HEADER_SIZE;
    const uint8_t* call64 = p + cn::kCallsign;
    if (std::any_of(call64, call64 + CALLSIGN_WIRE_BYTES, [](uint8_t b) { return b != 0; })) {
        const auto call = unpackCallsign64(call64);
        if (!call) return std::nullopt;  // no callsign packs to it
        std::memcpy(f.src_callsign, call->c_str(), call->size() + 1);
    }

    f.mode_capabilities = p[cn::kCapabilities];
    f.negotiated_mode = p[cn::kWaveform];
    f.initial_modulation = p[cn::kModulation];
    f.initial_code_rate = p[cn::kCodeRate];
    // A forced (CONNECT) or committed (CONNECT_ACK) profile is AUTO or a mode the protocol has.
    if (!isRequestableModulation(static_cast<Modulation>(f.initial_modulation)) ||
        !isRequestableCodeRate(static_cast<CodeRate>(f.initial_code_rate))) {
        return std::nullopt;
    }
    f.measured_snr = p[cn::kSnr];
    const uint8_t cw_count_wire = p[cn::kCwRung];
    f.tx_release_10ms = p[cn::kTxRelease];
    if (f.type == FrameType::CONNECT_ACK) {
        f.phy_mask_v1_capability = (cw_count_wire & ModeCapabilities::PHY_MASK_V1) != 0;
        f.data_frame_cw_count = unpackCWCount(cw_count_wire);
        f.ladder_rung_id = unpackLadderRungId(cw_count_wire);
    } else {
        f.data_frame_cw_count = unpackCWCount(cw_count_wire);
        f.ladder_rung_id = LadderRungId::UNKNOWN;
        f.phy_mask_v1_capability = ultra::protocol::hasPhyMaskV1Capability(f.mode_capabilities);
    }

    return f;
}

std::string ConnectFrame::getSrcCallsign() const {
    return std::string(src_callsign, ::strnlen(src_callsign, MAX_CALLSIGN_LEN));
}

void ConnectFrame::setSrcCallsign(const std::string& call) {
    std::memset(src_callsign, 0, MAX_CALLSIGN_LEN);
    // A callsign the codec cannot carry stays empty (the frame then names no sender), never cut.
    if (call.size() < MAX_CALLSIGN_LEN && isValidCallsign(call)) {
        std::memcpy(src_callsign, call.data(), call.size());
    }
}

Bytes connectWireImage(const Bytes& frame_bytes, int codewords) {
    namespace hd = layout::header;
    Bytes tx = frame_bytes;
    if (tx.size() >= DataFrame::HEADER_SIZE + DataFrame::CRC_SIZE && tx[hd::kTotalCw] != codewords) {
        tx[hd::kTotalCw] = static_cast<uint8_t>(codewords);
        const uint16_t hcrc = ControlFrame::calculateCRC(tx.data(), hd::kHeaderCrc);
        layout::putBe16(tx.data() + hd::kHeaderCrc, hcrc);
        const size_t fcrc_offset = tx.size() - DataFrame::CRC_SIZE;
        const uint16_t fcrc = ControlFrame::calculateCRC(tx.data(), fcrc_offset);
        layout::putBe16(tx.data() + fcrc_offset, fcrc);
    }
    return tx;
}


bool hasPhyMaskV1Capability(const ConnectFrame& frame) {
    if (frame.type == FrameType::CONNECT_ACK) {
        return frame.phy_mask_v1_capability;
    }
    return ultra::protocol::hasPhyMaskV1Capability(frame.mode_capabilities);
}

void setPhyMaskV1Capability(ConnectFrame& frame) {
    if (frame.type == FrameType::CONNECT_ACK) {
        frame.phy_mask_v1_capability = true;
        return;
    }
    frame.mode_capabilities = ultra::protocol::setPhyMaskV1Capability(frame.mode_capabilities);
    frame.phy_mask_v1_capability = true;
}

// ============================================================================
// NackPayload implementation
// ============================================================================

void NackPayload::encode(uint8_t* out) const {
    layout::putBe16(out + layout::sack::kFrameSeq, frame_seq);
    layout::putBe32(out + layout::sack::kBitmap, cw_bitmap);
}

NackPayload NackPayload::decode(const uint8_t* in) {
    NackPayload np;
    np.frame_seq = layout::getBe16(in + layout::sack::kFrameSeq);
    np.cw_bitmap = layout::getBe32(in + layout::sack::kBitmap);
    return np;
}

// ============================================================================
// Header parse (the first decoded codeword)
// ============================================================================

HeaderInfo parseHeader(const Bytes& first_codeword_data) {
    namespace hd = layout::header;
    HeaderInfo info;

    if (first_codeword_data.size() < BYTES_PER_CODEWORD) {
        return info;  // invalid
    }
    const uint8_t* in = first_codeword_data.data();

    // Check magic
    if (layout::getBe16(in + hd::kMagic) != MAGIC_V2) {
        return info;  // invalid magic
    }

    const CommonHeader h = readCommonHeader(in);
    info.type = h.type;
    info.is_control = isControlFrame(info.type);
    info.seq = h.seq;
    info.src_hash = h.src_hash;
    info.dst_hash = h.dst_hash;

    if (info.is_control) {
        // Control frame: always 1 codeword, verify CRC
        const uint16_t received_crc = layout::getBe16(in + layout::control::kCrc);
        const uint16_t calculated_crc = ControlFrame::calculateCRC(in, layout::control::kCrc);
        if (received_crc != calculated_crc) {
            return info;  // CRC failed
        }
        info.total_cw = 1;
        info.payload_len = 0;
    } else {
        // Data frame: read TOTAL_CW and LEN, verify header CRC
        info.total_cw = in[hd::kTotalCw];
        info.payload_len = layout::getBe16(in + hd::kPayloadLen);

        const uint16_t received_hcrc = layout::getBe16(in + hd::kHeaderCrc);
        const uint16_t calculated_hcrc = ControlFrame::calculateCRC(in, hd::kHeaderCrc);
        if (received_hcrc != calculated_hcrc) {
            LOG_MODEM(WARN, "parseHeader: data frame header CRC mismatch: rx=%04X calc=%04X (total_cw=%d, payload_len=%d)",
                      received_hcrc, calculated_hcrc, info.total_cw, info.payload_len);
            return info;  // Header CRC failed
        }
    }

    info.valid = true;
    return info;
}

} // namespace v2

} // namespace protocol
} // namespace ultra
