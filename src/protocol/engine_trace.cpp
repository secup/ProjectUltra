#include "protocol/engine_trace.hpp"

#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>

namespace ultra {
namespace protocol {
namespace trace {

const char* kindName(Kind kind) {
    switch (kind) {
        case Kind::ConfigSet: return "ConfigSet";
        case Kind::Connect: return "Connect";
        case Kind::AcceptCall: return "AcceptCall";
        case Kind::RejectCall: return "RejectCall";
        case Kind::DropParkedCall: return "DropParkedCall";
        case Kind::Disconnect: return "Disconnect";
        case Kind::Abort: return "Abort";
        case Kind::AbortTxNow: return "AbortTxNow";
        case Kind::SendTextMessage: return "SendTextMessage";
        case Kind::SendBinary: return "SendBinary";
        case Kind::SendFile: return "SendFile";
        case Kind::CancelFile: return "CancelFile";
        case Kind::Reset: return "Reset";
        case Kind::ResetStats: return "ResetStats";
        case Kind::EndCloseGrace: return "EndCloseGrace";
        case Kind::StationIdLeadUnsent: return "StationIdLeadUnsent";
        case Kind::Tick: return "Tick";
        case Kind::Environment: return "Environment";
        case Kind::CallbackInstalled: return "CallbackInstalled";
        case Kind::ToneAckCandidate: return "ToneAckCandidate";
        case Kind::RxData: return "RxData";
        case Kind::DataSyncAccepted: return "DataSyncAccepted";
        case Kind::BurstGroup: return "BurstGroup";
        case Kind::AnchoredNoGroup: return "AnchoredNoGroup";
        case Kind::BurstOutcomeUnknown: return "BurstOutcomeUnknown";
        case Kind::FrameEvms: return "FrameEvms";
        case Kind::FrameTemporalCvs: return "FrameTemporalCvs";
        case Kind::DescriptorModeChange: return "DescriptorModeChange";
        case Kind::ToneAckDetection: return "ToneAckDetection";
        case Kind::MeasuredSnr: return "MeasuredSnr";
        case Kind::McDpskModulation: return "McDpskModulation";
        case Kind::McDpskGeometry: return "McDpskGeometry";
        case Kind::WindowAnchor: return "WindowAnchor";
        case Kind::McDpskFrameLost: return "McDpskFrameLost";
        case Kind::McDpskTailLost: return "McDpskTailLost";
        case Kind::RxWaveform: return "RxWaveform";
        case Kind::RxFrameMcDpsk: return "RxFrameMcDpsk";
        case Kind::McDpskMargin: return "McDpskMargin";
        case Kind::ChannelQuality: return "ChannelQuality";
        case Kind::ChannelCoherence: return "ChannelCoherence";
        case Kind::RxLevelVerdict: return "RxLevelVerdict";
        case Kind::BurstChannelMeasured: return "BurstChannelMeasured";
        case Kind::InboundCallBandwidth: return "InboundCallBandwidth";
        case Kind::ChannelSnr: return "ChannelSnr";
        case Kind::FrameFading: return "FrameFading";
        case Kind::QueryTxActive: return "QueryTxActive";
        case Kind::QueryChannelBusy: return "QueryChannelBusy";
        case Kind::QueryRxActivity: return "QueryRxActivity";
        case Kind::QuerySteadyClock: return "QuerySteadyClock";
        case Kind::QueryIdLeadUnsent: return "QueryIdLeadUnsent";
        case Kind::OutTxData: return "OutTxData";
        case Kind::OutBurst: return "OutBurst";
        case Kind::OutToneAck: return "OutToneAck";
        case Kind::OutArmToneAckMonitor: return "OutArmToneAckMonitor";
        case Kind::OutDriveAdvisory: return "OutDriveAdvisory";
        case Kind::OutConnectionChanged: return "OutConnectionChanged";
        case Kind::OutDataModeChanged: return "OutDataModeChanged";
        case Kind::OutWaveformCrossing: return "OutWaveformCrossing";
        case Kind::OutRobustControlOnce: return "OutRobustControlOnce";
        case Kind::OutLightControlOnce: return "OutLightControlOnce";
        case Kind::OutPeerTxRelease: return "OutPeerTxRelease";
        case Kind::OutRxRungPrior: return "OutRxRungPrior";
        case Kind::OutSessionAddresses: return "OutSessionAddresses";
        case Kind::OutContentMessage: return "OutContentMessage";
        case Kind::OutContentData: return "OutContentData";
        case Kind::OutContentFile: return "OutContentFile";
        case Kind::OutTeardown: return "OutTeardown";
        case Kind::OutIncomingCall: return "OutIncomingCall";
        case Kind::OutPeerClosed: return "OutPeerClosed";
        case Kind::OutLocalClose: return "OutLocalClose";
        case Kind::OutStationId: return "OutStationId";
        case Kind::OutStationIdLead: return "OutStationIdLead";
        case Kind::OutConnectAckTone: return "OutConnectAckTone";
        case Kind::OutExpectConnectAckTone: return "OutExpectConnectAckTone";
        case Kind::OutModeNegotiated: return "OutModeNegotiated";
        case Kind::OutConnectWaveform: return "OutConnectWaveform";
        case Kind::OutPhyMaskV1: return "OutPhyMaskV1";
        case Kind::OutMessageTxStatus: return "OutMessageTxStatus";
        case Kind::OutFileProgress: return "OutFileProgress";
        case Kind::OutFileSent: return "OutFileSent";
        case Kind::OutHandshakeConfirmed: return "OutHandshakeConfirmed";
        case Kind::OutDataTurnAcquired: return "OutDataTurnAcquired";
        case Kind::OutFullAnchorExpected: return "OutFullAnchorExpected";
        case Kind::OutOutboundCallStart: return "OutOutboundCallStart";
        case Kind::OutSessionCallsigns: return "OutSessionCallsigns";
        case Kind::OutToneAckPlausible: return "OutToneAckPlausible";
    }
    return "?";
}

bool isOutput(Kind kind) { return static_cast<uint16_t>(kind) >= 96; }
bool isContentOutput(Kind kind) {
    const auto v = static_cast<uint16_t>(kind);
    return v >= 120 && v < 128;
}
bool isQuery(Kind kind) {
    const auto v = static_cast<uint16_t>(kind);
    return v >= 64 && v < 96;
}

// ---- BodyWriter / BodyReader (little-endian) ----

BodyWriter& BodyWriter::u8(uint8_t v) {
    out_.push_back(v);
    return *this;
}
BodyWriter& BodyWriter::u16(uint16_t v) {
    out_.push_back(static_cast<uint8_t>(v));
    out_.push_back(static_cast<uint8_t>(v >> 8));
    return *this;
}
BodyWriter& BodyWriter::u32(uint32_t v) {
    for (int i = 0; i < 4; ++i) out_.push_back(static_cast<uint8_t>(v >> (8 * i)));
    return *this;
}
BodyWriter& BodyWriter::u64(uint64_t v) {
    for (int i = 0; i < 8; ++i) out_.push_back(static_cast<uint8_t>(v >> (8 * i)));
    return *this;
}
BodyWriter& BodyWriter::f32(float v) {
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return u32(bits);
}
BodyWriter& BodyWriter::f64(double v) {
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return u64(bits);
}
BodyWriter& BodyWriter::bytes(const Bytes& v) {
    u32(static_cast<uint32_t>(v.size()));
    out_.insert(out_.end(), v.begin(), v.end());
    return *this;
}
BodyWriter& BodyWriter::str(const std::string& v) {
    u32(static_cast<uint32_t>(v.size()));
    out_.insert(out_.end(), v.begin(), v.end());
    return *this;
}

bool BodyReader::take(void* dst, size_t n) {
    if (!ok_ || body_.size() - pos_ < n) {
        ok_ = false;
        std::memset(dst, 0, n);
        return false;
    }
    std::memcpy(dst, body_.data() + pos_, n);
    pos_ += n;
    return true;
}
uint8_t BodyReader::u8() {
    uint8_t v = 0;
    take(&v, 1);
    return v;
}
uint16_t BodyReader::u16() {
    uint8_t b[2];
    take(b, 2);
    return static_cast<uint16_t>(b[0] | (b[1] << 8));
}
uint32_t BodyReader::u32() {
    uint8_t b[4];
    take(b, 4);
    uint32_t v = 0;
    for (int i = 3; i >= 0; --i) v = (v << 8) | b[i];
    return v;
}
uint64_t BodyReader::u64() {
    uint8_t b[8];
    take(b, 8);
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | b[i];
    return v;
}
float BodyReader::f32() {
    const uint32_t bits = u32();
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}
double BodyReader::f64() {
    const uint64_t bits = u64();
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}
Bytes BodyReader::bytes() {
    const uint32_t n = u32();
    if (!ok_ || body_.size() - pos_ < n) {
        ok_ = false;
        return {};
    }
    Bytes v(body_.begin() + static_cast<std::ptrdiff_t>(pos_),
            body_.begin() + static_cast<std::ptrdiff_t>(pos_ + n));
    pos_ += n;
    return v;
}
std::string BodyReader::str() {
    const Bytes b = bytes();
    return std::string(b.begin(), b.end());
}

// ---- redaction ----

namespace {

// How many payload bytes at the head of an object are structure, not content.
size_t structuralPrefixBytes(const uint8_t* p, size_t n, size_t* filename_from) {
    *filename_from = n;
    if (n == 0) return 0;
    switch (static_cast<PayloadType>(p[0])) {
        case PayloadType::FILE_START:
            // TYPE FLAGS SIZE(4) CRC32(4) FILENAME: the CRC32 is zeroed (redactDataFrame), the
            // filename masked, its length kept.
            *filename_from = std::min<size_t>(n, file_payload::start::kFilename);
            return n;
        case PayloadType::FILE_DATA:
            return std::min<size_t>(n, file_payload::data::kData);  // TYPE, transfer id + 24-bit offset
        case PayloadType::TEXT_MESSAGE_OBJECT:
        case PayloadType::BINARY_OBJECT:
            return std::min<size_t>(n, kMessageObjectPrefixBytes);
        case PayloadType::OBJECT_RESUME:
            return std::min<size_t>(n, kObjectResumeHeaderBytes);
        default:
            return 0;
    }
}

}  // namespace

Bytes redactDataFrame(const Bytes& frame) {
    const auto parsed = v2::DataFrame::deserialize(ByteSpan(frame.data(), frame.size()));
    if (!parsed || parsed->type != v2::FrameType::DATA) {
        return frame;
    }
    Bytes out = frame;
    constexpr size_t kHeader = v2::DataFrame::HEADER_SIZE;
    const size_t payload_len = parsed->payload_len;
    uint8_t* payload = out.data() + kHeader;
    size_t filename_from = payload_len;
    const size_t keep = structuralPrefixBytes(payload, payload_len, &filename_from);
    for (size_t i = filename_from; i < keep; ++i) payload[i] = 'f';
    // FILE_START's CRC32 is a hash of the content: zeroed too (a replay's stand-in file has another).
    if (payload_len >= file_payload::start::kFilename &&
        static_cast<PayloadType>(payload[file_payload::kType]) == PayloadType::FILE_START) {
        std::fill(payload + file_payload::start::kCrc32, payload + file_payload::start::kFilename, uint8_t{0});
    }
    std::fill(payload + keep, payload + payload_len, uint8_t{0});
    const size_t frame_end = kHeader + payload_len + v2::DataFrame::CRC_SIZE;
    const uint16_t fcrc = v2::ControlFrame::calculateCRC(out.data(), frame_end - 2);
    out[frame_end - 2] = static_cast<uint8_t>(fcrc >> 8);
    out[frame_end - 1] = static_cast<uint8_t>(fcrc & 0xFF);
    // Bytes past the frame (padding) carry nothing the protocol reads.
    std::fill(out.begin() + static_cast<std::ptrdiff_t>(frame_end), out.end(), uint8_t{0});
    return out;
}

// ---- file I/O ----

namespace {

void appendRecordBytes(Bytes& out, uint64_t t_ms, Kind kind, const Bytes& body) {
    BodyWriter w;
    w.u64(t_ms).u16(static_cast<uint16_t>(kind)).u32(static_cast<uint32_t>(body.size()));
    const Bytes& head = w.data();
    out.insert(out.end(), head.begin(), head.end());
    out.insert(out.end(), body.begin(), body.end());
}

Bytes fileHeader() {
    Bytes h(kMagic, kMagic + 4);
    h.push_back(static_cast<uint8_t>(kVersion));
    h.push_back(static_cast<uint8_t>(kVersion >> 8));
    return h;
}

}  // namespace

// ---- EngineTap ----

namespace {

void putLeb128(Bytes& out, uint32_t v) {
    do {
        uint8_t byte = static_cast<uint8_t>(v & 0x7F);
        v >>= 7;
        if (v != 0) byte |= 0x80;
        out.push_back(byte);
    } while (v != 0);
}

bool getLeb128(const Bytes& in, size_t& pos, uint32_t& v) {
    v = 0;
    for (int shift = 0; shift < 35; shift += 7) {
        if (pos >= in.size()) return false;
        const uint8_t byte = in[pos++];
        v |= static_cast<uint32_t>(byte & 0x7F) << shift;
        if ((byte & 0x80) == 0) return true;
    }
    return false;
}

constexpr size_t kMaxTickRun = 1u << 16;

}  // namespace

Bytes encodeTickRun(const std::vector<uint32_t>& elapsed_ms) {
    Bytes out;
    out.reserve(elapsed_ms.size() + 3);
    putLeb128(out, static_cast<uint32_t>(elapsed_ms.size()));
    for (uint32_t e : elapsed_ms) putLeb128(out, e);
    return out;
}

bool decodeTickRun(const Bytes& body, std::vector<uint32_t>& elapsed_ms) {
    elapsed_ms.clear();
    size_t pos = 0;
    uint32_t count = 0;
    if (!getLeb128(body, pos, count) || count > kMaxTickRun) return false;
    elapsed_ms.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t e = 0;
        if (!getLeb128(body, pos, e)) return false;
        elapsed_ms.push_back(e);
    }
    return pos == body.size();
}

void EngineTap::flushRunLocked() {
    if (run_.empty()) return;
    if (sink_) sink_(run_start_ms_, Kind::Tick, encodeTickRun(run_));
    run_.clear();
}

void EngineTap::record(Kind kind, const Bytes& body) {
    std::lock_guard<std::mutex> lock(mutex_);
    flushRunLocked();
    if (sink_) sink_(clock_ms_, kind, body);
}

void EngineTap::tick(uint32_t elapsed_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_.size() >= kMaxTickRun) flushRunLocked();
    if (run_.empty()) run_start_ms_ = clock_ms_;
    run_.push_back(elapsed_ms);
    clock_ms_ += elapsed_ms;
}

void EngineTap::flush() {
    std::lock_guard<std::mutex> lock(mutex_);
    flushRunLocked();
}

Bytes redactRxBytes(const Bytes& data) {
    const auto header = v2::parseHeader(data);
    if (header.valid) {
        if (v2::isControlFrame(header.type)) {
            if (data.size() == v2::ControlFrame::SIZE && v2::ControlFrame::deserialize(data)) {
                return data;
            }
        } else if (v2::isConnectFrame(header.type)) {
            if (data.size() == v2::DataFrame::HEADER_SIZE + v2::ConnectFrame::PAYLOAD_SIZE +
                                   v2::DataFrame::CRC_SIZE &&
                v2::ConnectFrame::deserialize(data)) {
                return data;
            }
        } else {
            const auto parsed = v2::DataFrame::deserialize(ByteSpan(data.data(), data.size()));
            if (parsed && parsed->type == v2::FrameType::DATA &&
                data.size() == v2::DataFrame::HEADER_SIZE + parsed->payload_len +
                                   v2::DataFrame::CRC_SIZE) {
                return redactDataFrame(data);
            }
        }
    }
    return Bytes(data.size(), 0);
}

TraceWriter::~TraceWriter() { close(); }

bool TraceWriter::open(const std::string& path) {
    close();
    file_ = std::fopen(path.c_str(), "wb");
    if (file_ == nullptr) return false;
    const Bytes header = fileHeader();
    std::fwrite(header.data(), 1, header.size(), file_);
    stop_ = false;
    thread_ = std::thread(&TraceWriter::writerLoop, this);
    return true;
}

void TraceWriter::append(uint64_t t_ms, Kind kind, const Bytes& body) {
    if (file_ == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        appendRecordBytes(pending_, t_ms, kind, body);
    }
    cv_.notify_one();
}

void TraceWriter::writerLoop() {
    Bytes chunk;
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return stop_ || !pending_.empty(); });
            chunk.swap(pending_);
            if (chunk.empty() && stop_) break;
        }
        if (!chunk.empty()) {
            std::fwrite(chunk.data(), 1, chunk.size(), file_);
            std::fflush(file_);
            chunk.clear();
        }
    }
}

void TraceWriter::close() {
    if (file_ == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_one();
    if (thread_.joinable()) thread_.join();
    std::fclose(file_);
    file_ = nullptr;
    pending_.clear();
}

bool parseTrace(const Bytes& file_bytes, std::vector<Record>& out, std::string* error) {
    out.clear();
    auto fail = [&](const char* why) {
        if (error) *error = why;
        return false;
    };
    if (file_bytes.size() < 6 || !std::equal(kMagic, kMagic + 4, file_bytes.begin())) {
        return fail("not an engine trace (bad magic)");
    }
    const uint16_t version = static_cast<uint16_t>(file_bytes[4] | (file_bytes[5] << 8));
    if (version != kVersion) return fail("unsupported engine trace version");
    size_t pos = 6;
    while (pos < file_bytes.size()) {
        if (file_bytes.size() - pos < 14) return fail("cut record header");
        const Bytes head(file_bytes.begin() + static_cast<std::ptrdiff_t>(pos),
                         file_bytes.begin() + static_cast<std::ptrdiff_t>(pos + 14));
        BodyReader r(head);
        Record rec;
        rec.t_ms = r.u64();
        rec.kind = static_cast<Kind>(r.u16());
        const uint32_t len = r.u32();
        pos += 14;
        if (file_bytes.size() - pos < len) return fail("cut record body");
        rec.body.assign(file_bytes.begin() + static_cast<std::ptrdiff_t>(pos),
                        file_bytes.begin() + static_cast<std::ptrdiff_t>(pos + len));
        pos += len;
        out.push_back(std::move(rec));
    }
    return true;
}

bool readTraceFile(const std::string& path, std::vector<Record>& out, std::string* error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error) *error = "cannot open " + path;
        return false;
    }
    const Bytes bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return parseTrace(bytes, out, error);
}

Bytes serializeTrace(const std::vector<Record>& records) {
    Bytes out = fileHeader();
    for (const auto& r : records) appendRecordBytes(out, r.t_ms, r.kind, r.body);
    return out;
}

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
