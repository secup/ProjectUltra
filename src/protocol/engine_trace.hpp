#pragma once
// The protocol-engine trace (N2, docs/ARCHITECTURE_PLAN.md step 1): every input a ProtocolEngine
// receives and every output it produces, in the order the engine saw them, each stamped with the
// engine's own tick clock. A recorded trace re-drives a fresh engine (the rate decision-trace golden
// test): the replay's outputs must equal the recorded ones, so an input the trace lacks shows up as
// a divergence instead of a stale fixture.
//
// Format: a file header {magic "UETR", u16 version}, then records {u64 t_ms, u16 kind, u32 length,
// body}. Bodies are little-endian, built with BodyWriter and read back with BodyReader.
//
// Privacy: a trace never holds user content. DATA frames are written through redactDataFrame (the
// structure the protocol reads is kept, the content zeroed, the CRC recomputed); a message or file
// the operator sends is recorded by its size only.

#include "ultra/types.hpp"

#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ultra {
namespace protocol {
namespace trace {

inline constexpr char kMagic[4] = {'U', 'E', 'T', 'R'};
inline constexpr uint16_t kVersion = 1;

// One value per engine entry point (inputs), per answer the engine pulled from its front end
// (queries), and per callback it fired (outputs). Values are on the wire: append, never renumber.
enum class Kind : uint16_t {
    // Inputs: configuration and operator actions.
    ConfigSet = 1,  // body: u8 setting (ConfigKey), then its value
    Connect = 2,
    AcceptCall = 3,
    RejectCall = 4,
    DropParkedCall = 5,
    Disconnect = 6,
    Abort = 7,
    AbortTxNow = 8,
    SendMessage = 9,   // u32 bytes
    SendBinary = 10,   // u32 bytes
    SendFile = 11,     // u32 bytes
    CancelFile = 12,
    Reset = 13,
    ResetStats = 14,
    EndCloseGrace = 15,
    StationIdLeadUnsent = 16,
    // Inputs: the receive path.
    RxData = 32,
    DataSyncAccepted = 33,
    BurstGroup = 34,
    AnchoredNoGroup = 35,
    BurstOutcomeUnknown = 36,
    FrameEvms = 37,
    FrameTemporalCvs = 38,
    DescriptorModeChange = 39,
    ToneAckDetection = 40,
    MeasuredSnr = 41,
    PhysicalStats = 42,
    McDpskModulation = 43,
    McDpskGeometry = 44,
    WindowAnchor = 45,
    McDpskFrameLost = 46,
    McDpskTailLost = 47,
    RxWaveform = 48,
    RxFrameMcDpsk = 49,
    McDpskMargin = 50,
    ChannelQuality = 51,
    ChannelCoherence = 52,
    RxLevelVerdict = 53,
    BurstChannelMeasured = 54,
    InboundCallBandwidth = 55,
    // Queries: what a front-end provider answered.
    QueryTxActive = 64,
    QueryChannelBusy = 65,
    QueryRxActivity = 66,  // u32 within_ms, u8 answer
    // Outputs.
    OutTxData = 96,
    OutBurst = 97,
    OutToneAck = 98,
    OutArmToneAckMonitor = 99,
    OutDriveAdvisory = 100,
    OutConnectionChanged = 101,
    OutDataModeChanged = 102,
    OutWaveformCrossing = 103,
    OutRobustControlOnce = 104,
    OutLightControlOnce = 105,
    OutPeerTxRelease = 106,
    OutRxRungPrior = 107,
    OutSessionAddresses = 108,
    // Content outputs: what the peer's objects decoded to. A replay rebuilds DATA frames with
    // zeroed content, so these are recorded for the reader and never compared.
    OutContentMessage = 120,  // u32 bytes
    OutContentData = 121,     // u32 bytes, u8 more
    OutContentFile = 122,     // u8 ok
};

const char* kindName(Kind kind);
bool isOutput(Kind kind);
bool isContentOutput(Kind kind);
bool isQuery(Kind kind);

struct Record {
    uint64_t t_ms = 0;
    Kind kind = Kind::Reset;
    Bytes body;
};

class BodyWriter {
public:
    BodyWriter& u8(uint8_t v);
    BodyWriter& u16(uint16_t v);
    BodyWriter& u32(uint32_t v);
    BodyWriter& u64(uint64_t v);
    BodyWriter& i32(int32_t v) { return u32(static_cast<uint32_t>(v)); }
    BodyWriter& f32(float v);
    BodyWriter& f64(double v);
    BodyWriter& boolean(bool v) { return u8(v ? 1 : 0); }
    BodyWriter& bytes(const Bytes& v);  // u32 length + bytes
    BodyWriter& str(const std::string& v);
    Bytes take() { return std::move(out_); }
    const Bytes& data() const { return out_; }

private:
    Bytes out_;
};

// Reads what BodyWriter wrote. A read past the end returns 0 and clears ok().
class BodyReader {
public:
    explicit BodyReader(const Bytes& body) : body_(body) {}
    uint8_t u8();
    uint16_t u16();
    uint32_t u32();
    uint64_t u64();
    int32_t i32() { return static_cast<int32_t>(u32()); }
    float f32();
    double f64();
    bool boolean() { return u8() != 0; }
    Bytes bytes();
    std::string str();
    bool ok() const { return ok_; }
    bool atEnd() const { return pos_ == body_.size(); }

private:
    bool take(void* dst, size_t n);
    const Bytes& body_;
    size_t pos_ = 0;
    bool ok_ = true;
};

// A v2 DATA frame with its content zeroed: the 17-byte header and the payload length stay, and so
// does the structure the receiver parses at the head of an object (its payload type and object id,
// FILE_START's flags, size and CRC with the filename masked to 'f', FILE_DATA's transfer and offset,
// OBJECT_RESUME's header); the frame CRC is recomputed. A frame that is not a valid v2 DATA frame is
// returned unchanged (control frames carry no user content). Stateless: a continuation fragment
// whose first byte happens to read as a payload type keeps that type's few header bytes.
Bytes redactDataFrame(const Bytes& frame);

// Serializes records to a file off the caller's thread: append() copies the record into a pending
// buffer under a short lock; a writer thread does the file I/O. Nothing on the caller's thread waits
// on the disk.
class TraceWriter {
public:
    TraceWriter() = default;
    ~TraceWriter();
    TraceWriter(const TraceWriter&) = delete;
    TraceWriter& operator=(const TraceWriter&) = delete;

    bool open(const std::string& path);
    void append(uint64_t t_ms, Kind kind, const Bytes& body);
    void close();  // flushes and joins the writer
    bool isOpen() const { return file_ != nullptr; }

private:
    void writerLoop();
    std::FILE* file_ = nullptr;
    std::mutex mutex_;
    std::condition_variable cv_;
    Bytes pending_;
    bool stop_ = false;
    std::thread thread_;
};

// The records of a trace (a file's bytes). False, with a reason, on a bad header or a cut record.
bool parseTrace(const Bytes& file_bytes, std::vector<Record>& out, std::string* error = nullptr);
bool readTraceFile(const std::string& path, std::vector<Record>& out, std::string* error = nullptr);
// The bytes of a trace holding these records (fixtures and tests).
Bytes serializeTrace(const std::vector<Record>& records);

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
