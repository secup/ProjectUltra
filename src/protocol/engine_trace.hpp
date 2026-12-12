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
// structure the protocol reads is kept, the content zeroed, the frame CRC recomputed; a file's own
// CRC32 is content and is zeroed too); a message or file
// the operator sends is recorded by its size only.

#include "ultra/types.hpp"

#include <condition_variable>
#include <functional>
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
    SendTextMessage = 9,  // u32 bytes (not "SendMessage": a windows.h macro)
    SendBinary = 10,   // u32 bytes
    SendFile = 11,     // u32 bytes
    CancelFile = 12,
    Reset = 13,
    ResetStats = 14,
    EndCloseGrace = 15,       // u32 dst_hash (endCloseGraceForCall), u8 answer
    StationIdLeadUnsent = 16,
    Tick = 17,                // a run of ticks: encodeTickRun (count, then each elapsed_ms, LEB128)
    Environment = 18,         // str: the non-default environment switches (env_registry.hpp)
    CallbackInstalled = 19,   // u16 slot (the output Kind it fires), u8 installed
    // tone payload, u8 the engine's answer: the one query that reads the clock
    // (isToneBurstAckCandidatePlausible -> Connection::isCrossingLaunchAckCopy), so it is replayed
    ToneAckCandidate = 20,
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
    // 42: reserved, was PhysicalStats (setPhysicalChannelStats, deleted 2026-12-11 with the connect
    //     pick's physical cap, R27)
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
    ChannelSnr = 56,  // f32 db, f32 lo_db, f32 hi_db, u8 status, u8 ReadingLevel (ChannelSnrObs)
    FrameFading = 57,  // one frame's FadingEvidence, u64 modem_ms, u8 decoded, u8 above_knee (FrameFadingObs)
    // Queries: what a front-end provider answered.
    QueryTxActive = 64,
    QueryChannelBusy = 65,
    QueryRxActivity = 66,  // u32 within_ms, u8 answer
    QuerySteadyClock = 67, // u64 nanoseconds since the clock's epoch (Connection::steadyNow)
    // The input other threads write lock-free, recorded where the engine reads it:
    // 68: reserved, was QueryTxPaprOffset (setTxPaprOffsetDb, deleted 2026-12-11 with the PAPR
    //     correction, R27)
    QueryIdLeadUnsent = 69,     // u8 (noteStationIdLeadUnsent since the last read)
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
    OutTeardown = 109,              // u8 active
    OutIncomingCall = 110,          // u8 parked (a name), 0: withdrawn
    OutPeerClosed = 111,
    OutLocalClose = 112,
    OutStationId = 113,             // str callsign
    OutStationIdLead = 114,         // bytes ident frame, u32 the front end's answer (ms)
    OutConnectAckTone = 115,        // tone payload, u16 domain, u32 robust, u32 fast, u8 narrow, u8 answer
    OutExpectConnectAckTone = 116,  // u16 domain, u32 window_ms, u8 narrow
    OutModeNegotiated = 117,        // u8 WaveformMode
    OutConnectWaveform = 118,       // u8 WaveformMode
    OutPhyMaskV1 = 119,             // u8 enabled
    // Content outputs (120-127): what the peer's objects decoded to. A replay rebuilds DATA frames
    // with zeroed content, so these are recorded for the reader and never compared.
    OutContentMessage = 120,  // u32 bytes
    OutContentData = 121,     // u32 bytes, u8 more
    OutContentFile = 122,     // u8 ok
    OutMessageTxStatus = 123, // u8 status, u16 first_seq, u16 last_seq, u8 seq_valid, u32 bytes, u8 binary
    OutFileProgress = 124,    // u32 total, u32 transferred, u32 received, u8 sending
    OutFileSent = 125,        // u8 ok
    // More outputs.
    OutHandshakeConfirmed = 128,
    OutDataTurnAcquired = 129,
    OutFullAnchorExpected = 130,
    OutOutboundCallStart = 131,
    OutToneAckPlausible = 133,      // u8 isToneBurstAckCandidatePlausible's answer
    OutSessionCallsigns = 132,      // u32 local_hash, u32 peer_hash (callsigns: the config records them)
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
// FILE_START's flags and size with its CRC32 zeroed and the filename masked to 'f', FILE_DATA's
// transfer and offset, OBJECT_RESUME's header); the frame CRC is recomputed. A frame that is not a valid v2 DATA frame is
// returned unchanged (control frames carry no user content). Stateless: a continuation fragment
// whose first byte happens to read as a payload type keeps that type's few header bytes.
Bytes redactDataFrame(const Bytes& frame);
// A buffer the modem handed the engine: exactly one valid v2 control or CONNECT frame is kept, one
// valid v2 DATA frame goes through redactDataFrame, and anything else (a compact session frame,
// whose content its structure cannot tell apart, or frames run together) is zeroed, its length
// kept. Zeros hold no v2 magic, so the engine reads them as it read the original: no frame.
Bytes redactRxBytes(const Bytes& data);

// A Tick record's body: the run's tick count, then each tick's elapsed_ms, LEB128 (a GUI tick of
// ~16 ms is one byte; its interval jitters, so runs of one value would not coalesce).
Bytes encodeTickRun(const std::vector<uint32_t>& elapsed_ms);
bool decodeTickRun(const Bytes& body, std::vector<uint32_t>& elapsed_ms);

// The tap's end of a trace: stamps each record with the engine's tick clock (the sum of the
// elapsed_ms the engine was ticked with) and hands it to the sink. The ticks between two records
// are one Tick record, stamped at the run's first tick. Thread-safe: the engine records under its
// own mutex, and its few lock-free entry points through this one.
class EngineTap {
public:
    using Sink = std::function<void(uint64_t t_ms, Kind kind, const Bytes& body)>;
    explicit EngineTap(Sink sink) : sink_(std::move(sink)) {}
    ~EngineTap() { flush(); }
    EngineTap(const EngineTap&) = delete;
    EngineTap& operator=(const EngineTap&) = delete;

    void record(Kind kind, const Bytes& body);
    void tick(uint32_t elapsed_ms);
    void flush();  // the pending tick run (call before closing the sink)

private:
    void flushRunLocked();
    std::mutex mutex_;
    Sink sink_;
    uint64_t clock_ms_ = 0;
    uint64_t run_start_ms_ = 0;
    std::vector<uint32_t> run_;  // the pending run's elapsed_ms values
};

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
