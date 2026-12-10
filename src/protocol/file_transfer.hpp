#pragma once

#include "ultra/types.hpp"
#include <deque>
#include <functional>
#include <string>
#include <utility>
#include <map>
#include <cstdint>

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
    if (payload.size() >= 6 && payload[0] == static_cast<uint8_t>(PayloadType::FILE_START)) {
        return payload[2];  // type, flags, id
    }
    if (payload.size() >= 5 && payload[0] == static_cast<uint8_t>(PayloadType::FILE_DATA)) {
        return payload[1];  // type, id
    }
    return 0;
}

// File transfer flags (in FILE_START payload)
namespace FileFlags {
    constexpr uint8_t NONE       = 0x00;
    constexpr uint8_t COMPRESSED = 0x01;  // File data is deflate-compressed
}

// The CRC32 FILE_START carries for the ORIGINAL file (before any compression): IEEE 802.3, reflected
// polynomial 0xEDB88320, initial value and final XOR 0xFFFFFFFF ("123456789" -> 0xCBF43926). One
// function for the sender, the station's receive and the monitor's interception (monitor_traffic.hpp).
uint32_t fileCrc32(const uint8_t* data, size_t len);
inline uint32_t fileCrc32(const Bytes& bytes) { return fileCrc32(bytes.data(), bytes.size()); }

// File transfer progress information
struct FileTransferProgress {
    std::string filename;
    uint32_t total_bytes = 0;
    uint32_t transferred_bytes = 0;   // RX: contiguous bytes safely assembled to file
    uint32_t received_bytes = 0;      // RX: ALL unique bytes received incl. out-of-order
                                      //     (SR-ARQ buffered, awaiting an earlier gap to fill).
                                      //     TX: == transferred_bytes.
    bool is_sending = false;

    // Contiguous (file-safe) progress — what is actually written/assembled in order.
    float percentage() const {
        return total_bytes > 0 ? (100.0f * transferred_bytes / total_bytes) : 0.0f;
    }
    // True received progress — contiguous + out-of-order buffered. >= percentage();
    // the gap between them is the SR-ARQ recovery currently in flight.
    float receivedPercentage() const {
        return total_bytes > 0 ? (100.0f * received_bytes / total_bytes) : 0.0f;
    }
};

// File transfer state
enum class FileTransferState {
    IDLE,
    SENDING,
    RECEIVING,
    COMPLETE,
    ERROR
};

/**
 * FileTransferController
 *
 * Handles chunking files for transmission and reassembling received chunks.
 * Integrates with the ARQ layer for reliable delivery.
 *
 * TX Flow:
 *   1. Call startSend(filepath) to begin
 *   2. Call getNextChunk() to get each payload (includes type byte)
 *   3. Call onChunkAcked() when ARQ confirms delivery
 *   4. Repeat until hasMoreChunks() returns false
 *
 * RX Flow:
 *   1. Call processPayload() for each received DATA frame
 *   2. Returns true if it was a file transfer frame
 *   3. On completion, on_received_ callback is invoked
 */
class FileTransferController {
public:
    // Default max data per chunk (256 - 1 type - 4 offset - 1 safety margin)
    // For OFDM fixed frames, call setMaxChunkPayload() to match frame capacity
    static constexpr size_t DEFAULT_CHUNK_SIZE = 250;
    static constexpr size_t FILE_DATA_OVERHEAD = 5;  // TYPE(1) + OFFSET(4)
    static constexpr size_t FILE_START_FIXED_OVERHEAD = 10;  // TYPE+FLAGS+SIZE+CRC
    // FILE_START has no explicit filename length; at least one filename byte is
    // required because the receiver rejects payloads shorter than 11 bytes.
    static constexpr size_t MIN_FILE_START_PAYLOAD = FILE_START_FIXED_OVERHEAD + 1;
    // FILE_DATA staged ahead of its FILE_START (rx_prestart_chunks_), at most: past it the receiver
    // stops staging and the connection NACKs. Public: the monitor stages by the same bound.
    static constexpr size_t MAX_PRESTART_STAGE_BYTES = 256u * 1024u;

    // Callbacks
    using ProgressCallback = std::function<void(const FileTransferProgress&)>;
    using ReceivedCallback = std::function<void(const std::string& path, bool success,
                                                const std::string& error)>;
    using SentCallback = std::function<void(bool success, const std::string& error)>;

    FileTransferController() = default;
    ~FileTransferController();

    // Set max payload per ARQ frame (call before startSend).
    // Chunk data size = max_payload - FILE_DATA_OVERHEAD (5 bytes for type+offset)
    void setMaxChunkPayload(size_t max_payload) {
        max_chunk_payload_ = max_payload;
        if (max_payload > FILE_DATA_OVERHEAD) {
            chunk_size_ = max_payload - FILE_DATA_OVERHEAD;
        }
    }

    // --- TX Side ---

    // Start sending a file. Returns false if busy or file not found.
    bool startSend(const std::string& filepath);

    // Get the next chunk payload (includes type byte).
    // Returns empty if nothing to send.
    Bytes getNextChunk();

    // Check if there are more chunks to send
    bool hasMoreChunks() const;

    // Check if there are chunks sent but not yet ACKed
    bool hasPendingChunks() const { return chunks_sent_ > chunks_acked_; }
    uint32_t pendingChunkCount() const {
        return chunks_sent_ > chunks_acked_ ? chunks_sent_ - chunks_acked_ : 0;
    }
    size_t remainingTxBytes() const {
        if (state_ != FileTransferState::SENDING || tx_offset_ >= tx_data_.size()) {
            return 0;
        }
        return tx_data_.size() - tx_offset_;
    }

    // Rewind queued-but-unACKed chunks so ARQ can re-emit them after it drops
    // in-flight frames, for example across a fixed-frame code-rate change.
    // Call before changing max chunk payload so the old chunk size is used to
    // find the first unACKed byte offset.
    void requeuePendingChunks();

    // Called when the current chunk is ACKed
    void onChunkAcked();

    // Called when send fails (max retries exceeded)
    void onSendFailed();

    // --- RX Side ---

    // Process received DATA payload (already stripped of frame header).
    // Returns true if this was a file transfer frame (vs text message).
    // more_data indicates if MORE_DATA flag was set on the frame.
    // in_order: the frame came in the ARQ's in-order delivery. A below-window salvage
    // (SelectiveRepeatARQ::salvageBelowWindowFileFrame) passes false: such a FILE_START never opens
    // or switches a receive (INV-FILE-START-ORDER-001).
    bool processPayload(const Bytes& payload, bool more_data, bool in_order = true);
    // The peer ended the transfer being received without telling us (its FILE_CANCEL lost):
    // report it "Transfer cancelled", record it finished (its late frames dropped, its START never
    // reopens), keep what is staged for the next one. No-op unless RECEIVING.
    // INV-FILE-START-ORDER-001, BUG-FILE-LOST-CANCEL-RECEIVER-STUCK.
    void abandonReceive() {
        if (state_ == FileTransferState::RECEIVING) abandonRxForNewerTransfer();
    }

    // Set directory for received files
    void setReceiveDirectory(const std::string& dir);

    // --- State ---

    FileTransferState getState() const { return state_; }
    // Bytes the receive holds (assembled, buffered ahead of a gap, staged before FILE_START):
    // bounded by the declared size (<= kFileTransferMaxBytes) plus the staging's slack
    // (INV-OFFAIR-001; the off-air robustness test checks it under hostile frames).
    size_t rxHeldBytes() const {
        size_t staged = 0;
        for (const auto& kv : rx_prestart_chunks_) staged += kv.second.size();
        return rx_data_.size() + rx_pending_bytes_ + staged;
    }
    FileTransferProgress getProgress() const;
    bool isBusy() const;
    // The transfer in flight (sent or received), 0 when none or an older sender's.
    uint8_t activeTransferId() const {
        return state_ == FileTransferState::SENDING     ? tx_transfer_id_
               : state_ == FileTransferState::RECEIVING ? rx_transfer_id_
                                                        : 0;
    }

    // True when decoded FILE_DATA was safely STAGED ahead of FILE_START (and within
    // bounds). The connection may then ACK those frames instead of NACKing the whole
    // burst — staging guarantees they survive until FILE_START drains them, so we are
    // never ACKing data that gets silently dropped.
    bool hasHealthyStagedData() const {
        return !rx_prestart_chunks_.empty() && !rx_prestart_overflow_;
    }

    // Cancel current transfer
    void cancel(const std::string& error = "Transfer cancelled");

    // A new session: the peer's transfer identities start over (a new peer, or the same peer's
    // new session), so the finished-transfer memory and any staged chunks are dropped.
    void beginSession();

    // --- Callbacks ---

    void setProgressCallback(ProgressCallback cb) { on_progress_ = cb; }
    void setReceivedCallback(ReceivedCallback cb) { on_received_ = cb; }
    void setSentCallback(SentCallback cb) { on_sent_ = cb; }


    // COMPLETION GATE: chunk-count completion can declare a false
    // "Transfer complete" (sender idle, receiver stranded with holes) because
    // counts drift across re-encodes; the
    // ground truth is the ARQ: NOTHING in flight. The host injects the gate;
    // completion defers until it returns true and is re-checked via
    // maybeCompleteSend() on ack/base-advance events.
    void setCompletionGate(std::function<bool()> gate) {
        completion_gate_ = std::move(gate);
    }
    void maybeCompleteSend();

private:
    FileTransferState state_ = FileTransferState::IDLE;
    size_t chunk_size_ = DEFAULT_CHUNK_SIZE;
    // Keep the physical payload bound separately from FILE_DATA's usable bytes.
    // A profile may carry FILE_DATA (>=6 B) yet be too small for FILE_START (<11 B).
    // Recording it lets startSend fail cleanly without disabling an already-started
    // transfer that later moves to a small but still usable FILE_DATA geometry.
    size_t max_chunk_payload_ = DEFAULT_CHUNK_SIZE + FILE_DATA_OVERHEAD;
    std::function<bool()> completion_gate_;  // ARQ-idle required

    // TX state
    std::string tx_filepath_;
    std::string tx_filename_;  // Just the filename, no path
    Bytes tx_data_;            // File data (possibly compressed)
    uint32_t tx_original_size_ = 0;  // Original uncompressed size
    uint32_t tx_crc_ = 0;      // CRC32 of original file
    uint32_t tx_offset_ = 0;   // Current offset in tx_data_
    uint8_t tx_flags_ = 0;     // FileFlags
    uint8_t tx_transfer_id_ = 0;       // this transfer's identity (1..255)
    uint8_t next_tx_transfer_id_ = 1;
    bool tx_metadata_sent_ = false;
    uint32_t chunks_sent_ = 0;      // Chunks queued to ARQ (for window tracking)
    uint32_t chunks_acked_ = 0;     // Chunks confirmed by ARQ

    // Send-order ledger of chunks handed to the ARQ and not yet retired.
    // ARQ retirement (onChunkAcked) happens strictly in send order (TX-base
    // advance), so front() is always the oldest un-retired chunk and
    // requeuePendingChunks() can resume exactly at front().offset. chunk_size_
    // changes on every mid-stream rate/mod move, so the acked-chunk history is
    // heterogeneous — any count*chunk_size_ reconstruction of the resume offset
    // is wrong once the size has ever changed (it skipped 10 KB forward on the
    // Moderate@20 ladder cell).
    struct PendingTxChunk {
        uint32_t offset = 0;
        bool metadata = false;  // FILE_START: requeue rebuilds from scratch
    };
    std::deque<PendingTxChunk> tx_pending_ledger_;

    // RX state
    std::string rx_dir_ = ".";
    std::string rx_filepath_;
    std::string rx_filename_;
    Bytes rx_data_;            // Accumulated data (possibly compressed)
    uint32_t rx_expected_size_ = 0;  // Original uncompressed size
    uint32_t rx_expected_crc_ = 0;
    uint8_t rx_flags_ = 0;     // FileFlags from FILE_START
    bool rx_final_chunk_seen_ = false;
    std::map<uint32_t, Bytes> rx_pending_chunks_;  // Out-of-order chunks buffered by offset
    size_t rx_pending_bytes_ = 0;  // their bytes (bounded: the file's size + the staging slack)

    // FILE_DATA decoded BEFORE FILE_START established RECEIVING. The BURST_HEADER has
    // already announced an inbound bulk burst, and every FILE_DATA frame carries its
    // own ABSOLUTE byte offset + length, so we STAGE these (keyed by offset) instead
    // of dropping them, then DRAIN them when FILE_START arrives — saving a re-send of
    // frames that already decoded. ADAPTIVE BY CONSTRUCTION: the staging is purely
    // offset/length based and reads NOTHING from the BURST_HEADER (not group size, cw,
    // mod, rate, or Z), so it stays correct if the descriptor changes between/within
    // bursts (e.g. adaptive rate). Bounded: on overflow we stop staging and the
    // connection falls back to NACK, so we never ACK data we cannot retain.
    std::map<uint32_t, Bytes> rx_prestart_chunks_;
    uint8_t rx_prestart_id_ = 0;   // identity of the staged chunks' transfer
    uint8_t rx_transfer_id_ = 0;   // identity of the transfer being received
    // Identities of the transfers this session finished (success or failure), newest last: their
    // late frames are duplicates. Eight is far more than can be in flight (one transfer at a time).
    std::deque<uint8_t> rx_finished_ids_;
    static constexpr size_t kFinishedIdMemory = 8;
    bool rxTransferFinished(uint8_t id) const;
    void noteRxTransferFinished(uint8_t id);
    bool rx_prestart_final_seen_ = false;
    bool rx_prestart_overflow_ = false;

    // Callbacks
    ProgressCallback on_progress_;
    ReceivedCallback on_received_;
    SentCallback on_sent_;

    // Helpers
    Bytes buildMetadataPayload();
    Bytes buildDataPayload();
    bool processFileStart(const Bytes& payload, bool in_order);
    void abandonRxForNewerTransfer();
    bool processFileData(const Bytes& payload, bool more_data);
    void drainPendingChunks();  // overlap-aware: covered entries drop, straddlers tail-append
    void checkAndFinalizeReceive();  // CRC-check + write + callback once data is complete
    void resetTxState();
    void resetRxState();
    void notifyProgress();

    // Extract just the filename from a path
    static std::string extractFilename(const std::string& path);
};

} // namespace protocol
} // namespace ultra
