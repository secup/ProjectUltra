#pragma once

#include "modem_adapter.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <deque>
#include <vector>

namespace ultra::tnc {

class TNCSession {
public:
    using EmitFn = std::function<void(std::string_view line)>;
    using DataOutFn = std::function<void(const std::vector<uint8_t>&)>;
    using WarnFn = std::function<void(std::string_view line)>;

    TNCSession(ModemAdapter& modem, EmitFn cmd_emit, DataOutFn data_out);

    bool handleControlLine(std::string_view line);
    void handleDataBytes(const std::vector<uint8_t>& bytes);
    // The station's own bandwidth: a session starts at it, and a host's BWxxx ends with the host.
    static constexpr int kDefaultBandwidthHz = 2300;
    // False while a connected session's staging buffer is at its ceiling: the server stops reading
    // the data socket, so TCP holds the host's writer until the modem drains it.
    size_t stagedDataBytes() const { return data_tx_buffer_.size(); }
    // Where bulk units are staged (default: the system temp directory). Tests point it at a
    // directory that cannot be written to inject a staging failure.
    void setTxStagingDirForTesting(std::string dir) { tx_staging_dir_ = std::move(dir); }
    bool acceptsDataBytes() const {
        return state_ != State::CONNECTED || data_tx_buffer_.size() < kDataTxFlushSizeBytes;
    }

    void onModemConnected(const std::string& src, const std::string& dst, int bw);
    void onModemDisconnected();
    void onModemPTT(bool on);
    void onModemDataReceived(const std::vector<uint8_t>& bytes);
    void onModemBufferLevel(int bytes);
    void onModemSNR(float db);
    void onModemBitrate(int bps);
    void onModemIncomingCall(const std::string& peer);
    void onModemNotice(const std::string& line);
    // A MONITOR line (TNC extension): written to the host only while it has MONITOR ON.
    void onModemMonitor(const std::string& line);

    void tick(uint32_t elapsed_ms);

    State getState() const { return state_; }
    const std::string& getMyCall() const { return mycall_; }
    bool monitoring() const { return monitor_on_; }

    // Pure encoder for the on-wire payload framing. Picks compression
    // when it actually saves bytes after the 1-byte marker overhead
    // and falls back to raw otherwise. Static and side-effect free so
    // tests can probe each branch (raw, compressible, uncompressible,
    // below-threshold, compression-disabled) without spinning up a
    // full session. Returns wire bytes ready for ModemAdapter::sendBinary.
    static std::vector<uint8_t> encodePayloadForWire(
        const std::vector<uint8_t>& payload, bool compression_enabled);

    // Where the warning for an accepted command that has no effect goes (warnInertCommand).
    // Default: the log (LOG_WARN, category TNC). Tests capture it here.
    void setWarningSinkForTesting(WarnFn sink) { warn_ = std::move(sink); }

private:
    ModemAdapter& modem_;
    EmitFn cmd_emit_;
    DataOutFn data_out_;
    WarnFn warn_;

    State state_ = State::IDLE;
    std::string mycall_;
    std::vector<std::string> secondary_calls_;
    int bandwidth_hz_ = kDefaultBandwidthHz;
    bool compression_enabled_ = false;
    bool pending_inbound_ = false;
    // The host's standing LISTEN ON (until LISTEN OFF). A session that ends returns to listening,
    // not READY, so a second call the modem accepts still reaches the host
    // (BUG-TNC-LISTEN-LOST-AFTER-SESSION).
    bool listen_enabled_ = false;
    // LISTEN ASK (with listen_enabled_): the modem parks each call and the host answers it. The call
    // offered with INCOMING and not yet answered (ACCEPT / REJECT) or withdrawn (CANCELINCOMING).
    bool listen_ask_ = false;
    std::string offered_call_;
    // MONITOR ON (TNC extension): the station hears every session on the frequency and reports it
    // (MONITOR lines), answers nothing and never transmits; LISTEN ON/ASK/CQ and CONNECT are refused
    // until MONITOR OFF, which restores the standing LISTEN.
    bool monitor_on_ = false;
    uint32_t iamalive_timer_ms_ = 0;
    int last_buffer_level_ = -1;
    uint32_t last_buffer_emit_ms_ = 0;
    int pending_buffer_level_ = -1;
    float last_snr_db_ = 0.0f;
    int last_bitrate_bps_ = 0;

    // TCP→modem batching: TCP delivers user data in many small chunks,
    // but Connection::sendPayload() replaces (not appends to) its pending
    // fragment queue on every call. Calling sendBinary() per TCP chunk
    // therefore strands fragments mid-transfer. Accumulate bytes in a
    // local buffer and flush via one sendBinary() call after a brief
    // quiet period — same shape cli_simulator uses, which Connection
    // handles correctly.
    std::vector<uint8_t> data_tx_buffer_;
    uint32_t data_tx_quiet_ms_ = 0;
    // Units handed to the modem and not yet delivered, oldest first: the host's bytes in each and
    // the wire bytes the modem counts (a 1-byte raw/deflate marker, or the compressed body). The
    // modem delivers in order, so its backlog maps back to the host's bytes
    // (BUG-TNC-BUFFER-WIRE-BYTES: a 50-byte write reported BUFFER 51).
    struct TxUnit {
        size_t host_bytes = 0;
        size_t wire_bytes = 0;
    };
    std::deque<TxUnit> tx_units_;
    int hostBacklogFor(int modem_wire_backlog);
    // The staging buffer's ceiling: past it the server stops reading the data socket (acceptsDataBytes).
    static constexpr size_t kDataTxFlushSizeBytes = 64 * 1024;
    // Traffic-class boundary (PHY_ADAPTATION_DESIGN §3/§7). A flushed block at or below
    // this size is treated as INTERACTIVE (Winlink-B2F control exchange — banners,
    // proposals, FS answers — and short messages) and sent on the NON-BURST short-LDPC
    // (z=27) SelectiveRepeatARQ path with the ISS/IRS turn gate: low latency, survives by
    // brevity. A larger block is a BULK transfer and pays for the burst
    // file path. The burst path's group/anchor machinery is wrong for
    // tiny alternating messages (it can't re-acquire burst timing on every turn-flip).
    static constexpr size_t kInteractiveMaxBytes = 4096;
    // The accumulated buffer is flushed as ONE modem file-transfer unit (burst path),
    // staged to a temp file. Counter keeps each flush's temp name unique; the staged files are
    // cleaned up as tx_temp_paths_ below describes.
    uint64_t tx_file_counter_ = 0;
    // Staged units, oldest first. The modem reads a unit's file when its transfer STARTS, which can
    // be long after the flush (a unit queued behind the peer's DATA turn): deleting the previous
    // unit at the next flush loses it - "Queued file transfer failed to start", the 4096-byte half of
    // a 5000-byte write gone while BUFFER falls as if delivered (BUG-TNC-STAGED-UNIT-DELETED-EARLY).
    // The modem holds at most one transfer in flight and one queued; the last kKeptTxTempUnits
    // stay on disk, every one is removed when the session ends.
    std::deque<std::string> tx_temp_paths_;
    // Unique per TNCSession instance (random at construction): two TNCs with the same callsign on
    // one machine (two ports, a restart overlapping the old process, parallel test runs) would
    // otherwise share ultra_tnc_tx_<CALL>_<n>.bin and delete or OVERWRITE each other's staged units -
    // a unit the other instance rewrote before startSend read it would go out with the wrong bytes
    // and a CRC that matches them (BUG-TNC-TEMP-NAME-COLLISION).
    std::string tx_temp_token_;
    std::string tx_staging_dir_;  // empty: std::filesystem::temp_directory_path()
    static constexpr size_t kKeptTxTempUnits = 4;
    void cmdSendMsg(std::string_view args);
    void cmdSendFile(std::string_view args);
    void removeTxTempFiles();

    // ACCUMULATION. The VARA data port delivers the host's byte stream in many small
    // TCP writes; rather than shipping each as its own short frame, we accumulate and
    // flush larger units — a burst-worth (kBurstFlushTargetBytes) when the TX path is
    // free, or whatever remains once the host goes idle. We report HONEST BUFFER
    // throughout (the host's own VARA flow control then paces how far ahead it runs), so
    // this is protocol-AGNOSTIC: it works for any VARA-HF host, not just Winlink/PAT.
    // SIZE TARGET for the burst-flush: once the staging buffer reaches this AND the modem
    // TX path is free, ship it as one burst transport unit instead of waiting for the
    // idle gap. Tunable; ~4 KB ≈ a few burst groups.
    static constexpr size_t kBurstFlushTargetBytes = 4096;
    // ORDERING INVARIANT: a single continuous host send must traverse ONE transport. The
    // burst path (sendFile) and interactive path (sendBinary) are independent ARQ
    // mechanisms with no shared sequence space, so striping one byte stream across both
    // reassembles out of order → corruption. Once any chunk of the current feed has
    // bursted, force ALL remaining chunks onto the burst path. Reset per connection.
    bool bulk_burst_started_ = false;
    // ULTRA_TNC_FLUSH_LOG (diagnostic): log every flush size + route in the live path.
    bool flush_log_ = false;
    // Idle gap meaning "the host has paused" — flush whatever remains (the sub-target
    // tail of a send, or a short message).
    static constexpr uint32_t kDataTxBulkQuietMs = 1500;
    // A real VARA modem reports buffer state continuously. onModemBufferLevel emits on
    // enqueue/ACK events, but if the engine backlog sits unchanged for a long stretch
    // (e.g. a slow burst between group ACKs) no event fires; re-emit the current honest
    // level this often so a host's Flush() inactivity timer (VARA's is ~60 s) never
    // starves. 3x margin.
    static constexpr uint32_t kBufferKeepaliveMs = 20000;

    static std::pair<std::string, std::string> parseCommand(std::string_view line);

    void endSessionForHost();

    void emitOK();
    void emitWrong();
    void emitVersion();
    void emitConnected(const std::string& src, const std::string& dst, int bw);
    void emitDisconnected();
    void emitPtt(bool on);
    void emitBuffer(int bytes);
    void emitSN(float db);
    void emitBitrate(int bps);
    void emitIamalive();
    void emitPending();
    void emitCancelPending();
    void emitIncoming(const std::string& call);
    void emitCancelIncoming();
    void applyStandingListen();

    void cmdMyCall(std::string_view args);
    void cmdBandwidth(int hz);
    void cmdListen(std::string_view args);
    void cmdMonitor(std::string_view args);
    void cmdAccept();
    void cmdReject();
    void cmdConnect(std::string_view args);
    void cmdDisconnect();
    void cmdAbort();
    void cmdCompression(std::string_view args);
    void cmdChat(std::string_view args);
    void cmdCwid(std::string_view args);
    void cmdVersion(std::string_view args);
    void cmdBuffer(std::string_view args);
    void cmdSn(std::string_view args);
    void cmdBitrate(std::string_view args);
    void cmdPublic(std::string_view args);
    void cmdP2P(std::string_view args);
    void cmdWinlink(std::string_view args);
    void cmdIgnoreKissDcd(std::string_view args);
    void cmdIntegerNoop(std::string_view command, std::string_view args);
    // An accepted command that changes nothing here (CHAT, CWID, PUBLIC, P2P, WINLINK,
    // IGNOREKISSDCD, RETRIES, CALLINT): the host still gets OK - mail clients send them at
    // startup - and the operator gets one warning line saying it had no effect.
    void warnInertCommand(std::string_view command, std::string_view reason);
    void cmdStats(std::string_view args);

    void flushDataTxBuffer();
};

} // namespace ultra::tnc
