#pragma once

#include "tnc_events.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace ultra::tnc {

// Snapshot of modem-side counters and current PHY config, returned by
// ModemAdapter::getStats(). Surfaced to operators via the STATS command.
// Keep this lean; deeper instrumentation belongs in cli_simulator's exit
// summary, not the live TNC API.
struct ModemStats {
    int frames_sent = 0;
    int frames_received = 0;
    int retransmissions = 0;
    int timeouts = 0;
    int failed = 0;             // exceeded max retries
    int out_of_order = 0;
    std::string code_rate;      // e.g. "R1_2", "AUTO"
    std::string modulation;     // e.g. "DQPSK"
    std::string waveform;       // e.g. "OFDM_CHIRP", "MC_DPSK"
    int snr_db = 0;
    std::string snr_source;      // e.g. "ofdm_broadband", "idle_in_band"
    int bitrate_bps = 0;
    int tx_backlog_bytes = 0;
};

class ModemAdapter {
public:
    virtual ~ModemAdapter() = default;

    virtual void setMyCall(const std::vector<std::string>& calls) = 0;
    virtual void setBandwidth(int hz) = 0;
    virtual void setListen(bool on) = 0;
    // LISTEN ASK: listen (answer probes) but park each call for the host, which answers it with
    // acceptCall() / rejectCall() (false: nothing parked, or the modem has no manual accept).
    virtual bool setListenAsk() { return false; }
    virtual bool acceptCall() { return false; }
    virtual bool rejectCall() { return false; }
    virtual void startConnect(const std::string& src, const std::string& dst) = 0;
    virtual void disconnect() = 0;
    virtual void abort() = 0;
    // DISCONNECT while calling: unkey and end the call at once, but unlike abort() leave the target
    // one DISCONNECT when a CONNECT already went out (INV-CALL-CANCEL-001). Default for fakes: abort().
    virtual void cancelCall() { abort(); }
    // Returns true if the bytes were accepted into the engine's TX
    // pipeline. False means the engine refused (queue full, not in
    // CONNECTED, etc.); the caller should keep its staging buffer and
    // retry on the next quiet period rather than dropping the bytes.
    virtual bool sendBinary(const std::vector<uint8_t>& bytes) = 0;

    // Send a staged payload as a modem FILE TRANSFER (the burst-file path with the
    // BURST_HEADER descriptor + deep interleave). The TNC accumulates the client's
    // data-port stream and flushes it as one transport unit through here, so a bulk
    // transfer rides the same efficient path the GUI's sendFile() uses. Returns true if
    // accepted (same retry semantics as sendBinary).
    virtual bool sendFile(const std::string& path) = 0;

    // ProjectUltra TNC extensions. SENDMSG: one text message on the GUI's message path; returns its
    // id (> 0) for the MSG DELIVERED / MSG FAILED notice, 0 when refused. SENDFILE: a named file on
    // the GUI's file path; the far TNC saves it and reports FILE RECEIVED. Defaults: unsupported.
    virtual int sendMessage(const std::string& text) { (void)text; return 0; }
    virtual bool sendNamedFile(const std::string& path) { (void)path; return false; }
    // MONITOR ON|OFF (ProjectUltra extension): listen to every station on the frequency, decode what
    // they send, answer nothing and never transmit. False: refused (a session or call in progress,
    // or the modem has no monitor). Default: unsupported.
    virtual bool setMonitor(bool on) { (void)on; return false; }
    // MONITOR SAVE <dir>|OFF (ProjectUltra extension): each intercepted file whose CRC32 matches
    // its sender's is written to `dir` (created if missing; "" = OFF) under a name the monitor
    // builds, never the one off the air (INV-MONITOR-INTERCEPT-001). False: refused. Default:
    // unsupported.
    virtual bool setMonitorSaveDirectory(const std::string& dir) { (void)dir; return false; }

    virtual int getTxBackloggBytes() const = 0;
    virtual int getCurrentSNR_db() const = 0;
    virtual int getCurrentBitrate_bps() const = 0;
    virtual State getState() const { return State::IDLE; }
    virtual ModemStats getStats() const { return {}; }
};

} // namespace ultra::tnc
