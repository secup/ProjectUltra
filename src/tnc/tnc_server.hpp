#pragma once

#include "socket_compat.hpp"
#include "tnc_session.hpp"

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace ultra::tnc {

struct TNCServerConfig {
    uint16_t cmd_port = 8300;
    uint16_t data_port = 8301;
    std::string bind_address = "127.0.0.1";
    uint32_t iamalive_interval_ms = 60000;
    uint32_t buffer_rate_limit_ms = 1000;
};

class TNCServer {
public:
    explicit TNCServer(ModemAdapter& modem, TNCServerConfig config = {});
    ~TNCServer();

    TNCServer(const TNCServer&) = delete;
    TNCServer& operator=(const TNCServer&) = delete;

    bool start();
    void stop();

    bool isRunning() const;
    uint16_t getCmdPort() const;
    uint16_t getDataPort() const;
    const TNCSession& getSession() const;

    void postModemConnected(const std::string& src, const std::string& dst, int bw);
    void postModemDisconnected();
    void postModemPTT(bool on);
    void postModemDataReceived(std::vector<uint8_t> bytes);
    void postModemBufferLevel(int bytes);
    void postModemSNR(float db);
    void postModemBitrate(int bps);
    void postModemIncomingCall(std::string peer);
    void postModemNotice(std::string line);
    void postModemMonitor(std::string line);

    // A second host at the TNC's own terminal (ultra_tnc --console). postHostLine() runs one
    // command line (no CR) in the session exactly as if the command-port host had sent it;
    // thread-safe, executed on the reactor thread. The line observer sees every line the TNC
    // writes to its command-port host (whether or not one is connected); the host observer hears
    // a TCP host attach (true) or leave (false) - each resets the session - and, on leave, returns
    // the lines that restore the console's own settings in the fresh session. Set both before
    // start(); both run on the reactor thread.
    using LineObserver = std::function<void(std::string_view line)>;
    using HostObserver = std::function<std::vector<std::string>(bool host_attached)>;
    void postHostLine(std::string line);
    void setLineObserver(LineObserver observer);
    void setHostObserver(HostObserver observer);

private:
    enum class PollTarget : uint8_t {
        CmdListener,
        DataListener,
        CmdClient,
        DataClient,
        Wakeup
    };

    void reactorLoop();

    void onCmdListenerReady();
    void onDataListenerReady();
    void onCmdClientReady();
    void onDataClientReady(bool hangup = false);
    void onTimerTick(uint32_t elapsed_ms);

    void evictCmdClient(bool host_left = true);
    void evictDataClient();
    void emitToCmdClient(std::string_view line);
    void emitToDataClient(const std::vector<uint8_t>& bytes);

    bool openListeners();
    bool openWakeupPipe();
    void closeServerFds();
    void resetSession();

    void enqueueModemEvent(TNCEvent event);
    void wakeReactor();
    void drainWakeupPipe();
    void drainModemQueue();
    void dispatchModemEvent(const TNCEvent& event);

    void processControlBytes(const uint8_t* bytes, size_t size);
    void flushAllOutputs();
    bool flushClientOutput(socket_t fd, std::vector<uint8_t>& buffer);

    ModemAdapter& modem_;
    TNCServerConfig config_;
    std::unique_ptr<TNCSession> session_;

    std::thread reactor_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<uint16_t> bound_cmd_port_{0};
    std::atomic<uint16_t> bound_data_port_{0};
    std::mutex lifecycle_mutex_;

    socket_t cmd_listener_fd_ = kInvalidSocket;
    socket_t data_listener_fd_ = kInvalidSocket;
    socket_t cmd_client_fd_ = kInvalidSocket;
    socket_t data_client_fd_ = kInvalidSocket;
    socket_t wakeup_read_fd_ = kInvalidSocket;
    // Written to by wakeReactor on any thread that posts (a decode thread's modem event, the main
    // loop), closed by the reactor as it exits: this orders the two (BUG-TNC-SHUTDOWN-ORDER).
    std::mutex wakeup_write_mutex_;
    socket_t wakeup_write_fd_ = kInvalidSocket;

    std::string cmd_line_buffer_;
    bool cmd_line_overflow_ = false;  // the current line passed kMaxControlLine: discard to its CR
    std::vector<uint8_t> cmd_tx_buffer_;
    std::vector<uint8_t> data_tx_buffer_;

    std::mutex queue_mutex_;
    std::deque<TNCEvent> modem_events_;
    std::deque<std::string> host_lines_;  // postHostLine, guarded by queue_mutex_
    LineObserver line_observer_;
    HostObserver host_observer_;

    uint32_t real_tick_accum_ms_ = 0;
    uint32_t iamalive_override_accum_ms_ = 0;
    uint32_t buffer_override_accum_ms_ = 0;
};

} // namespace ultra::tnc
