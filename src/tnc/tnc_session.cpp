#include "tnc/tnc_session.hpp"

#include "protocol/compression.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/version.hpp"

#include <algorithm>
#include <random>
#include <charconv>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <system_error>
#include <string>
#include <string_view>

namespace ultra::tnc {
namespace {

constexpr uint32_t kIAmAliveIntervalMs = 60000;
constexpr uint32_t kBufferEmitIntervalMs = 1000;

// Single-byte wire-format header on the modem-side payload to signal
// compression. Stripped on RX, transparent to the data-port client.
// Both peers must run a compression-aware ultra_tnc; pre-compression
// builds will see the marker as part of the data (incompatible).
constexpr uint8_t kPayloadMarkerRaw = 0x00;
constexpr uint8_t kPayloadMarkerDeflate = 0x01;

std::string toUpper(std::string_view value) {
    std::string out;
    out.reserve(value.size());
    for (char ch : value) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
    }
    return out;
}

bool isSpace(char ch) {
    return std::isspace(static_cast<unsigned char>(ch)) != 0;
}

std::string_view trimView(std::string_view value) {
    while (!value.empty() && isSpace(value.front())) {
        value.remove_prefix(1);
    }
    while (!value.empty() && isSpace(value.back())) {
        value.remove_suffix(1);
    }
    return value;
}

std::vector<std::string> splitWhitespace(std::string_view value) {
    std::vector<std::string> tokens;
    value = trimView(value);
    while (!value.empty()) {
        size_t end = 0;
        while (end < value.size() && !isSpace(value[end])) {
            ++end;
        }
        tokens.emplace_back(value.substr(0, end));
        value.remove_prefix(end);
        value = trimView(value);
    }
    return tokens;
}

bool parseNonNegativeInt(std::string_view value, int& out) {
    value = trimView(value);
    if (value.empty()) {
        return false;
    }

    int parsed = 0;
    const char* first = value.data();
    const char* last = value.data() + value.size();
    auto [ptr, ec] = std::from_chars(first, last, parsed);
    if (ec != std::errc{} || ptr != last || parsed < 0) {
        return false;
    }

    out = parsed;
    return true;
}

bool isValidCallsignToken(std::string_view raw) {
    if (raw.empty() || raw.size() > 15) {
        return false;
    }

    const size_t dash = raw.find('-');
    if (dash != std::string_view::npos && raw.find('-', dash + 1) != std::string_view::npos) {
        return false;
    }

    const std::string_view base = dash == std::string_view::npos ? raw : raw.substr(0, dash);
    if (base.size() < 3 || base.size() > 10) {
        return false;
    }
    // A portable or prefixed call carries '/' (VE3ABC/P, VE3/W1ABC): the wire's callsign alphabet
    // has it (packCallsign48, sanitizeCallsign), so the TNC takes it too - between two parts, never
    // at an end or doubled (BUG-TNC-PORTABLE-CALL-REFUSED).
    if (base.front() == '/' || base.back() == '/' || base.find("//") != std::string_view::npos) {
        return false;
    }
    for (char ch : base) {
        if (std::isalnum(static_cast<unsigned char>(ch)) == 0 && ch != '/') {
            return false;
        }
    }

    if (dash == std::string_view::npos) {
        return true;
    }

    const std::string_view ssid = raw.substr(dash + 1);
    if (ssid.empty() || ssid.size() > 2) {
        return false;
    }
    for (char ch : ssid) {
        if (std::isdigit(static_cast<unsigned char>(ch)) == 0) {
            return false;
        }
    }

    int ssid_value = 0;
    if (!parseNonNegativeInt(ssid, ssid_value)) {
        return false;
    }
    return ssid_value <= 15;
}

std::vector<std::string> parseCallsignList(std::string_view args) {
    auto tokens = splitWhitespace(args);
    for (std::string& token : tokens) {
        token = toUpper(token);
    }
    return tokens;
}

bool isReadyAfterDisconnect(const std::string& mycall) {
    return !mycall.empty();
}

std::string formatFloatOneDecimal(float value) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.1f", value);
    return std::string(buffer);
}

} // namespace

TNCSession::TNCSession(ModemAdapter& modem, EmitFn cmd_emit, DataOutFn data_out)
    : modem_(modem),
      cmd_emit_(std::move(cmd_emit)),
      data_out_(std::move(data_out)) {
    // Flush-batching: accumulate the host's data-port stream and flush at a burst-worth
    // (kBurstFlushTargetBytes) or when the host goes idle, so a multi-frame body ships as
    // fuller bursts instead of one tiny burst per host chunk. The BUFFER level is ALWAYS
    // reported HONESTLY (handleDataBytes -> onModemBufferLevel = true backlog).
    {
        std::random_device rd;
        const uint64_t token = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd());
        char buf[17];
        std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(token));
        tx_temp_token_ = buf;
    }
    flush_log_ = std::getenv("ULTRA_TNC_FLUSH_LOG") != nullptr;
}

bool TNCSession::handleControlLine(std::string_view line) {
    const bool has_cr_or_lf = line.find_first_of("\r\n") != std::string_view::npos;
    const std::string_view trimmed = trimView(line);

    if (trimmed.empty()) {
        if (has_cr_or_lf) {
            emitWrong();
        }
        return false;
    }

    if (has_cr_or_lf) {
        emitWrong();
        return false;
    }

    auto [command, args] = parseCommand(trimmed);
    if (command.empty()) {
        return false;
    }

    if (command == "MYCALL") {
        cmdMyCall(args);
    } else if (command == "LISTEN") {
        cmdListen(args);
    } else if (command == "MONITOR") {
        cmdMonitor(args);
    } else if (command == "ACCEPT" || command == "REJECT") {
        if (!trimView(args).empty()) {
            emitWrong();
        } else if (command == "ACCEPT") {
            cmdAccept();
        } else {
            cmdReject();
        }
    } else if (command == "CONNECT") {
        cmdConnect(args);
    } else if (command == "DISCONNECT") {
        if (!trimView(args).empty()) {
            emitWrong();
        } else {
            cmdDisconnect();
        }
    } else if (command == "ABORT") {
        if (!trimView(args).empty()) {
            emitWrong();
        } else {
            cmdAbort();
        }
    } else if (command == "COMPRESSION") {
        cmdCompression(args);
    } else if (command == "CHAT") {
        cmdChat(args);
    } else if (command == "SENDMSG") {
        cmdSendMsg(args);
    } else if (command == "SENDFILE") {
        cmdSendFile(args);
    } else if (command == "CWID") {
        cmdCwid(args);
    } else if (command == "VERSION") {
        cmdVersion(args);
    } else if (command == "BUFFER") {
        cmdBuffer(args);
    } else if (command == "SN") {
        cmdSn(args);
    } else if (command == "BITRATE") {
        cmdBitrate(args);
    } else if (command == "PUBLIC") {
        cmdPublic(args);
    } else if (command == "P2P") {
        cmdP2P(args);
    } else if (command == "WINLINK") {
        cmdWinlink(args);
    } else if (command == "IGNOREKISSDCD") {
        cmdIgnoreKissDcd(args);
    } else if (command == "RETRIES" || command == "CALLINT") {
        cmdIntegerNoop(args);
    } else if (command == "STATS") {
        cmdStats(args);
    } else if (command.rfind("BW", 0) == 0) {
        if (!trimView(args).empty()) {
            emitWrong();
            return true;
        }

        int hz = 0;
        const std::string_view value(command.data() + 2, command.size() - 2);
        if (!parseNonNegativeInt(value, hz) || (hz != 500 && hz != 2300 && hz != 2750)) {
            emitWrong();
            return true;
        }
        cmdBandwidth(hz);
    } else {
        emitWrong();
    }

    return true;
}

void TNCSession::handleDataBytes(const std::vector<uint8_t>& bytes) {
    if (state_ != State::CONNECTED || bytes.empty()) {
        return;
    }
    data_tx_buffer_.insert(data_tx_buffer_.end(), bytes.begin(), bytes.end());
    data_tx_quiet_ms_ = 0;
    const bool modem_ready = modem_.getTxBackloggBytes() == 0;
    // The staging buffer's bound is the data socket's backpressure (acceptsDataBytes), not a
    // flush: a flush while the modem is busy is refused, and at the ceiling one ran for every
    // chunk - the whole buffer compressed and staged to disk each time, quadratic in the host's
    // write (4 MiB: ~2 GB staged, 2.7 s of reactor; BUG-TNC-DATA-CEILING-UNBOUNDED).
    if (modem_ready && data_tx_buffer_.size() >= kBurstFlushTargetBytes) {
        // Accumulated a burst-worth and the TX path is free: ship it now as one burst
        // transport unit rather than waiting for the idle timer. The next chunk
        // accumulates while this one transmits.
        flushDataTxBuffer();
    }
    // HONEST BUFFER (VARA-HF spec: "BUFFER <bytes> ... Sent when VARA adds data to
    // queue"). Report the TRUE transmit-queue depth — bytes the host has handed us that
    // are not yet ACKed away (our staging buffer + the engine's unacked backlog). ANY
    // conformant host paces itself on this; its own flow control bounds how far ahead it
    // runs, so we never under-report to coax more data out of it (which would both lie
    // about queue depth and be a host-specific hack).
    onModemBufferLevel(modem_.getTxBackloggBytes());
}

void TNCSession::onModemConnected(const std::string& src, const std::string& dst, int bw) {
    bulk_burst_started_ = false;  // fresh transport decision per connection
    offered_call_.clear();        // a session started: no call is offered any more
    if (state_ == State::LISTENING) {
        if (!pending_inbound_) {
            emitPending();
        }
        pending_inbound_ = false;
        state_ = State::CONNECTED;
        bandwidth_hz_ = bw;
        emitConnected(src, dst, bw);
        return;
    }

    if (state_ == State::CONNECTING) {
        pending_inbound_ = false;
        state_ = State::CONNECTED;
        bandwidth_hz_ = bw;
        emitConnected(src, dst, bw);
    }
}

void TNCSession::onModemDisconnected() {
    if (pending_inbound_ && state_ == State::LISTENING) {
        pending_inbound_ = false;
        emitCancelPending();
        return;
    }

    if (state_ == State::CONNECTED || state_ == State::CONNECTING || state_ == State::DISCONNECTING) {
        endSessionForHost();
    }
}

// The session is over for the host: drop what it queued, report the empty queue, and say
// DISCONNECTED once. Used when the modem reports the link down and when the host ends it itself
// (ABORT, DISCONNECT during call setup). Moving the state to READY first would leave the modem's
// later link-down nothing to report: the host would never get DISCONNECTED and its last BUFFER
// level would stay non-zero (BUG-TNC-ABORT-NO-DISCONNECTED).
void TNCSession::endSessionForHost() {
    pending_inbound_ = false;
    if (listen_enabled_ && isReadyAfterDisconnect(mycall_)) {
        // An outbound call turned the modem's acceptance off; a standing LISTEN ON / ASK resumes.
        applyStandingListen();
        state_ = State::LISTENING;
    } else {
        state_ = isReadyAfterDisconnect(mycall_) ? State::READY : State::IDLE;
    }
    data_tx_buffer_.clear();
    tx_units_.clear();
    removeTxTempFiles();
    data_tx_quiet_ms_ = 0;
    pending_buffer_level_ = -1;
    if (last_buffer_level_ > 0) {
        emitBuffer(0);
    }
    emitDisconnected();
}

void TNCSession::onModemPTT(bool on) {
    emitPtt(on);
}

void TNCSession::onModemDataReceived(const std::vector<uint8_t>& bytes) {
    if (state_ != State::CONNECTED || bytes.empty() || !data_out_) {
        return;
    }

    const uint8_t marker = bytes.front();
    if (marker == kPayloadMarkerDeflate) {
        std::vector<uint8_t> compressed(bytes.begin() + 1, bytes.end());
        if (auto decompressed = ultra::protocol::Compression::decompress(compressed)) {
            data_out_(*decompressed);
        }
        // Decompression failure is silently dropped — the peer claimed
        // deflate but produced bytes we can't decode. Don't forward
        // garbage to the data-port client.
        return;
    }
    if (marker == kPayloadMarkerRaw) {
        std::vector<uint8_t> payload(bytes.begin() + 1, bytes.end());
        data_out_(payload);
        return;
    }

    // Unknown marker — most likely a peer running a pre-compression build
    // of ultra_tnc that doesn't prepend a header. Pass the bytes through
    // unchanged so old/new combinations still mostly work, accepting that
    // the first byte will look anomalous to the data-port client.
    data_out_(bytes);
}

// The modem's backlog (wire bytes of the units it still holds, delivered in order) in the host's
// bytes: units entirely behind the backlog are delivered and retire; the oldest one still in flight
// counts its host bytes in proportion to what is left of it (at least 1 while anything is left);
// the newer ones count in full. 0 exactly when the modem's backlog is 0.
int TNCSession::hostBacklogFor(int modem_wire_backlog) {
    if (modem_wire_backlog <= 0) {
        tx_units_.clear();
        return 0;
    }
    size_t remaining = static_cast<size_t>(modem_wire_backlog);
    size_t total_wire = 0;
    for (const auto& u : tx_units_) total_wire += u.wire_bytes;
    // Data the modem holds that is not ours to map (should not happen): report it as it is.
    if (total_wire == 0 || remaining > total_wire) {
        return modem_wire_backlog;
    }
    while (!tx_units_.empty() && total_wire - tx_units_.front().wire_bytes >= remaining) {
        total_wire -= tx_units_.front().wire_bytes;
        tx_units_.pop_front();
    }
    size_t host = 0;
    for (size_t i = 0; i < tx_units_.size(); ++i) {
        const auto& u = tx_units_[i];
        if (i == 0) {
            const size_t left_wire = remaining - (total_wire - u.wire_bytes);
            const size_t share = u.wire_bytes > 0 ? (u.host_bytes * left_wire) / u.wire_bytes : 0;
            host += std::max<size_t>(1, share);
        } else {
            host += u.host_bytes;
        }
    }
    return static_cast<int>(std::min<size_t>(host, static_cast<size_t>(INT32_MAX)));
}

void TNCSession::onModemBufferLevel(int bytes) {
    bytes = hostBacklogFor(bytes);
    // HONEST queue depth (VARA-HF spec): the engine's unacked backlog
    // (getTxBacklogBytes already excludes ACKed ARQ slots, so it decrements on ACK as
    // the spec's "VARA removes acked bytes from queue" requires) PLUS our not-yet-
    // shipped staging buffer. data_tx_buffer_ holds bytes the host wrote that we have
    // not handed to the engine yet — they're in the queue, so an honest modem counts
    // them. The host's Flush() trusts BUFFER 0 to mean fully delivered; including the
    // staging bytes keeps us from signalling 0 while data is still unsent.
    bytes += static_cast<int>(data_tx_buffer_.size());

    if (bytes == last_buffer_level_ && pending_buffer_level_ < 0) {
        return;
    }

    // Pat's Flush() blocks on BUFFER 0; any delay there directly
    // delays the application releasing the connection. Zero-going
    // transitions skip the rate limit so Flush() unblocks ASAP.
    // Non-zero updates stay rate-limited so a long send doesn't
    // flood the cmd port with intermediate BUFFER N values.
    const bool first_emit = (last_buffer_level_ < 0);
    const bool cooldown_elapsed = (last_buffer_emit_ms_ >= kBufferEmitIntervalMs);
    if (first_emit || cooldown_elapsed || bytes == 0) {
        pending_buffer_level_ = -1;
        emitBuffer(bytes);
        return;
    }

    pending_buffer_level_ = bytes;
}

void TNCSession::onModemSNR(float db) {
    last_snr_db_ = db;
    // Every connected session reports its SNR, as it reports BITRATE: a host that never sends
    // CHAT ON (the mail client does not) heard no SN at all (BUG-TNC-SN-NEVER-POSTED). CHAT stays
    // a mode flag with no gate on SN.
    if (state_ == State::CONNECTED) {
        emitSN(db);
    }
}

void TNCSession::onModemBitrate(int bps) {
    last_bitrate_bps_ = bps;
    emitBitrate(bps);
}

// Notices and monitor lines carry text off the air (a message, a file name, a callsign): one
// command-port line each, escaped (a CR / LF in it would end the line and forge the next one, an
// ESC drive the host's terminal; INV-OFFAIR-001). Plain ASCII passes as it is.
void TNCSession::onModemNotice(const std::string& line) {
    if (cmd_emit_ && !line.empty()) {
        cmd_emit_(displaySafe(line) + "\r");
    }
}

void TNCSession::onModemMonitor(const std::string& line) {
    // A line queued just before MONITOR OFF arrives after it: the host asked for no more.
    if (monitor_on_ && cmd_emit_ && !line.empty()) {
        cmd_emit_(displaySafe(line) + "\r");
    }
}

// MONITOR ON|OFF (ProjectUltra extension). ON: the station stops taking calls and answering probes
// (a standing LISTEN is kept for later, an offered call is void) and reports what it hears as MONITOR
// lines; refused while a session or a call is in progress. OFF: back to the standing LISTEN.
// MONITOR SAVE <dir>|OFF: intercepted files whose CRC matches are written to <dir> (the rest of
// the line, spaces allowed; quotes around it are removed) - or no longer written. Any time, ON or
// OFF; a fresh host session starts with it off.
void TNCSession::cmdMonitor(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (!tokens.empty() && toUpper(tokens.front()) == "SAVE") {
        std::string_view rest = args;
        while (!rest.empty() && (rest.front() == ' ' || rest.front() == '\t')) rest.remove_prefix(1);
        rest.remove_prefix(4);  // SAVE
        while (!rest.empty() && (rest.front() == ' ' || rest.front() == '\t')) rest.remove_prefix(1);
        while (!rest.empty() && (rest.back() == ' ' || rest.back() == '\t' || rest.back() == '\r')) {
            rest.remove_suffix(1);
        }
        if (rest.size() >= 2 && rest.front() == '"' && rest.back() == '"') {
            rest = rest.substr(1, rest.size() - 2);
        }
        if (rest.empty()) {
            emitWrong();
            return;
        }
        const std::string dir = toUpper(std::string(rest)) == "OFF" ? std::string() : std::string(rest);
        if (!modem_.setMonitorSaveDirectory(dir)) {
            emitWrong();
            return;
        }
        emitOK();
        return;
    }
    if (tokens.size() != 1) {
        emitWrong();
        return;
    }
    const std::string mode = toUpper(tokens.front());
    if (mode != "ON" && mode != "OFF") {
        emitWrong();
        return;
    }
    if (state_ == State::CONNECTING || state_ == State::CONNECTED ||
        state_ == State::DISCONNECTING) {
        emitWrong();
        return;
    }
    if (mode == "ON") {
        if (!monitor_on_) {
            if (!modem_.setMonitor(true)) {
                emitWrong();
                return;
            }
            monitor_on_ = true;
            pending_inbound_ = false;
            if (state_ == State::LISTENING) state_ = State::READY;
        }
        emitOK();
        emitCancelIncoming();
        return;
    }
    if (monitor_on_) {
        modem_.setMonitor(false);
        monitor_on_ = false;
        if (listen_enabled_ && !mycall_.empty()) {
            applyStandingListen();
            state_ = State::LISTENING;
        }
    }
    emitOK();
}

// SENDMSG <text>: one text message on the GUI's message path (TNC extension). MSG QUEUED <id> now;
// MSG DELIVERED <id> or MSG FAILED <id> when the peer acknowledges it or the session ends.
void TNCSession::cmdSendMsg(std::string_view args) {
    if (state_ != State::CONNECTED || args.empty()) {
        emitWrong();
        return;
    }
    const int id = modem_.sendMessage(std::string(args));
    if (id <= 0) {
        emitWrong();
        return;
    }
    if (cmd_emit_) cmd_emit_("MSG QUEUED " + std::to_string(id) + "\r");
}

// SENDFILE <path>: a named file on the GUI's file path (TNC extension). FILE QUEUED <bytes> <name>
// now; FILE SENT <name> or FILE FAILED <name> later. The far TNC saves it and reports FILE RECEIVED.
void TNCSession::cmdSendFile(std::string_view args) {
    std::string path(args);
    if (path.size() >= 2 && path.front() == '"' && path.back() == '"') {
        path = path.substr(1, path.size() - 2);
    }
    std::error_code ec;
    const bool regular = !path.empty() && std::filesystem::is_regular_file(path, ec);
    const auto bytes = regular ? std::filesystem::file_size(path, ec) : 0;
    constexpr uintmax_t kMaxFileBytes = 0x00FFFFFFu;  // the file transfer's 24-bit size field
    if (state_ != State::CONNECTED || !regular || ec || bytes == 0 || bytes > kMaxFileBytes ||
        !modem_.sendNamedFile(path)) {
        emitWrong();
        return;
    }
    if (cmd_emit_) {
        cmd_emit_("FILE QUEUED " + std::to_string(bytes) + " " +
                  std::filesystem::path(path).filename().string() + "\r");
    }
}

void TNCSession::onModemIncomingCall(const std::string& peer) {
    if (peer.empty()) {
        // The modem withdrew its parked call (expired, answered, rejected, superseded).
        if (!offered_call_.empty()) {
            emitCancelIncoming();  // offered and never answered
        } else if (pending_inbound_ && state_ == State::LISTENING) {
            // Accepted, but its caller stopped calling before a CONNECT could be answered.
            pending_inbound_ = false;
            emitCancelPending();
        }
        return;
    }
    if (state_ == State::LISTENING && listen_ask_) {
        // LISTEN ASK: offer the call; the host answers ACCEPT or REJECT. One offer at a time.
        if (offered_call_.empty() && !pending_inbound_) {
            offered_call_ = peer;
            emitIncoming(peer);
        }
        return;
    }
    if (state_ == State::LISTENING && !pending_inbound_) {
        pending_inbound_ = true;
        emitPending();
    }
}

void TNCSession::tick(uint32_t elapsed_ms) {
    iamalive_timer_ms_ += elapsed_ms;
    while (iamalive_timer_ms_ >= kIAmAliveIntervalMs) {
        iamalive_timer_ms_ -= kIAmAliveIntervalMs;
        emitIamalive();
    }

    if (last_buffer_emit_ms_ <= std::numeric_limits<uint32_t>::max() - elapsed_ms) {
        last_buffer_emit_ms_ += elapsed_ms;
    } else {
        last_buffer_emit_ms_ = std::numeric_limits<uint32_t>::max();
    }

    if (pending_buffer_level_ >= 0 && last_buffer_emit_ms_ >= kBufferEmitIntervalMs &&
        pending_buffer_level_ != last_buffer_level_) {
        const int bytes = pending_buffer_level_;
        pending_buffer_level_ = -1;
        emitBuffer(bytes);
    }

    // BUFFER keepalive (bulk mode): while a transfer is pending (last reported
    // level > 0) but the backlog has been frozen long enough that no fresh
    // BUFFER update has gone out, re-emit the current level so Pat's Flush()
    // 60 s timer keeps resetting through burst-path group-ACK stalls. Without
    // this the burst delivers correctly but Pat aborts the exchange mid-send.
    if (state_ == State::CONNECTED && last_buffer_level_ > 0 &&
        last_buffer_emit_ms_ >= kBufferKeepaliveMs) {
        emitBuffer(last_buffer_level_);
    }

    if (state_ == State::CONNECTED && !data_tx_buffer_.empty()) {
        data_tx_quiet_ms_ += elapsed_ms;
        // Flush only when the modem TX path is free — a sendFile while the previous
        // burst is still transmitting fails ("file transfer in progress") and would
        // retry every tick, churning. Two triggers fire it: a burst-worth is ready (SIZE
        // TARGET), or PAT has gone idle (kDataTxBulkQuietMs) meaning the body/message is
        // complete — flush whatever remains (the sub-target tail, or a small interactive
        // message).
        const bool modem_ready = modem_.getTxBackloggBytes() == 0;
        const bool have_burst_worth = data_tx_buffer_.size() >= kBurstFlushTargetBytes;
        const bool idle_done = data_tx_quiet_ms_ >= kDataTxBulkQuietMs;
        if (modem_ready && (have_burst_worth || idle_done)) {
            flushDataTxBuffer();
        }
    }
}

std::vector<uint8_t> TNCSession::encodePayloadForWire(
    const std::vector<uint8_t>& payload, bool compression_enabled) {
    std::vector<uint8_t> wire;
    wire.reserve(payload.size() + 1);

    bool sent_compressed = false;
    if (compression_enabled &&
        payload.size() >= ultra::protocol::Compression::MIN_COMPRESS_SIZE) {
        if (auto compressed = ultra::protocol::Compression::compress(payload)) {
            // Only ship the compressed copy if it actually pays for the
            // 1-byte marker overhead. On already-compressed or random
            // input, deflate often expands; fall back to raw.
            if (compressed->size() + 1 < payload.size()) {
                wire.push_back(kPayloadMarkerDeflate);
                wire.insert(wire.end(), compressed->begin(), compressed->end());
                sent_compressed = true;
            }
        }
    }
    if (!sent_compressed) {
        wire.push_back(kPayloadMarkerRaw);
        wire.insert(wire.end(), payload.begin(), payload.end());
    }
    return wire;
}

void TNCSession::flushDataTxBuffer() {
    if (data_tx_buffer_.empty()) {
        data_tx_quiet_ms_ = 0;
        return;
    }
    // The burst lock below keeps a body's tail behind its own bursted prefix. It only matters
    // while that prefix is still in the modem: once the backlog is 0 every burst byte is
    // acknowledged, so a short message sent now cannot overtake it. A lock for the whole
    // connection would send every short message after a bulk as a file transfer: two frames and
    // ~1.5 s more airtime for 30 bytes (TNC Good 15 dB, 20 seeds).
    if (bulk_burst_started_ && modem_.getTxBackloggBytes() == 0) {
        bulk_burst_started_ = false;
    }
    auto wire = encodePayloadForWire(data_tx_buffer_, compression_enabled_);

    // TRAFFIC-CLASS ROUTING (PHY_ADAPTATION_DESIGN §3/§7). Small interactive blocks — the
    // Winlink-B2F control exchange and short messages — go on the NON-BURST short-LDPC
    // (z=27) SelectiveRepeatARQ path via sendBinary(). That path uses the ISS/IRS turn gate
    // (queued_payloads_ / TURN_REQUEST / TURNOVER) so the two stations alternate cleanly,
    // and per-frame sync handles each turn-flip — unlike the burst file path, whose group
    // anchor can't re-acquire timing when the link flips for every tiny B2F message. The RX
    // side already delivers both transports to the data port (TNCBridge wires BOTH
    // setDataReceivedCallback and setFileReceivedCallback to postModemDataReceived).
    // Route to burst when this flush is a burst-worth (> kInteractiveMaxBytes) OR the
    // current feed already bursted and is still in the modem (ORDERING INVARIANT: keep the
    // whole body on one transport — a sub-target body tail must NOT drop to the interactive
    // sendBinary path while its bursted prefix is unacknowledged, or it reassembles out of
    // order against that prefix → corruption).
    const bool route_burst =
        wire.size() > kInteractiveMaxBytes || bulk_burst_started_;

    if (flush_log_) {
        // What the host handed us at this flush, and the route it takes.
        static size_t flush_n = 0;
        std::fprintf(stderr, "[FLUSH] flush #%zu: accumulated raw=%zu B, wire(after-compress)=%zu B, route=%s\n",
                     ++flush_n, data_tx_buffer_.size(), wire.size(), route_burst ? "BURST" : "interactive");
        std::fflush(stderr);
    }

    if (!route_burst) {
        if (modem_.sendBinary(wire)) {
            tx_units_.push_back({data_tx_buffer_.size(), wire.size()});
            data_tx_buffer_.clear();
        }
        // else: engine refused (queue full / not CONNECTED) — keep data_tx_buffer_ for the
        // next quiet-period retry (Pat sees BUFFER N stay nonzero and backs off).
        data_tx_quiet_ms_ = 0;
        return;
    }

    // BULK (> kInteractiveMaxBytes): ship as ONE modem FILE TRANSFER, matching what the GUI
    // does. Stage
    // `wire` to a temp file (FileTransferController reads it whole at startSend) and hand the
    // far side back the same wire bytes, which TNCSession::onModemDataReceived decodes +
    // delivers out its data port. The callsign keeps the name unique across the two ultra_tnc
    // processes that may share /tmp (e.g. the OTASim test rig).
    std::error_code ec;
    while (tx_temp_paths_.size() >= kKeptTxTempUnits) {
        std::filesystem::remove(tx_temp_paths_.front(), ec);
        tx_temp_paths_.pop_front();
    }
    // A file-name-safe form of the callsign: a portable call's '/' is a path separator.
    std::string call = mycall_.empty() ? "tnc" : mycall_;
    for (char& ch : call) {
        if (std::isalnum(static_cast<unsigned char>(ch)) == 0 && ch != '-') ch = '_';
    }
    const std::string temp_path =
        ((tx_staging_dir_.empty() ? std::filesystem::temp_directory_path()
                                  : std::filesystem::path(tx_staging_dir_)) /
         ("ultra_tnc_tx_" + call + "_" + tx_temp_token_ + "_" +
          std::to_string(tx_file_counter_++) + ".bin"))
            .string();
    bool staged = false;
    {
        std::ofstream out(temp_path, std::ios::binary | std::ios::trunc);
        if (out.good()) {
            out.write(reinterpret_cast<const char*>(wire.data()),
                      static_cast<std::streamsize>(wire.size()));
            out.flush();
            staged = out.good();
        }
    }
    if (!staged) {
        // The unit could not be written (disk full, staging directory gone): handing the modem a
        // missing or partial file lost it. Keep data_tx_buffer_ and retry at the next quiet-period
        // flush, as for a refusal (BUG-TNC-STAGING-WRITE-LOSES-UNIT).
        std::fprintf(stderr, "[TNC] staging a %zu-byte unit to %s failed; kept for retry\n",
                     wire.size(), temp_path.c_str());
        std::filesystem::remove(temp_path, ec);
        data_tx_quiet_ms_ = 0;
        return;
    }
    if (modem_.sendFile(temp_path)) {
        tx_units_.push_back({data_tx_buffer_.size(), wire.size()});
        data_tx_buffer_.clear();
        tx_temp_paths_.push_back(temp_path);
        // Lock the rest of this feed onto the burst transport (ordering invariant).
        bulk_burst_started_ = true;
    } else {
        // Engine refused (queue full / not CONNECTED): keep data_tx_buffer_ intact so the
        // next quiet-period flush retries. Pat sees BUFFER N stay nonzero and backs off.
        std::filesystem::remove(temp_path, ec);
    }
    data_tx_quiet_ms_ = 0;
}

void TNCSession::removeTxTempFiles() {
    std::error_code ec;
    for (const auto& path : tx_temp_paths_) {
        std::filesystem::remove(path, ec);
    }
    tx_temp_paths_.clear();
}

std::pair<std::string, std::string> TNCSession::parseCommand(std::string_view line) {
    line = trimView(line);
    size_t split = 0;
    while (split < line.size() && !isSpace(line[split])) {
        ++split;
    }

    std::string command = toUpper(line.substr(0, split));
    std::string args;
    if (split < line.size()) {
        args = std::string(trimView(line.substr(split)));
    }

    return {std::move(command), std::move(args)};
}

void TNCSession::emitOK() {
    if (cmd_emit_) {
        cmd_emit_("OK\r");
    }
}

void TNCSession::emitWrong() {
    if (cmd_emit_) {
        cmd_emit_("WRONG\r");
    }
}

void TNCSession::emitVersion() {
    if (cmd_emit_) {
        // The Pat host driver dispatches incoming lines by prefix, and its
        // Version() subscribes to lines starting with "VERSION" or "WRONG";
        // any other banner leaves Pat hanging (or logging an unexpected
        // command). Lead with "VERSION " so the driver's
        // strings.TrimPrefix(str, "VERSION ") yields the version.
        cmd_emit_(std::string("VERSION ") + kProjectUltraVersion + "\r");
    }
}

void TNCSession::emitConnected(const std::string& src, const std::string& dst, int bw) {
    if (cmd_emit_) {
        // The peer's callsign came off the air (the bridge shows it in the callsign alphabet); a
        // backstop here keeps the line one line whatever the caller passes.
        const std::string line =
            "CONNECTED " + displaySafe(src) + " " + displaySafe(dst) + " " + std::to_string(bw) + "\r";
        cmd_emit_(line);
    }
}

void TNCSession::emitDisconnected() {
    if (cmd_emit_) {
        cmd_emit_("DISCONNECTED\r");
    }
}

void TNCSession::emitPtt(bool on) {
    if (cmd_emit_) {
        cmd_emit_(on ? "PTT ON\r" : "PTT OFF\r");
    }
}

void TNCSession::emitBuffer(int bytes) {
    if (bytes < 0) {
        bytes = 0;
    }
    last_buffer_level_ = bytes;
    last_buffer_emit_ms_ = 0;

    if (cmd_emit_) {
        const std::string line = "BUFFER " + std::to_string(bytes) + "\r";
        cmd_emit_(line);
    }
}

void TNCSession::emitSN(float db) {
    if (cmd_emit_) {
        const std::string line = "SN " + formatFloatOneDecimal(db) + "\r";
        cmd_emit_(line);
    }
}

void TNCSession::emitBitrate(int bps) {
    if (bps < 0) {
        bps = 0;
    }
    if (cmd_emit_) {
        const std::string line = "BITRATE (0) " + std::to_string(bps) + " BPS\r";
        cmd_emit_(line);
    }
}

void TNCSession::emitIamalive() {
    if (cmd_emit_) {
        cmd_emit_("IAMALIVE\r");
    }
}

void TNCSession::emitPending() {
    if (cmd_emit_) {
        cmd_emit_("PENDING\r");
    }
}

void TNCSession::emitCancelPending() {
    if (cmd_emit_) {
        cmd_emit_("CANCELPENDING\r");
    }
}

void TNCSession::emitIncoming(const std::string& call) {
    if (cmd_emit_) {
        // Connection::callDisplayName made it (the callsign alphabet, or 0x + its hash); one token.
        cmd_emit_("INCOMING " + displaySafe(call) + "\r");
    }
}

// The offered call is gone without an answer from the host.
void TNCSession::emitCancelIncoming() {
    const std::string call = std::move(offered_call_);
    offered_call_.clear();
    if (cmd_emit_ && !call.empty()) {
        cmd_emit_("CANCELINCOMING " + displaySafe(call) + "\r");
    }
}

// The modem side of a standing LISTEN ON / ASK.
void TNCSession::applyStandingListen() {
    if (listen_ask_) {
        modem_.setListenAsk();
    } else {
        modem_.setListen(true);
    }
}

void TNCSession::cmdMyCall(std::string_view args) {
    if (state_ == State::CONNECTING || state_ == State::CONNECTED || state_ == State::DISCONNECTING) {
        emitWrong();
        return;
    }

    auto calls = parseCallsignList(args);
    if (calls.empty() || calls.size() > 5) {
        emitWrong();
        return;
    }

    for (const std::string& call : calls) {
        if (!isValidCallsignToken(call)) {
            emitWrong();
            return;
        }
    }

    mycall_ = calls.front();
    secondary_calls_.assign(calls.begin() + 1, calls.end());
    pending_inbound_ = false;
    // A new callsign does not end a standing LISTEN ON: the modem keeps accepting calls, so
    // dropping to READY here would hide the next inbound session from the host. A monitor takes
    // no calls: READY until MONITOR OFF.
    state_ = (listen_enabled_ && !monitor_on_) ? State::LISTENING : State::READY;
    modem_.setMyCall(calls);
    emitOK();
}

void TNCSession::cmdBandwidth(int hz) {
    if (state_ == State::CONNECTING || state_ == State::CONNECTED || state_ == State::DISCONNECTING) {
        emitWrong();
        return;
    }

    bandwidth_hz_ = hz;
    modem_.setBandwidth(hz);
    emitOK();
}

void TNCSession::cmdListen(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.size() != 1 || mycall_.empty()) {
        emitWrong();
        return;
    }

    const std::string mode = toUpper(tokens.front());
    if (mode != "ON" && mode != "OFF" && mode != "CQ" && mode != "ASK") {
        emitWrong();
        return;
    }

    if (state_ == State::CONNECTED || state_ == State::CONNECTING || state_ == State::DISCONNECTING) {
        emitWrong();
        return;
    }

    if (monitor_on_ && mode != "OFF") {
        emitWrong();  // a monitor answers nothing: MONITOR OFF first
        return;
    }

    if (mode == "ASK") {
        // Listen, but every call waits for the host: INCOMING <call>, then ACCEPT or REJECT.
        if (!modem_.setListenAsk()) {
            emitWrong();
            return;
        }
        listen_enabled_ = true;
        listen_ask_ = true;
        state_ = State::LISTENING;
        emitOK();
        return;
    }

    // ON / CQ / OFF end a LISTEN ASK: a call still offered is void (ON answers its caller's next
    // CONNECT by itself, OFF drops it).
    const bool was_ask = listen_ask_;
    listen_ask_ = false;
    if (mode == "ON" || mode == "CQ") {
        if (state_ != State::LISTENING || was_ask) {
            modem_.setListen(true);
        }
        listen_enabled_ = true;
        state_ = State::LISTENING;
        emitOK();
        emitCancelIncoming();
        return;
    }

    if (state_ == State::LISTENING) {
        pending_inbound_ = false;
        modem_.setListen(false);
    }
    listen_enabled_ = false;
    state_ = State::READY;
    emitOK();
    emitCancelIncoming();
}

// ACCEPT: answer the offered call. The modem answers at once while the caller still listens for
// its last CONNECT, else on the caller's next one; PENDING now, CONNECTED when the session starts,
// CANCELPENDING if the caller gives up first.
void TNCSession::cmdAccept() {
    if (state_ != State::LISTENING || offered_call_.empty() || !modem_.acceptCall()) {
        // Nothing offered, or the modem withdrew it a moment ago (its CANCELINCOMING follows).
        emitWrong();
        return;
    }
    offered_call_.clear();
    pending_inbound_ = true;
    emitOK();
    emitPending();
}

// REJECT: refuse the offered call (a CONNECT_NAK, at once or on the caller's next CONNECT).
void TNCSession::cmdReject() {
    if (state_ != State::LISTENING || offered_call_.empty() || !modem_.rejectCall()) {
        emitWrong();
        return;
    }
    offered_call_.clear();
    emitOK();
}

void TNCSession::cmdConnect(std::string_view args) {
    if (monitor_on_ || mycall_.empty() || state_ == State::IDLE || state_ == State::CONNECTING ||
        state_ == State::CONNECTED || state_ == State::DISCONNECTING) {
        emitWrong();
        return;
    }

    auto calls = parseCallsignList(args);
    if (calls.size() != 2 || !isValidCallsignToken(calls[0]) || !isValidCallsignToken(calls[1])) {
        emitWrong();
        return;
    }

    if (state_ == State::LISTENING) {
        modem_.setListen(false);
    }
    pending_inbound_ = false;
    state_ = State::CONNECTING;
    modem_.startConnect(calls[0], calls[1]);
    emitOK();
    emitCancelIncoming();  // the modem drops a parked call when it places its own
}

void TNCSession::cmdDisconnect() {
    // DISCONNECT during the call setup cancels it (rather than WRONG with the session then
    // completing anyway, GitHub #38). The bridge reports DISCONNECTED when the link is down.
    if (state_ == State::CONNECTING) {
        modem_.abort();
        emitOK();
        endSessionForHost();
        return;
    }
    if (state_ != State::CONNECTED && state_ != State::DISCONNECTING) {
        emitWrong();
        return;
    }

    if (state_ == State::CONNECTED) {
        state_ = State::DISCONNECTING;
        modem_.disconnect();
    }
    emitOK();
}

void TNCSession::cmdAbort() {
    if (state_ != State::CONNECTING && state_ != State::CONNECTED && state_ != State::DISCONNECTING) {
        emitWrong();
        return;
    }

    modem_.abort();
    emitOK();
    endSessionForHost();
}

void TNCSession::cmdCompression(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.size() > 1) {
        emitWrong();
        return;
    }

    if (tokens.empty()) {
        compression_enabled_ = false;
        emitOK();
        return;
    }

    const std::string mode = toUpper(tokens.front());
    if (mode != "OFF" && mode != "TEXT" && mode != "FILES" && mode != "ON") {
        emitWrong();
        return;
    }

    compression_enabled_ = mode != "OFF";
    emitOK();
}

void TNCSession::cmdChat(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.size() != 1) {
        emitWrong();
        return;
    }

    const std::string mode = toUpper(tokens.front());
    if (mode == "ON") {
        chat_enabled_ = true;
        emitOK();
    } else if (mode == "OFF") {
        chat_enabled_ = false;
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdCwid(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.size() != 1) {
        emitWrong();
        return;
    }

    const std::string mode = toUpper(tokens.front());
    if (mode == "ON") {
        cwid_enabled_ = true;
        emitOK();
    } else if (mode == "OFF") {
        cwid_enabled_ = false;
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdVersion(std::string_view args) {
    if (!trimView(args).empty()) {
        emitWrong();
        return;
    }
    emitVersion();
}

void TNCSession::cmdBuffer(std::string_view args) {
    if (!trimView(args).empty()) {
        emitWrong();
        return;
    }
    // Match the same accounting as the unsolicited BUFFER N event:
    // include both engine backlog and our local TX staging buffer.
    emitBuffer(hostBacklogFor(modem_.getTxBackloggBytes()) +
               static_cast<int>(data_tx_buffer_.size()));
}

void TNCSession::cmdSn(std::string_view args) {
    if (!trimView(args).empty()) {
        emitWrong();
        return;
    }
    last_snr_db_ = static_cast<float>(modem_.getCurrentSNR_db());
    emitSN(last_snr_db_);
}

void TNCSession::cmdBitrate(std::string_view args) {
    if (!trimView(args).empty()) {
        emitWrong();
        return;
    }
    last_bitrate_bps_ = modem_.getCurrentBitrate_bps();
    emitBitrate(last_bitrate_bps_);
}

void TNCSession::cmdPublic(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.size() != 1) {
        emitWrong();
        return;
    }

    const std::string mode = toUpper(tokens.front());
    if (mode == "ON" || mode == "OFF") {
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdP2P(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.empty() || (tokens.size() == 1 && toUpper(tokens.front()) == "SESSION")) {
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdWinlink(std::string_view args) {
    const auto tokens = splitWhitespace(args);
    if (tokens.empty() || (tokens.size() == 1 && toUpper(tokens.front()) == "SESSION")) {
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdIgnoreKissDcd(std::string_view args) {
    (void)args;
    emitOK();
}

void TNCSession::cmdIntegerNoop(std::string_view args) {
    int value = 0;
    if (parseNonNegativeInt(args, value)) {
        emitOK();
    } else {
        emitWrong();
    }
}

void TNCSession::cmdStats(std::string_view args) {
    if (!trimView(args).empty()) {
        emitWrong();
        return;
    }

    const ModemStats s = modem_.getStats();
    // Outside a session there is no rate, modulation, waveform or bitrate: the engine's values are
    // its idle defaults, and a host would show them as the link's. An SNR with no measurement
    // behind it (snr_source none) is a placeholder, not a reading.
    const bool connected = state_ == State::CONNECTED;
    const bool snr_measured = !s.snr_source.empty() && s.snr_source != "none";
    const std::string snr_text = snr_measured ? std::to_string(s.snr_db) : std::string("none");
    auto field = [connected](const std::string& v) {
        return !connected ? std::string("none") : (v.empty() ? std::string("?") : v);
    };
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "STATS frames_sent=%d frames_recv=%d retx=%d timeouts=%d "
                  "failed=%d out_of_order=%d rate=%s mod=%s mode=%s snr=%s "
                  "snr_source=%s bps=%d backlog=%d\r",
                  s.frames_sent, s.frames_received, s.retransmissions,
                  s.timeouts, s.failed, s.out_of_order,
                  field(s.code_rate).c_str(), field(s.modulation).c_str(),
                  field(s.waveform).c_str(), snr_text.c_str(),
                  snr_measured ? s.snr_source.c_str() : "none",
                  connected ? s.bitrate_bps : 0, s.tx_backlog_bytes);
    if (cmd_emit_) {
        cmd_emit_(buf);
    }
}

} // namespace ultra::tnc
