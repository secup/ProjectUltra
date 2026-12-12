/**
 * Protocol Layer Test Suite
 *
 * Tests the ARQ protocol implementation by simulating two stations
 * communicating with each other. No actual audio/modem involved -
 * TX output from one station feeds directly into RX of the other.
 */

#include "env_compat.hpp"
#include "protocol/protocol_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "wire/connect_ack_tone.hpp"
#include "protocol/file_transfer.hpp"
#include "ultra/types.hpp"
#include "protocol/compression.hpp"
#include "helpers/temp_dir.hpp"
#include <iostream>
#include <cassert>
#include <limits>
#include <queue>
#include <fstream>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <system_error>
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>
#include <memory>
#include <utility>

using namespace ultra::protocol;
using ultra::Bytes;
using ultra::CodeRate;
using ultra::Modulation;

namespace {

class ScopedEnvVar {
public:
    explicit ScopedEnvVar(const char* name) : name_(name) {
        if (const char* value = std::getenv(name)) {
            had_value_ = true;
            old_value_ = value;
        }
    }

    ~ScopedEnvVar() {
        if (had_value_) {
            setenv(name_.c_str(), old_value_.c_str(), 1);
        } else {
            unsetenv(name_.c_str());
        }
    }

    void set(const char* value) { setenv(name_.c_str(), value, 1); }
    void unset() { unsetenv(name_.c_str()); }

private:
    std::string name_;
    std::string old_value_;
    bool had_value_ = false;
};

}  // namespace

// Test counters
static int tests_run = 0;
static int tests_passed = 0;

#define TEST(name) \
    do { std::cout << "  Testing " << name << "... " << std::flush; tests_run++; } while(0)

#define PASS() \
    do { std::cout << "PASS\n"; tests_passed++; } while(0)

#define FAIL(msg) \
    do { std::cout << "FAIL: " << msg << "\n"; return false; } while(0)

// ============================================================================
// v2 Frame Tests
// ============================================================================

// The channel SNR of the link a test's SNR feed describes (INV-SNR-SCALE-001): the binding feeds
// each decoded frame's beside its reading, and the connect pick reads it.
void feedChannel(ProtocolEngine& e, float channel_db) {
    ultra::snr_scale::ChannelSnr c;
    c.db = channel_db;
    c.lo_db = -20.0f;
    c.hi_db = 40.0f;
    c.status = ultra::snr_scale::ChannelStatus::Measured;
    e.addChannelSnr(c, ultra::ReadingLevel::McDpskControl);
}

// BUG-IDLE-RECEIVER-CONNECT-NO-FADING, the protocol half: a responder whose handshake carried no fading
// reading answers with the fading byte "unknown" and classes the link fading, never AWGN. (Its CONNECT
// was decoded by the close-grace idle receiver, whose reading the binding does not pass; the 0.0
// default read as AWGN.) With a reading, the byte carries it.
bool test_connect_ack_fading_unmeasured_is_unknown() {
    TEST("CONNECT_ACK fading byte: unknown without a reading, the reading with one");
    auto ack_fading = [](float fed_fading, float& out) -> bool {
        ConnectionConfig config;
        config.auto_accept = true;
        ProtocolEngine a(config);
        ProtocolEngine b(config);
        a.setLocalCallsign("U1ABC");
        b.setLocalCallsign("U2DEF");
        b.setChannelQuality(20.0f, fed_fading, ultra::SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
        feedChannel(b, 20.0f);
        std::queue<Bytes> to_a, to_b;
        bool got = false;
        a.setTxDataCallback([&](const Bytes& d, bool) { to_b.push(d); });
        b.setTxDataCallback([&](const Bytes& d, bool) {
            auto f = v2::ConnectFrame::deserialize(d);
            if (f && f->type == v2::FrameType::CONNECT_ACK && !got) {
                out = v2::decodeFadingIndex(f->mode_capabilities);
                got = true;
            }
            to_a.push(d);
        });
        if (!a.connect("U2DEF")) return false;
        for (int i = 0; i < 60 && !got; ++i) {
            while (!to_b.empty()) { b.onRxData(to_b.front()); to_b.pop(); }
            while (!to_a.empty()) { a.onRxData(to_a.front()); to_a.pop(); }
            a.tick(100);
            b.tick(100);
        }
        return got;
    };
    float unmeasured = 0.0f, measured = -2.0f;
    if (!ack_fading(std::numeric_limits<float>::quiet_NaN(), unmeasured)) FAIL("no CONNECT_ACK (unmeasured)");
    if (!(unmeasured < 0.0f)) FAIL("an unmeasured responder put a fading value on the wire, not unknown");
    if (!ack_fading(0.42f, measured)) FAIL("no CONNECT_ACK (measured)");
    if (!(measured >= 0.0f)) FAIL("a measured responder sent unknown");
    // The class an unmeasured entry pick uses: fading (the representative Good channel), not AWGN.
    if (connection_policy::entryClassificationFadingIndex(std::numeric_limits<float>::quiet_NaN(), 1) <
        kFadingAwgnMax) {
        FAIL("an unmeasured entry pick classes AWGN");
    }
    PASS();
    return true;
}

bool test_control_frame_serialization() {
    TEST("v2 Control frame serialization/deserialization");

    // Create a TURN_REQUEST frame
    auto ctrl = v2::ControlFrame::makeTurnRequest("VA2MVR", "VE3ABC");
    Bytes serialized = ctrl.serialize();

    // Should be exactly 20 bytes (ControlFrame::SIZE)
    if (serialized.size() != v2::ControlFrame::SIZE) {
        FAIL("Serialized control frame wrong size");
    }

    // Deserialize
    auto parsed = v2::ControlFrame::deserialize(serialized);
    if (!parsed) {
        FAIL("Failed to deserialize valid control frame");
    }

    // Verify fields
    if (parsed->type != v2::FrameType::TURN_REQUEST) FAIL("Type mismatch");
    if (parsed->src_hash != v2::hashCallsign("VA2MVR")) FAIL("Source hash mismatch");
    if (parsed->dst_hash != v2::hashCallsign("VE3ABC")) FAIL("Dest hash mismatch");

    PASS();
    return true;
}

bool test_data_frame_serialization() {
    TEST("v2 Data frame serialization/deserialization");

    // Create a DATA frame
    Bytes payload(100, 0x42);  // 100 bytes of 'B'
    auto frame = v2::DataFrame::makeData("VA2MVR", "VE3ABC", 5, payload);
    Bytes serialized = frame.serialize();

    // Deserialize
    auto parsed = v2::DataFrame::deserialize(serialized);
    if (!parsed) {
        FAIL("Failed to deserialize valid data frame");
    }

    // Verify fields
    if (parsed->type != v2::FrameType::DATA) FAIL("Type mismatch");
    if (parsed->seq != 5) FAIL("Sequence mismatch");
    if (parsed->payload != payload) FAIL("Payload mismatch");

    PASS();
    return true;
}

bool test_frame_crc() {
    TEST("v2 Frame CRC validation");

    auto ctrl = v2::ControlFrame::makeTurnRequest("TEST1", "TEST2");
    Bytes data = ctrl.serialize();

    // Valid frame should parse
    auto valid = v2::ControlFrame::deserialize(data);
    if (!valid) FAIL("Valid frame rejected");

    // Corrupt one byte in middle
    data[10] ^= 0xFF;
    auto corrupt = v2::ControlFrame::deserialize(data);
    if (corrupt) FAIL("Corrupt frame accepted");

    PASS();
    return true;
}

bool test_control_frame_types() {
    TEST("All v2 control frame types");

    // Test ControlFrames (1 codeword)
    std::vector<std::pair<v2::ControlFrame, v2::FrameType>> control_cases = {
        { v2::ControlFrame::makeTurnover("A", "B"), v2::FrameType::TURNOVER },
        { v2::ControlFrame::makeAck("A", "B", 1), v2::FrameType::ACK },
        { v2::ControlFrame::makeNack("A", "B", 1, 0), v2::FrameType::NACK },
        { v2::ControlFrame::makeDisconnect("A", "B"), v2::FrameType::DISCONNECT },
        { v2::ControlFrame::makeFileCancel("A", "B"), v2::FrameType::FILE_CANCEL },
        { v2::ControlFrame::makeTurnRequest("A", "B"), v2::FrameType::TURN_REQUEST },
        { v2::ControlFrame::makeModeChange("A", "B", 1, ultra::Modulation::QAM16, ultra::CodeRate::R2_3, 20.0f, 0.50f, 0), v2::FrameType::MODE_CHANGE },
    };

    for (const auto& [frame, expected_type] : control_cases) {
        Bytes data = frame.serialize();
        auto parsed = v2::ControlFrame::deserialize(data);
        if (!parsed) FAIL("Failed to parse control frame");
        if (parsed->type != expected_type) FAIL("Type mismatch");
    }

    // Test ConnectFrames (3 codewords)
    std::vector<std::pair<v2::ConnectFrame, v2::FrameType>> connect_cases = {
        { v2::ConnectFrame::makeConnect("CALLSIGN1", "CALLSIGN2", 0x07, 0), v2::FrameType::CONNECT },
        { v2::ConnectFrame::makeConnectAck("CALLSIGN1", "CALLSIGN2", 0, ultra::Modulation::DQPSK, ultra::CodeRate::R1_4, 15.0f, 0.60f, 4), v2::FrameType::CONNECT_ACK },
        { v2::ConnectFrame::makeConnectNak("CALLSIGN1", "CALLSIGN2"), v2::FrameType::CONNECT_NAK },
    };

    for (const auto& [frame, expected_type] : connect_cases) {
        Bytes data = frame.serialize();
        auto parsed = v2::ConnectFrame::deserialize(data);
        if (!parsed) FAIL("Failed to parse connect frame");
        if (parsed->type != expected_type) FAIL("Type mismatch");
    }

    PASS();
    return true;
}

bool test_callsign_validation() {
    TEST("Callsign validation");

    // Valid callsigns
    if (!isValidCallsign("VA2MVR")) FAIL("Valid callsign rejected");
    if (!isValidCallsign("W1AW")) FAIL("Valid callsign rejected");
    if (!isValidCallsign("VE3ABC")) FAIL("Valid callsign rejected");

    // Invalid callsigns
    if (isValidCallsign("")) FAIL("Empty callsign accepted");
    if (isValidCallsign("AB")) FAIL("Too short callsign accepted");

    // Sanitization
    if (sanitizeCallsign("va2mvr") != "VA2MVR") FAIL("Sanitize should uppercase");

    PASS();
    return true;
}

bool test_callsign_hash() {
    TEST("Callsign hash");

    // Hash should be deterministic
    uint32_t h1 = v2::hashCallsign("VA2MVR");
    uint32_t h2 = v2::hashCallsign("VA2MVR");
    if (h1 != h2) FAIL("Hash not deterministic");

    // Different callsigns should (likely) have different hashes
    uint32_t h3 = v2::hashCallsign("VE3ABC");
    if (h1 == h3) FAIL("Different callsigns same hash");

    // Hash should be 24-bit
    if (h1 > 0xFFFFFF) FAIL("Hash exceeds 24 bits");

    // Case-insensitive, and a byte above 0x7F hashes as its own value on every platform: DJB2 over
    // the bytes with only a-z raised ("C" locale). Until 2026-12-12 such a byte reached std::toupper
    // as a negative char (undefined; MSVC's debug CRT asserts).
    if (v2::hashCallsign("va2mvr") != h1) FAIL("Hash not case-insensitive");
    const std::string high = std::string("VE2") + static_cast<char>(0xC4) + "B";
    uint32_t ref = 5381;
    for (unsigned char c : high) {
        const unsigned char up = (c >= 'a' && c <= 'z') ? static_cast<unsigned char>(c - 32) : c;
        ref = ((ref << 5) + ref) ^ up;
    }
    if ((ref & 0xFFFFFF) != 0 && (ref & 0xFFFFFF) != 0xFFFFFF &&
        v2::hashCallsign(high) != (ref & 0xFFFFFF)) {
        FAIL("A byte above 0x7F does not hash as its value");
    }

    PASS();
    return true;
}

// ============================================================================
// Two-Station Simulation
// ============================================================================

/**
 * Simulated link between two stations
 * TX from one goes to RX of the other (with optional delay/loss)
 */
class SimulatedChannel {
public:
    SimulatedChannel(ProtocolEngine& stationA, ProtocolEngine& stationB)
        : stationA_(stationA), stationB_(stationB) {

        stationA_.setTxDataCallback([this](const Bytes& data, bool) {
            if (verbose_) {
                std::cout << "    [A->B] " << data.size() << " bytes\n";
            }
            tx_count_a_++;
            observeControlFrame(data, true);
            if (shouldDropNextFileCancel(data, true)) {
                return;
            }
            if (shouldDropDisconnectAck(data)) {
                return;
            }
            if (!drop_a_to_b_) {
                pending_b_.push(data);
            }
        });

        stationB_.setTxDataCallback([this](const Bytes& data, bool) {
            if (verbose_) {
                std::cout << "    [B->A] " << data.size() << " bytes\n";
            }
            tx_count_b_++;
            observeControlFrame(data, false);
            if (shouldDropNextFileCancel(data, false)) {
                return;
            }
            if (shouldDropDisconnectAck(data)) {
                return;
            }
            if (!drop_b_to_a_) {
                pending_a_.push(data);
            }
        });

        // Data ACKs go as tone bursts, as on every production station (StationCore installs the
        // tone transmitter): the control-frame ACK plane is for a station without one.
        stationA_.setTransmitToneBurstAckCallback(
            [this](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& p, bool) {
                if (!drop_a_to_b_) tones_b_.push(p);
            });
        stationB_.setTransmitToneBurstAckCallback(
            [this](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& p, bool) {
                if (!drop_b_to_a_) tones_a_.push(p);
            });
    }

    void deliver() {
        while (!pending_a_.empty()) {
            stationA_.onRxData(pending_a_.front());
            pending_a_.pop();
        }
        while (!pending_b_.empty()) {
            stationB_.onRxData(pending_b_.front());
            pending_b_.pop();
        }
        deliverTones(stationA_, tones_a_);
        deliverTones(stationB_, tones_b_);
    }

    // A tone ACK reaches the station's ACK monitor: the plausibility predicate, then the decode.
    static void deliverTones(ProtocolEngine& station,
                             std::queue<ultra::waveform::tone_burst_ack::ToneBurstAckPayload>& q) {
        while (!q.empty()) {
            const auto payload = q.front();
            q.pop();
            if (!station.isToneBurstAckCandidatePlausible(payload)) continue;
            ultra::waveform::tone_burst_ack::ToneBurstAckDetection d;
            d.payload = payload;
            d.symbol_ms_used = 25;
            d.noise_ratio = 10.0f;
            station.onToneBurstAck(d);
        }
    }

    void tick(uint32_t ms) {
        stationA_.tick(ms);
        stationB_.tick(ms);
    }

    void run(int cycles, uint32_t tick_ms = 100) {
        for (int i = 0; i < cycles; i++) {
            deliver();
            tick(tick_ms);
        }
    }

    void setDropAtoB(bool drop) { drop_a_to_b_ = drop; }
    void setDropDisconnectAcks(bool drop) { drop_disconnect_acks_ = drop; }

    int getTxCountA() const { return tx_count_a_; }
    int getFileCancelCountA() const { return file_cancel_count_a_; }
    void dropNextFileCancelAToB() { drop_next_file_cancel_a_to_b_ = true; }
    int getTurnRequestCountB() const { return turn_request_count_b_; }
    int getFileCancelCountB() const { return file_cancel_count_b_; }
    int getDisconnectCountA() const { return disconnect_count_a_; }
    int getDisconnectCountB() const { return disconnect_count_b_; }
    int getDisconnectAckCountA() const { return disconnect_ack_count_a_; }
    int getDisconnectAckCountB() const { return disconnect_ack_count_b_; }
    bool lastConnectAckForcedFromB() const {
        return last_connect_ack_forced_from_b_;
    }

private:
    bool shouldDropNextFileCancel(const Bytes& data, bool from_a) {
        auto ctrl = v2::ControlFrame::deserialize(data);
        if (!ctrl || ctrl->type != v2::FrameType::FILE_CANCEL) {
            return false;
        }
        bool& drop_next = from_a ? drop_next_file_cancel_a_to_b_
                                 : drop_next_file_cancel_b_to_a_;
        if (!drop_next) {
            return false;
        }
        drop_next = false;
        return true;
    }

    bool shouldDropDisconnectAck(const Bytes& data) const {
        if (!drop_disconnect_acks_) {
            return false;
        }
        const auto ctrl = v2::ControlFrame::deserialize(data);
        return ctrl && ctrl->type == v2::FrameType::ACK &&
               ctrl->seq == v2::DISCONNECT_SEQ;
    }

    void observeControlFrame(const Bytes& data, bool from_a) {
        // Observe the serialized header directly: this assertion is specifically about
        // what crossed the wire, independent of the receiver parser exercised next.
        if (!from_a && data.size() > 3 &&
            data[2] == static_cast<uint8_t>(v2::FrameType::CONNECT_ACK)) {
            last_connect_ack_forced_from_b_ =
                (data[3] & v2::Flags::CONNECT_FORCED_PROFILE) != 0;
        }
        auto ctrl = v2::ControlFrame::deserialize(data);
        if (!ctrl) {
            return;
        }
        if (ctrl->type == v2::FrameType::TURNOVER) {
            if (from_a) {
                turnover_count_a_++;
            } else {
                turnover_count_b_++;
            }
        } else if (ctrl->type == v2::FrameType::TURN_REQUEST) {
            if (from_a) {
                turn_request_count_a_++;
            } else {
                turn_request_count_b_++;
            }
        } else if (ctrl->type == v2::FrameType::FILE_CANCEL) {
            if (from_a) {
                file_cancel_count_a_++;
            } else {
                file_cancel_count_b_++;
            }
        } else if (ctrl->type == v2::FrameType::DISCONNECT) {
            if (from_a) {
                disconnect_count_a_++;
            } else {
                disconnect_count_b_++;
            }
        } else if (ctrl->type == v2::FrameType::ACK &&
                   ctrl->seq == v2::DISCONNECT_SEQ) {
            if (from_a) {
                disconnect_ack_count_a_++;
            } else {
                disconnect_ack_count_b_++;
            }
        }
    }

    ProtocolEngine& stationA_;
    ProtocolEngine& stationB_;

    std::queue<Bytes> pending_a_;
    std::queue<Bytes> pending_b_;
    std::queue<ultra::waveform::tone_burst_ack::ToneBurstAckPayload> tones_a_;
    std::queue<ultra::waveform::tone_burst_ack::ToneBurstAckPayload> tones_b_;

    bool drop_a_to_b_ = false;
    bool drop_b_to_a_ = false;
    bool drop_next_file_cancel_a_to_b_ = false;
    bool drop_next_file_cancel_b_to_a_ = false;
    bool drop_disconnect_acks_ = false;
    bool verbose_ = false;

    int tx_count_a_ = 0;
    int tx_count_b_ = 0;
    int turnover_count_a_ = 0;
    int turnover_count_b_ = 0;
    int turn_request_count_a_ = 0;
    int turn_request_count_b_ = 0;
    int file_cancel_count_a_ = 0;
    int file_cancel_count_b_ = 0;
    int disconnect_count_a_ = 0;
    int disconnect_count_b_ = 0;
    int disconnect_ack_count_a_ = 0;
    int disconnect_ack_count_b_ = 0;
    bool last_connect_ack_forced_from_b_ = false;
};

bool test_connection_establishment() {
    TEST("Connection establishment");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("TEST1A");
    stationB.setLocalCallsign("TEST2B");

    bool a_connected = false;
    bool b_connected = false;

    stationA.setConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state == ConnectionState::CONNECTED) a_connected = true;
    });

    stationB.setConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state == ConnectionState::CONNECTED) b_connected = true;
    });

    SimulatedChannel channel(stationA, stationB);

    if (!stationA.connect("TEST2B")) {
        FAIL("Connect() returned false");
    }

    for (int i = 0; i < 50 && (!a_connected || !b_connected); i++) {
        channel.run(1, 100);
    }

    if (!a_connected) FAIL("Station A did not connect");
    if (!b_connected) FAIL("Station B did not connect");

    PASS();
    return true;
}

bool test_disconnect_and_abort_return_to_idle() {
    TEST("DISCONNECT while calling and ABORT while connected return to idle (GitHub #38)");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;

    // 1. DISCONNECT while calling cancels the attempt (in the old PING phase it was a no-op, so the
    //    retries ran on and every later CONNECT was refused).
    {
        ProtocolEngine a(config);
        a.setLocalCallsign("TEST1A");
        if (!a.connect("TEST2B")) FAIL("connect() refused from idle");
        if (a.getState() != ConnectionState::CONNECTING) FAIL("not CONNECTING after connect()");
        a.disconnect();
        if (a.getState() != ConnectionState::DISCONNECTED) FAIL("DISCONNECT left the call running");
        if (!a.connect("TEST2B")) FAIL("CONNECT refused after cancelling the call");
        a.abort();
    }

    // 2. ABORT from CONNECTED is immediate: no DISCONNECT handshake to wait out, and a new
    //    CONNECT is accepted at once.
    {
        ProtocolEngine a(config), b(config);
        a.setLocalCallsign("TEST1A");
        b.setLocalCallsign("TEST2B");
        SimulatedChannel channel(a, b);
        if (!a.connect("TEST2B")) FAIL("connect() refused");
        for (int i = 0; i < 50 && a.getState() != ConnectionState::CONNECTED; i++) channel.run(1, 100);
        if (a.getState() != ConnectionState::CONNECTED) FAIL("did not connect");
        a.abort();
        if (a.getState() != ConnectionState::DISCONNECTED) FAIL("ABORT did not reach DISCONNECTED at once");
        if (!a.connect("TEST2B")) FAIL("CONNECT refused right after ABORT");
    }

    PASS();
    return true;
}

// INV-CALL-CANCEL-001 (BUG-CANCELLED-CALL-LEAVES-TARGET-CONNECTED): a call cancelled after its CONNECT
// went on the air leaves the target exactly one DISCONNECT, keyed after the target's answer window
// (3 CONNECT airtimes from keying) on a clear channel; a CONNECT still held by carrier sense, an
// ABORT, and a new call key nothing of it.
// A5: the peer's transmit release (its VOX hang, INV-TX-RELEASE-001) belongs to the session. A third
// station's CONNECT, refused busy, does not replace it; a new call does not inherit the last
// peer's. Until 2026-12-10 every CONNECT heard rewrote it and nothing cleared it.
bool test_peer_tx_release_is_the_sessions() {
    TEST("A third station's CONNECT keeps our peer's transmit release; a new call starts from none");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;
    ProtocolEngine a(config), b(config), c(config);
    a.setLocalCallsign("TEST1A");
    b.setLocalCallsign("TEST2B");
    c.setLocalCallsign("TEST3C");
    b.setOwnTxReleaseMs(500);
    c.setOwnTxReleaseMs(1500);
    std::vector<Bytes> to_a, to_b, from_c;
    std::vector<uint32_t> a_release;
    a.setTxDataCallback([&](const Bytes& f, bool) { to_b.push_back(f); });
    b.setTxDataCallback([&](const Bytes& f, bool) { to_a.push_back(f); });
    c.setTxDataCallback([&](const Bytes& f, bool) { from_c.push_back(f); });
    a.setPeerTxReleaseCallback([&](uint32_t ms) { a_release.push_back(ms); });
    auto step = [&](int n) {
        for (int i = 0; i < n; ++i) {
            for (auto& f : std::exchange(to_b, {})) b.onRxData(f);
            for (auto& f : std::exchange(to_a, {})) a.onRxData(f);
            a.tick(100);
            b.tick(100);
        }
    };
    if (!a.connect("TEST2B")) FAIL("connect() refused");
    for (int i = 0; i < 200 && !(a.isConnected() && b.isConnected()); ++i) step(1);
    if (!a.isConnected()) FAIL("the session did not connect");
    if (a_release.empty() || a_release.back() != 500) FAIL("the CONNECT_ACK did not give the peer's release");

    if (!c.connect("TEST1A") || from_c.empty()) FAIL("the third station's CONNECT did not go out");
    a.onRxData(from_c.back());
    if (!a.isConnected() || a.getRemoteCallsign() != "TEST2B") FAIL("the third station's CONNECT moved the session");
    if (a_release.back() != 500)
        FAIL("a third station's CONNECT replaced the peer's release (" + std::to_string(a_release.back()) + " ms)");

    a.disconnect();
    step(600);
    if (a.isConnected()) FAIL("the session did not close");
    if (!a.connect("TEST4D")) FAIL("the next call was refused");
    if (a_release.back() != 0) FAIL("the next call inherited the last peer's release");
    PASS();
    return true;
}

// A3: a CONNECT from our session's peer after the handshake proves the peer holds no session (its
// station restarted, or it declared the link lost): our session is over, the host is told, and the
// CONNECT is answered as the new call it is. Until 2026-12-10 it got the busy NAK and our dead
// session stayed up (an idle session never ends). A copy of the CONNECT the session was built on,
// decoded late, is not a new call: inside the receive chain's backlog bound it changes nothing.
bool test_session_peer_calling_again_starts_a_new_session() {
    TEST("A session peer that calls again gets a new session, not a busy NAK");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;
    struct Link {
        std::unique_ptr<ProtocolEngine> a, b;
        std::vector<Bytes> to_a, to_b;
        std::vector<ConnectionState> a_states, b_states;
        void wire(ProtocolEngine& e, std::vector<Bytes>& out, std::vector<ConnectionState>& states) {
            e.setTxDataCallback([&out](const Bytes& f, bool) { out.push_back(f); });
            e.setConnectionChangedCallback(
                [&states](ConnectionState st, const std::string&) { states.push_back(st); });
        }
        void step(int n) {
            for (int i = 0; i < n; ++i) {
                for (auto& f : std::exchange(to_b, {})) b->onRxData(f);
                for (auto& f : std::exchange(to_a, {})) a->onRxData(f);
                a->tick(100);
                b->tick(100);
            }
        }
    };
    auto makeEngine = [&](const char* call) {
        auto e = std::make_unique<ProtocolEngine>(config);
        e->setLocalCallsign(call);
        return e;
    };
    // `restart_initiator`: which station loses its session and calls again.
    for (const bool restart_initiator : {false, true}) {
        Link L;
        L.a = makeEngine("TEST1A");
        L.b = makeEngine("TEST2B");
        L.wire(*L.a, L.to_b, L.a_states);
        L.wire(*L.b, L.to_a, L.b_states);
        if (!L.a->connect("TEST2B")) FAIL("connect() refused");
        for (int i = 0; i < 200 && !(L.a->isConnected() && L.b->isConnected()); ++i) L.step(1);
        if (!L.a->isConnected() || !L.b->isConnected()) FAIL("the first session did not connect");
        const Bytes first_connect_copy = [&] {
            ProtocolEngine c(config);
            c.setLocalCallsign("TEST1A");
            Bytes f;
            c.setTxDataCallback([&f](const Bytes& d, bool) { f = d; });
            c.connect("TEST2B");
            return f;
        }();
        L.a->sendMessage("confirm");
        L.step(50);  // the handshake confirms on the session's first frame
        // The stale copy: the CONNECT the session was built on, decoded late (5 s in, inside the
        // receive chain's backlog bound).
        ProtocolEngine& survivor = restart_initiator ? *L.b : *L.a;
        const char* restarter_call = restart_initiator ? "TEST1A" : "TEST2B";
        const char* survivor_call = restart_initiator ? "TEST2B" : "TEST1A";
        if (restart_initiator) {
            L.b_states.clear();
            L.b->onRxData(first_connect_copy);
            L.step(1);
            if (!L.b->isConnected() || !L.b_states.empty())
                FAIL("a late copy of the session's own CONNECT ended the session");
        }
        // The restart: the station comes back with no session and calls its old peer.
        L.step(600);  // past the stale-copy window (the receive ring's 50 s)
        auto& restarter = restart_initiator ? L.a : L.b;
        auto& restarter_out = restart_initiator ? L.to_b : L.to_a;
        auto& survivor_states = restart_initiator ? L.b_states : L.a_states;
        restarter = makeEngine(restarter_call);
        L.wire(*restarter, restarter_out, restart_initiator ? L.a_states : L.b_states);
        survivor_states.clear();
        if (!restarter->connect(survivor_call)) FAIL("the restarted station's call was refused locally");
        for (int i = 0; i < 300 && !(restarter->isConnected() && survivor.isConnected() &&
                                     !survivor_states.empty());
             ++i) {
            L.step(1);
        }
        const bool told = std::find(survivor_states.begin(), survivor_states.end(),
                                    ConnectionState::DISCONNECTED) != survivor_states.end();
        if (!told) FAIL("the survivor's host was not told its old session ended");
        if (!restarter->isConnected() || !survivor.isConnected())
            FAIL(std::string("the ") + (restart_initiator ? "initiator" : "responder") +
                 " that called again got no new session");
        if (survivor.isInitiator()) FAIL("the survivor answered the new call, so it is its responder");
    }
    PASS();
    return true;
}

// A2: only a CONNECT from the station we call is a call collision. Another station's CONNECT while
// our call is out gets the busy NAK every non-idle state gives, and our call goes on: until
// 2026-12-10 a caller with the lower callsign silently cancelled our call (the host never told) and
// we answered it instead.
bool test_third_station_connect_does_not_cancel_our_call() {
    TEST("A third station's CONNECT while we call another station is refused busy; our call goes on");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;
    for (const char* third : {"TEST1A", "TEST9Z"}) {  // a lower callsign than ours, and a higher one
        ProtocolEngine us(config), caller(config);
        us.setLocalCallsign("TEST5M");
        caller.setLocalCallsign(third);
        std::vector<Bytes> us_sent, caller_sent;
        std::vector<ConnectionState> us_states;
        us.setTxDataCallback([&](const Bytes& f, bool) { us_sent.push_back(f); });
        caller.setTxDataCallback([&](const Bytes& f, bool) { caller_sent.push_back(f); });
        us.setConnectionChangedCallback(
            [&](ConnectionState st, const std::string&) { us_states.push_back(st); });
        if (!us.connect("TEST7Q") || us.getState() != ConnectionState::CONNECTING)
            FAIL("our call did not start");
        if (!caller.connect("TEST5M") || caller_sent.empty()) FAIL("the third station's CONNECT did not go out");
        us_sent.clear();
        us_states.clear();
        us.onRxData(caller_sent.back());
        if (us.getState() != ConnectionState::CONNECTING)
            FAIL(std::string("a CONNECT from ") + third + " ended our call to TEST7Q");
        if (us.getRemoteCallsign() != "TEST7Q") FAIL("our call's target changed");
        if (!us_states.empty() && us_states.back() != ConnectionState::CONNECTING)
            FAIL("the host was told of a state our call never reached");
        us.tick(10);  // frames keyed inside a receive leave on the engine's next tick
        const bool nak = std::any_of(us_sent.begin(), us_sent.end(), [&](const Bytes& f) {
            const auto h = v2::parseHeader(f);
            return h.valid && h.type == v2::FrameType::CONNECT_NAK &&
                   h.dst_hash == v2::hashCallsign(third);
        });
        if (!nak) FAIL("the third station got no busy NAK");
        // Our call keeps retrying its own target.
        us_sent.clear();
        for (int i = 0; i < 400 && us_sent.empty(); ++i) us.tick(100);
        const bool retried = std::any_of(us_sent.begin(), us_sent.end(), [](const Bytes& f) {
            const auto h = v2::parseHeader(f);
            return h.valid && h.type == v2::FrameType::CONNECT && h.dst_hash == v2::hashCallsign("TEST7Q");
        });
        if (!retried) FAIL("our call stopped retrying its target");
    }

    // The collision proper still resolves: the station we call calls us at the same time.
    {
        ProtocolEngine a(config), b(config);
        a.setLocalCallsign("TEST5M");
        b.setLocalCallsign("TEST1A");
        std::vector<Bytes> a_sent, b_sent;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        b.setTxDataCallback([&](const Bytes& f, bool) { b_sent.push_back(f); });
        if (!a.connect("TEST1A") || !b.connect("TEST5M")) FAIL("the crossing calls did not start");
        a.onRxData(b_sent.back());  // TEST5M > TEST1A: A yields and answers B's CONNECT
        if (a.getState() != ConnectionState::CONNECTED || a.getRemoteCallsign() != "TEST1A")
            FAIL("a call collision with the station we call no longer resolves to its session");
    }
    PASS();
    return true;
}

bool test_cancelled_call_disconnects_its_target() {
    TEST("A call cancelled after its CONNECT went out sends the target one DISCONNECT");

    ConnectionConfig config;
    config.auto_accept = true;
    config.connect_retries = 3;
    const uint32_t target_hash = v2::hashCallsign("TEST2B");
    auto isDisconnectTo = [&](const Bytes& f, uint32_t dst) {
        const auto h = v2::parseHeader(f);
        return h.valid && h.type == v2::FrameType::DISCONNECT && h.dst_hash == dst;
    };
    auto countDisconnects = [&](const std::vector<Bytes>& sent) {
        return std::count_if(sent.begin(), sent.end(),
                             [&](const Bytes& f) { return v2::parseHeader(f).type == v2::FrameType::DISCONNECT; });
    };

    // 1. Keyed CONNECT, then the cancel: the host is DISCONNECTED at once, one DISCONNECT follows.
    //    The target, which answered the CONNECT, leaves the session it holds from it.
    {
        ProtocolEngine a(config), b(config);
        a.setLocalCallsign("TEST1A");
        b.setLocalCallsign("TEST2B");
        std::vector<Bytes> a_sent;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        b.setTxDataCallback([](const Bytes&, bool) {});
        if (!a.connect("TEST2B")) FAIL("connect() refused");
        if (a_sent.size() != 1 || v2::parseHeader(a_sent[0]).type != v2::FrameType::CONNECT)
            FAIL("the call's CONNECT did not go out");
        b.onRxData(a_sent[0]);
        if (b.getState() != ConnectionState::CONNECTED) FAIL("the target did not answer the CONNECT");
        a.disconnect();
        if (a.getState() != ConnectionState::DISCONNECTED) FAIL("the cancel did not end the call at once");
        for (int i = 0; i < 20; ++i) a.tick(100);
        if (countDisconnects(a_sent) != 0) FAIL("the DISCONNECT was keyed into the target's answer window");
        for (int i = 0; i < 300; ++i) a.tick(100);
        if (countDisconnects(a_sent) != 1) FAIL("the cancel must key exactly one DISCONNECT");
        if (!isDisconnectTo(a_sent.back(), target_hash)) FAIL("the DISCONNECT is not addressed to the target");
        b.onRxData(a_sent.back());
        for (int i = 0; i < 1200 && b.getState() != ConnectionState::DISCONNECTED; ++i) b.tick(100);
        if (b.getState() != ConnectionState::DISCONNECTED) FAIL("the target stayed in the cancelled call's session");
    }

    // 2. The channel is busy when the cancel comes (our CONNECT still on the air, or the target's
    //    answer): the DISCONNECT waits for it to clear, then keys once.
    {
        ProtocolEngine a(config);
        a.setLocalCallsign("TEST1A");
        std::vector<Bytes> a_sent;
        bool busy = false;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        a.setChannelBusyQuery([&] { return busy; });
        if (!a.connect("TEST2B") || a_sent.size() != 1) FAIL("the CONNECT did not go out on a clear channel");
        busy = true;
        a.disconnect();
        for (int i = 0; i < 200; ++i) a.tick(100);  // past the answer window, the channel still busy
        if (countDisconnects(a_sent) != 0) FAIL("the DISCONNECT was keyed over a busy channel");
        busy = false;
        a.tick(100);
        if (countDisconnects(a_sent) != 1) FAIL("the DISCONNECT did not key once the channel cleared");
    }

    // 3. The first CONNECT still held by listen-before-talk never reached the air: nothing to undo.
    {
        ProtocolEngine a(config);
        a.setLocalCallsign("TEST1A");
        std::vector<Bytes> a_sent;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        a.setChannelBusyQuery([] { return true; });
        if (!a.connect("TEST2B")) FAIL("connect() refused");
        if (!a_sent.empty()) FAIL("the first CONNECT was keyed over a busy channel");
        a.disconnect();
        a.setChannelBusyQuery([] { return false; });
        for (int i = 0; i < 400; ++i) a.tick(100);
        if (!a_sent.empty()) FAIL("a call that never keyed sent something after its cancel");
    }

    // 4. ABORT is silent: before or after the cancel, nothing more is keyed.
    for (const bool cancel_first : {false, true}) {
        ProtocolEngine a(config);
        a.setLocalCallsign("TEST1A");
        std::vector<Bytes> a_sent;
        bool busy = false;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        a.setChannelBusyQuery([&] { return busy; });
        if (!a.connect("TEST2B")) FAIL("connect() refused");
        busy = true;  // the cancel's DISCONNECT is still held when the ABORT comes
        if (cancel_first) a.disconnect();
        a.abort();
        busy = false;
        for (int i = 0; i < 400; ++i) a.tick(100);
        if (countDisconnects(a_sent) != 0) FAIL("ABORT keyed a DISCONNECT");
    }

    // 5. A new call supersedes the cancelled one's held DISCONNECT.
    {
        ProtocolEngine a(config);
        a.setLocalCallsign("TEST1A");
        std::vector<Bytes> a_sent;
        bool busy = false;
        a.setTxDataCallback([&](const Bytes& f, bool) { a_sent.push_back(f); });
        a.setChannelBusyQuery([&] { return busy; });
        if (!a.connect("TEST2B")) FAIL("connect() refused");
        busy = true;
        a.disconnect();
        if (!a.connect("TEST3C")) FAIL("a new CONNECT was refused right after the cancel");
        busy = false;
        for (int i = 0; i < 400; ++i) a.tick(100);
        if (countDisconnects(a_sent) != 0) FAIL("the new call keyed the old call's DISCONNECT");
        a.abort();
    }

    PASS();
    return true;
}

// BUG-FORCE-DATA-MOD-QPSK-MCDPSK: a forced data modulation names its waveform family. A QPSK force on
// a link whose SNR picks MC-DPSK negotiates OFDM (it ran "MC-DPSK QPSK"); a DQPSK force on a strong
// link negotiates MC-DPSK.
bool test_forced_modulation_selects_its_waveform() {
    TEST("A forced data modulation selects its waveform family");
    ScopedEnvVar force_mod("ULTRA_FORCE_DATA_MOD");
    ScopedEnvVar force_rate("ULTRA_FORCE_DATA_RATE");
    ScopedEnvVar lock_rate("ULTRA_LOCK_RATE");
    lock_rate.unset();
    auto run = [&](const char* mod, const char* rate, float snr_db, WaveformMode want,
                   Modulation want_mod) -> bool {
        force_mod.set(mod);
        force_rate.set(rate);
        ConnectionConfig config;
        config.auto_accept = true;
        config.mode_capabilities = ModeCapabilities::ALL | ModeCapabilities::PHY_MASK_V1;
        ProtocolEngine a(config);
        ProtocolEngine b(config);
        a.setLocalCallsign("F1ABC");
        b.setLocalCallsign("F2DEF");
        b.setChannelQuality(snr_db, 0.05f, ultra::SNRSource::MCDPSK_IN_BAND, /*data_aided=*/true);
        feedChannel(b, snr_db);
        SimulatedChannel channel(a, b);
        if (!a.connect("F2DEF")) return false;
        channel.run(50, 100);
        return a.isConnected() && b.isConnected() && a.getNegotiatedMode() == want &&
               b.getNegotiatedMode() == want && a.getDataModulation() == want_mod &&
               b.getDataModulation() == want_mod;
    };
    if (!run("QPSK", "R1_2", -2.0f, WaveformMode::OFDM_CHIRP, Modulation::QPSK)) {
        FAIL("a QPSK force on a -2 dB link did not negotiate OFDM_CHIRP QPSK");
    }
    if (!run("DQPSK", "R1_4", 20.0f, WaveformMode::MC_DPSK, Modulation::DQPSK)) {
        FAIL("a DQPSK force on a 20 dB link did not negotiate MC-DPSK DQPSK");
    }
    PASS();
    return true;
}

bool test_environment_force_handshake_precedence() {
    TEST("Environment-forced data rung survives handshake entry policy");

    ScopedEnvVar force_mod("ULTRA_FORCE_DATA_MOD");
    ScopedEnvVar force_rate("ULTRA_FORCE_DATA_RATE");
    ScopedEnvVar lock_rate("ULTRA_LOCK_RATE");
    ScopedEnvVar max_rate("ULTRA_MAX_OFDM_RATE");

    auto make_config = [](bool auto_accept) {
        ConnectionConfig config;
        config.auto_accept = auto_accept;
        config.mode_capabilities =
            ModeCapabilities::OFDM_CHIRP | ModeCapabilities::PHY_MASK_V1;
        config.preferred_mode = WaveformMode::OFDM_CHIRP;
        return config;
    };

    auto verify_pair = [&](bool auto_accept, Modulation expected_mod,
                           CodeRate expected_rate) -> bool {
        ProtocolEngine stationA(make_config(true));
        ProtocolEngine stationB(make_config(auto_accept));
        stationA.setLocalCallsign("W1ABC");
        stationB.setLocalCallsign("K2DEF");
        stationB.setChannelQuality(20.0f, 0.50f,
                                   ultra::SNRSource::MCDPSK_IN_BAND,
                                   /*data_aided=*/true);
        feedChannel(stationB, 20.0f);

        SimulatedChannel channel(stationA, stationB);
        if (!stationA.connect("K2DEF")) return false;
        if (!auto_accept) {
            channel.run(30, 100);
            stationB.acceptCall();
        }
        channel.run(50, 100);

        return stationA.isConnected() && stationB.isConnected() &&
               stationA.getDataModulation() == expected_mod &&
               stationB.getDataModulation() == expected_mod &&
               stationA.getDataCodeRate() == expected_rate &&
               stationB.getDataCodeRate() == expected_rate;
    };

    // This is the exact live diagnostic contract. The valid env request is serialized
    // into CONNECT, survives the weaker automatic MAX ceiling, and is echoed exactly.
    force_mod.set("8PSK");
    force_rate.set("R2_3");
    lock_rate.unset();
    max_rate.set("R1_2");
    if (!verify_pair(/*auto_accept=*/true, Modulation::QAM8, CodeRate::R2_3)) {
        FAIL("auto-accept MAX cap replaced valid env 8PSK R2/3 force");
    }
    if (!verify_pair(/*auto_accept=*/false, Modulation::QAM8, CodeRate::R2_3)) {
        FAIL("manual-accept MAX cap replaced valid env 8PSK R2/3 force");
    }

    // Initiator-only environment force: sendFullConnect resolves it into the wire frame.
    // Remove every live env knob before the responder sees CONNECT; both peers must still
    // converge on the requested profile and the initiator's QSO pin must not depend on
    // the variable remaining exported.
    {
        ProtocolEngine stationA(make_config(true));
        ProtocolEngine stationB(make_config(true));
        stationA.setLocalCallsign("E1ABC");
        stationB.setLocalCallsign("E2DEF");
        stationB.setChannelQuality(20.0f, 0.50f,
                                   ultra::SNRSource::MCDPSK_IN_BAND,
                                   /*data_aided=*/true);
        feedChannel(stationB, 20.0f);
        SimulatedChannel channel(stationA, stationB);
        if (!stationA.connect("E2DEF")) {
            FAIL("initiator-only env-force CONNECT was not queued");
        }
        force_mod.unset();
        force_rate.unset();
        max_rate.unset();
        channel.run(50, 100);
        if (!stationA.isConnected() || !stationB.isConnected() ||
            stationA.getDataModulation() != Modulation::QAM8 ||
            stationB.getDataModulation() != Modulation::QAM8 ||
            stationA.getDataCodeRate() != CodeRate::R2_3 ||
            stationB.getDataCodeRate() != CodeRate::R2_3) {
            FAIL("initiator-only env force was not serialized into CONNECT");
        }
    }

    // The same resolved wire profile must survive CONNECT loss. Retries occur after the
    // environment may have changed, so they must reuse the attempt-scoped outbound force
    // rather than reconstructing the request from static ConnectionConfig.
    force_mod.set("8PSK");
    force_rate.set("R2_3");
    {
        ProtocolEngine stationA(make_config(true));
        ProtocolEngine stationB(make_config(true));
        stationA.setLocalCallsign("L1ABC");
        stationB.setLocalCallsign("L2DEF");
        stationB.setChannelQuality(20.0f, 0.50f,
                                   ultra::SNRSource::MCDPSK_IN_BAND,
                                   /*data_aided=*/true);
        feedChannel(stationB, 20.0f);
        SimulatedChannel channel(stationA, stationB);
        channel.setDropAtoB(true);
        if (!stationA.connect("L2DEF")) {
            FAIL("loss/retry env-force CONNECT was not initiated");
        }
        force_mod.unset();
        force_rate.unset();
        channel.setDropAtoB(false);
        // CONNECT retry cadence is derived from four robust MC-DPSK control-frame
        // airtimes (~34 s with production geometry), so advance past one full interval.
        channel.run(400, 100);
        if (!stationA.isConnected() || !stationB.isConnected() ||
            stationA.getDataModulation() != Modulation::QAM8 ||
            stationB.getDataModulation() != Modulation::QAM8 ||
            stationA.getDataCodeRate() != CodeRate::R2_3 ||
            stationB.getDataCodeRate() != CodeRate::R2_3) {
            FAIL("CONNECT retry discarded the attempt-scoped environment force");
        }
    }

    // Responder-only force: the initial CONNECT is already on the wire with AUTO fields
    // when the responder's local operator profile appears. The ACK must carry explicit
    // force provenance so the initiator pins the same QSO instead of adapting away later.
    force_mod.unset();
    force_rate.unset();
    {
        ProtocolEngine stationA(make_config(true));
        ProtocolEngine stationB(make_config(true));
        stationA.setLocalCallsign("P1ABC");
        stationB.setLocalCallsign("P2DEF");
        stationB.setChannelQuality(20.0f, 0.50f,
                                   ultra::SNRSource::MCDPSK_IN_BAND,
                                   /*data_aided=*/true);
        feedChannel(stationB, 20.0f);
        SimulatedChannel channel(stationA, stationB);
        if (!stationA.connect("P2DEF")) {
            FAIL("responder-only env-force CONNECT was not initiated");
        }
        force_mod.set("8PSK");
        force_rate.set("R2_3");
        if (!environmentForcesDataProfile()) {
            FAIL("responder-only env force was not visible before CONNECT delivery");
        }
        channel.deliver();  // CONNECT reaches B; ProtocolEngine defers its reentrant ACK.
        channel.tick(1);    // Flush the serialized ACK onto the simulated wire, but not to A.
        if (!channel.lastConnectAckForcedFromB()) {
            FAIL("responder-only force was not marked in CONNECT_ACK");
        }
        force_mod.unset();
        force_rate.unset();
        channel.run(50, 100);
        if (!stationA.isConnected() || !stationB.isConnected() ||
            stationA.getDataModulation() != Modulation::QAM8 ||
            stationB.getDataModulation() != Modulation::QAM8 ||
            stationA.getDataCodeRate() != CodeRate::R2_3 ||
            stationB.getDataCodeRate() != CodeRate::R2_3) {
            FAIL("responder-only forced profile did not converge at both endpoints");
        }
    }

    // A mixed valid+invalid environment profile fails atomically.  The valid half must
    // not become an accidental partial force; normal automatic entry receives the
    // conservative QPSK R1/2 first-coherent-group cap.
    force_mod.set("8PSK");
    force_rate.set("R2_3_typo");
    max_rate.unset();
    if (!verify_pair(/*auto_accept=*/true, Modulation::QPSK, CodeRate::R1_2)) {
        FAIL("mixed malformed env profile was applied partially");
    }

    // The serialized force remains the highest-priority interoperability path.  Local
    // invalid env values must neither mask nor reinterpret explicit CONNECT fields.
    ConnectionConfig initiator_config = make_config(true);
    initiator_config.forced_modulation = Modulation::QAM8;
    initiator_config.forced_code_rate = CodeRate::R2_3;
    max_rate.set("R1_2");
    ProtocolEngine stationA(initiator_config);
    ProtocolEngine stationB(make_config(true));
    stationA.setLocalCallsign("N1ABC");
    stationB.setLocalCallsign("N2DEF");
    stationB.setChannelQuality(20.0f, 0.50f,
                               ultra::SNRSource::MCDPSK_IN_BAND,
                               /*data_aided=*/true);
    feedChannel(stationB, 20.0f);
    SimulatedChannel channel(stationA, stationB);
    stationA.connect("N2DEF");
    channel.run(50, 100);
    if (!stationA.isConnected() || !stationB.isConnected() ||
        stationA.getDataModulation() != Modulation::QAM8 ||
        stationB.getDataModulation() != Modulation::QAM8 ||
        stationA.getDataCodeRate() != CodeRate::R2_3 ||
        stationB.getDataCodeRate() != CodeRate::R2_3) {
        FAIL("explicit CONNECT force lost precedence over local entry policy");
    }

    // A rate-only serialized request is still a forced profile. It must bypass MAX,
    // converge at both endpoints, and not be omitted from the responder's forced gate.
    force_mod.unset();
    force_rate.unset();
    ConnectionConfig rate_only_initiator = make_config(true);
    rate_only_initiator.forced_code_rate = CodeRate::R2_3;
    ProtocolEngine rateA(rate_only_initiator);
    ProtocolEngine rateB(make_config(true));
    rateA.setLocalCallsign("R1ABC");
    rateB.setLocalCallsign("R2DEF");
    rateB.setChannelQuality(20.0f, 0.50f,
                            ultra::SNRSource::MCDPSK_IN_BAND,
                            /*data_aided=*/true);
    feedChannel(rateB, 20.0f);
    SimulatedChannel rate_channel(rateA, rateB);
    rateA.connect("R2DEF");
    rate_channel.run(50, 100);
    if (!rateA.isConnected() || !rateB.isConnected() ||
        rateA.getDataCodeRate() != CodeRate::R2_3 ||
        rateB.getDataCodeRate() != CodeRate::R2_3 ||
        rateA.getDataModulation() != rateB.getDataModulation()) {
        FAIL("rate-only CONNECT force was capped or split between endpoints");
    }

    // BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT: a forced modulation the negotiated waveform does not carry
    // (DQPSK/D8PSK, MC-DPSK's family, or QAM256 on the OFDM band) is committed as what the band
    // carries (QPSK) at BOTH ends: the responder's CONNECT_ACK commits it and the initiator checks the
    // ACK through the same rule, so the session neither aborts on a forced-profile conflict nor runs
    // a protocol that prices a modulation the PHY is not running.
    for (const Modulation forced : {Modulation::DQPSK, Modulation::D8PSK, Modulation::QAM256}) {
        ConnectionConfig diff_initiator = make_config(true);
        diff_initiator.forced_modulation = forced;
        ProtocolEngine diffA(diff_initiator);
        ProtocolEngine diffB(make_config(true));
        diffA.setLocalCallsign("D1ABC");
        diffB.setLocalCallsign("D2DEF");
        diffB.setChannelQuality(20.0f, 0.50f, ultra::SNRSource::MCDPSK_IN_BAND,
                                /*data_aided=*/true);
        feedChannel(diffB, 20.0f);
        SimulatedChannel diff_channel(diffA, diffB);
        diffA.connect("D2DEF");
        diff_channel.run(50, 100);
        if (!diffA.isConnected() || !diffB.isConnected() ||
            !isOFDMMode(diffA.getNegotiatedMode()) ||
            diffA.getDataModulation() != Modulation::QPSK ||
            diffB.getDataModulation() != Modulation::QPSK) {
            std::printf("  forced %s: A connected %d mode %s mod %s, B connected %d mod %s\n",
                        modulationToString(forced), diffA.isConnected() ? 1 : 0,
                        waveformModeToString(diffA.getNegotiatedMode()),
                        modulationToString(diffA.getDataModulation()), diffB.isConnected() ? 1 : 0,
                        modulationToString(diffB.getDataModulation()));
            FAIL("a forced modulation the OFDM band does not carry split or aborted the session");
        }
    }

    PASS();
    return true;
}

bool test_nonphysical_snr_sources_do_not_drive_negotiation() {
    TEST("Non-physical SNR sources do not drive negotiation");

    ConnectionConfig config;
    config.auto_accept = true;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("TEST1A");
    stationB.setLocalCallsign("TEST2B");

    stationB.setMeasuredSNR(30.0f, ultra::SNRSource::SYNC_QUALITY);
    stationB.setMeasuredSNR(35.0f, ultra::SNRSource::OFDM_INTERNAL);

    SimulatedChannel channel(stationA, stationB);

    if (!stationA.connect("TEST2B")) {
        FAIL("Connect() returned false");
    }

    channel.run(50, 100);

    if (!stationA.isConnected()) FAIL("Station A did not connect");
    if (!stationB.isConnected()) FAIL("Station B did not connect");
    if (stationB.getMeasuredSNRSource() == ultra::SNRSource::SYNC_QUALITY) {
        FAIL("SYNC_QUALITY was stored as rate-selection SNR");
    }
    if (stationB.getMeasuredSNRSource() == ultra::SNRSource::OFDM_INTERNAL) {
        FAIL("OFDM_INTERNAL was stored as rate-selection SNR");
    }
    if (stationB.getNegotiatedMode() != WaveformMode::MC_DPSK) {
        FAIL("non-physical SNR promoted responder out of MC-DPSK fallback");
    }
    if (stationA.getNegotiatedMode() != WaveformMode::MC_DPSK) {
        FAIL("non-physical SNR promoted initiator out of MC-DPSK fallback");
    }

    PASS();
    return true;
}

bool test_disconnect() {
    TEST("Graceful disconnect");

    ConnectionConfig config;
    config.auto_accept = true;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    bool a_disconnected = false;
    bool b_disconnected = false;

    stationA.setConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state == ConnectionState::DISCONNECTED) a_disconnected = true;
    });

    stationB.setConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state == ConnectionState::DISCONNECTED) b_disconnected = true;
    });

    SimulatedChannel channel(stationA, stationB);

    stationA.connect("K2DEF");
    channel.run(30, 100);

    if (!stationA.isConnected()) FAIL("Not connected");

    stationA.disconnect();
    channel.run(20, 100);

    // The responder intentionally stays connected during a disconnect grace
    // period so it can re-send the final ACK if the initiator retransmits the
    // DISCONNECT. Advance beyond that production grace window before asserting (it scales with
    // the session's control-frame airtime: tens of seconds on MC-DPSK).
    for (int i = 0; i < 300 && !(a_disconnected && b_disconnected); ++i) {
        channel.run(10, 100);
    }

    if (!a_disconnected && stationA.isConnected()) FAIL("A not disconnected");
    if (!b_disconnected && stationB.isConnected()) FAIL("B not disconnected");

    PASS();
    return true;
}

// INV-CALLSIGN-CODEC-001: an 11-character base with an SSID (VP2V/VE2ABC-15) is carried exactly
// through the CONNECT, the data and the close; its DISCONNECT, which cannot hold the base, keys behind
// its IDENT; the short peer's close ACK still names it (SSID-free here) from the frame.
bool test_long_callsign_session() {
    TEST("An 11-character callsign with SSID: connect, data, close with its IDENT");
    const std::string kLong = "VP2V/VE2ABC-15";
    const std::string kShort = "W1AW";
    ConnectionConfig config;
    config.auto_accept = true;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign(kLong);
    stationB.setLocalCallsign(kShort);

    bool a_disconnected = false, b_disconnected = false;
    stationA.setConnectionChangedCallback([&](ConnectionState st, const std::string&) {
        if (st == ConnectionState::DISCONNECTED) a_disconnected = true;
    });
    stationB.setConnectionChangedCallback([&](ConnectionState st, const std::string&) {
        if (st == ConnectionState::DISCONNECTED) b_disconnected = true;
    });
    std::vector<std::string> a_heard_ids, b_heard_ids;
    stationA.setStationIdCallback([&](const std::string& call) { a_heard_ids.push_back(call); });
    stationB.setStationIdCallback([&](const std::string& call) { b_heard_ids.push_back(call); });
    // The transmitter's stand-in: an IDENT handed over is keyed ahead of the next frame (here: handed
    // to the peer at once); an empty one withdraws it.
    std::vector<Bytes> a_leads;
    bool a_closing = false;
    int a_teardown_leads = 0, b_leads = 0;
    stationA.setStationIdLeadCallback([&](const Bytes& ident) -> uint32_t {
        if (ident.empty()) return 0;
        a_leads.push_back(ident);
        if (a_closing) ++a_teardown_leads;
        return 1800;
    });
    stationB.setStationIdLeadCallback([&](const Bytes& ident) -> uint32_t {
        if (!ident.empty()) ++b_leads;
        return ident.empty() ? 0 : 1800;
    });
    std::vector<std::pair<std::string, std::string>> received;
    stationB.setMessageReceivedCallback([&](const std::string& from, const std::string& text) {
        received.emplace_back(from, text);
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect(kShort);
    channel.run(80, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("not connected");
    if (stationB.getRemoteCallsign() != kLong) FAIL("B knows its peer as '" + stationB.getRemoteCallsign() + "'");
    if (stationA.getRemoteCallsign() != kShort) FAIL("A knows its peer as '" + stationA.getRemoteCallsign() + "'");

    if (!stationA.sendMessage("hello")) FAIL("sendMessage() returned false");
    for (int i = 0; i < 1500 && received.empty(); ++i) channel.run(1, 25);
    if (received.size() != 1 || received.front().first != kLong || received.front().second != "hello") {
        FAIL("the message did not arrive from the full callsign");
    }

    a_closing = true;
    const size_t leads_before = a_leads.size();
    stationA.disconnect();
    for (size_t k = leads_before; k < a_leads.size(); ++k) stationB.onRxData(a_leads[k]);  // keyed ahead
    for (int i = 0; i < 300 && !(a_disconnected && b_disconnected); ++i) channel.run(10, 100);

    std::printf("[A teardown IDENT leads=%d, B leads=%d, B heard:", a_teardown_leads, b_leads);
    for (const auto& c : b_heard_ids) std::printf(" %s", c.c_str());
    std::printf("; A heard:");
    for (const auto& c : a_heard_ids) std::printf(" %s", c.c_str());
    std::printf("] ");
    if (a_teardown_leads < 1) FAIL("the long callsign's DISCONNECT went without its IDENT");
    if (b_leads != 0) FAIL("the short callsign keyed a teardown IDENT it does not need");
    if (std::find(b_heard_ids.begin(), b_heard_ids.end(), kLong) == b_heard_ids.end()) {
        FAIL("B never heard the full callsign identify");
    }
    if (std::find(a_heard_ids.begin(), a_heard_ids.end(), kShort) == a_heard_ids.end()) {
        FAIL("A never heard W1AW's close ACK identify it");
    }
    if (!a_disconnected || !b_disconnected) FAIL("the close did not complete");
    PASS();
    return true;
}

bool test_disconnected_disconnect_does_not_emit_stale_state() {
    TEST("Disconnected close request does not emit stale DISCONNECTING state");

    ProtocolEngine station;
    station.setLocalCallsign("W1ABC");

    std::vector<ConnectionState> states;
    station.setConnectionChangedCallback(
        [&](ConnectionState state, const std::string&) { states.push_back(state); });

    station.disconnect();

    if (station.getState() != ConnectionState::DISCONNECTED) {
        FAIL("No-op disconnect changed the underlying connection state");
    }
    if (std::find(states.begin(), states.end(), ConnectionState::DISCONNECTING) !=
        states.end()) {
        FAIL("ProtocolEngine emitted DISCONNECTING after a terminal/no-op close");
    }

    PASS();
    return true;
}

bool test_teardown_purges_earlier_deferred_protocol_tx() {
    TEST("Teardown purges non-close TX queued earlier in the same RX callback");

    ConnectionConfig config;
    config.auto_accept = true;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    SimulatedChannel channel(stationA, stationB);
    if (!stationA.connect("K2DEF")) {
        FAIL("Connection setup did not start");
    }
    channel.run(50, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection setup did not complete");
    }

    std::vector<Bytes> emitted;
    stationB.setTxDataCallback(
        [&](const Bytes& data, bool) { emitted.push_back(data); });

    const Bytes mode_change = v2::ControlFrame::makeModeChange(
        "W1ABC", "K2DEF", 77, Modulation::QPSK, CodeRate::R1_2,
        20.0f, 0.50f, 0).serialize();
    const Bytes disconnect =
        v2::ControlFrame::makeDisconnect("W1ABC", "K2DEF").serialize();
    Bytes same_callback = mode_change;
    same_callback.insert(same_callback.end(), disconnect.begin(), disconnect.end());

    // MODE_CHANGE first queues an ordinary ACK because onRxData() defers host TX.
    // DISCONNECT later in this same callback activates teardown and must evict it,
    // while retaining the sentinel close ACK generated for the second frame.
    stationB.onRxData(same_callback, true);
    stationB.tick(1);

    if (emitted.size() != 1) {
        FAIL("Deferred non-close response escaped (or close ACK was lost)");
    }
    const auto header = v2::parseHeader(emitted.front());
    if (!header.valid || header.type != v2::FrameType::ACK ||
        header.seq != v2::DISCONNECT_SEQ) {
        FAIL("Only the reserved DISCONNECT ACK may survive teardown activation");
    }

    PASS();
    return true;
}

bool test_crossed_disconnect_converges_without_acks() {
    TEST("Crossed disconnect converges through mutual-close grace");

    ConnectionConfig config;
    config.auto_accept = true;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Stations did not connect");
    }
    if (!stationA.isInitiator() || stationB.isInitiator()) {
        FAIL("Connection teardown ownership role is wrong");
    }

    // Both operators close before either request arrives. Drop every ACK for the
    // reserved DISCONNECT sequence: the two decoded close requests must themselves
    // be sufficient to converge, without phase-locked DISCONNECT retransmissions.
    channel.setDropDisconnectAcks(true);
    stationA.disconnect();
    stationB.disconnect();
    channel.run(2, 100);

    if (stationA.getState() != ConnectionState::DISCONNECTING ||
        stationB.getState() != ConnectionState::DISCONNECTING) {
        FAIL("Crossed close did not enter mutual DISCONNECTING grace");
    }

    // The grace scales with the session's control-frame airtime (tens of seconds on MC-DPSK).
    for (int i = 0; i < 300 && !(stationA.getState() == ConnectionState::DISCONNECTED &&
                                 stationB.getState() == ConnectionState::DISCONNECTED);
         ++i) {
        channel.run(10, 100);
    }

    if (stationA.getState() != ConnectionState::DISCONNECTED ||
        stationB.getState() != ConnectionState::DISCONNECTED) {
        FAIL("Crossed close did not converge after responder grace");
    }
    if (channel.getDisconnectCountA() != 1 || channel.getDisconnectCountB() != 1) {
        FAIL("Local DISCONNECT retransmitted after peer close intent was decoded");
    }
    if (channel.getDisconnectAckCountA() != 1 ||
        channel.getDisconnectAckCountB() != 1) {
        FAIL("Crossed close must use one reactive ACK without symmetric repeat trains");
    }
    if (stationA.getStats().disconnects != 1 || stationB.getStats().disconnects != 1) {
        FAIL("Crossed close was double-counted in disconnect statistics");
    }

    PASS();
    return true;
}

bool test_manual_accept() {
    TEST("Manual call accept: a full handshake, both ends on PHY_MASK_V1");

    ConnectionConfig config;
    config.auto_accept = false;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    std::vector<std::string> notices;
    stationB.setIncomingCallCallback([&](const std::string& from) { notices.push_back(from); });

    SimulatedChannel channel(stationA, stationB);

    stationA.connect("K2DEF");
    channel.run(30, 100);

    if (notices != std::vector<std::string>{"W1ABC"}) FAIL("expected one incoming-call notice");
    if (stationB.isConnected()) FAIL("B answered before its operator");

    if (!stationB.acceptCall()) FAIL("acceptCall refused a parked call");
    channel.run(30, 100);

    if (!stationA.isConnected()) FAIL("A not connected after accept");
    if (!stationB.isConnected()) FAIL("B not connected after accept");
    // BUG-MANUAL-ACCEPT-DIVERGED: the old manual CONNECT_ACK never carried PHY_MASK_V1, so the
    // initiator ran one interleaver and the responder the other.
    if (!stationA.isPhyMaskV1Negotiated() || !stationB.isPhyMaskV1Negotiated()) {
        FAIL("the two ends disagree on PHY_MASK_V1 after a manual accept");
    }
    if (notices != std::vector<std::string>{"W1ABC", ""}) {
        FAIL("the prompt was not withdrawn after the answer");
    }
    if (stationB.hasParkedCall()) FAIL("the answered call is still parked");

    PASS();
    return true;
}

// A caller's CONNECT as Connection::sendFullConnect builds it; hash_only leaves the callsign off.
Bytes callerConnect(const std::string& src, const std::string& dst, bool hash_only = false) {
    const ConnectionConfig defaults;
    auto frame = v2::ConnectFrame::makeConnect(src, dst, defaults.mode_capabilities,
                                               static_cast<uint8_t>(defaults.preferred_mode),
                                               static_cast<uint8_t>(defaults.forced_modulation),
                                               static_cast<uint8_t>(defaults.forced_code_rate));
    if (hash_only) {
        std::memset(frame.src_callsign, 0, sizeof(frame.src_callsign));
    }
    return frame.serialize();
}

std::string hashName(const std::string& call) {
    char name[16];
    std::snprintf(name, sizeof(name), "0x%06X", static_cast<unsigned>(v2::hashCallsign(call)));
    return name;
}

// One answering station on its own: what it keys and what its operator is told.
struct AnsweringStation {
    static ConnectionConfig configFor(bool auto_accept) {
        ConnectionConfig config;
        config.auto_accept = auto_accept;
        return config;
    }

    explicit AnsweringStation(bool auto_accept) : engine(configFor(auto_accept)) {
        engine.setLocalCallsign("K2DEF");
        engine.setChannelQuality(20.0f, 0.50f, ultra::SNRSource::MCDPSK_IN_BAND,
                                 /*data_aided=*/true);
        feedChannel(engine, 20.0f);
        engine.setTxDataCallback([this](const Bytes& data, bool) {
            ++frames_keyed;
            if (auto frame = v2::ConnectFrame::deserialize(data)) {
                answers.push_back(*frame);
                events.push_back(std::string("tx ") + v2::frameTypeToString(frame->type));
            }
        });
        engine.setIncomingCallCallback([this](const std::string& from) { notices.push_back(from); });
        engine.setConnectionChangedCallback([this](ConnectionState state, const std::string&) {
            if (state == ConnectionState::CONNECTED) {
                events.push_back("CONNECTED");
            }
        });
    }

    // The operator's answer, keyed (as an automatic answer is) on the engine's next tick.
    bool accept() {
        const bool taken = engine.acceptCall();
        engine.tick(0);
        return taken;
    }
    bool reject() {
        const bool taken = engine.rejectCall();
        engine.tick(0);
        return taken;
    }

    void hear(const Bytes& frame) {
        engine.onRxData(frame);
        engine.tick(0);  // keys what the reception queued
    }

    void wait(uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 100) {
            engine.tick(std::min<uint32_t>(100u, ms - t));
        }
    }

    ProtocolEngine engine;
    std::vector<v2::ConnectFrame> answers;  // CONNECT_ACK / CONNECT_NAK keyed
    int frames_keyed = 0;
    std::vector<std::string> notices;       // incoming-call callback ("" = withdrawn)
    std::vector<std::string> events;        // "CONNECTED" and "tx <frame type>", in order
};

bool test_manual_accept_answers_like_auto_accept() {
    TEST("Manual accept answers a CONNECT exactly as auto-accept does");

    const Bytes connect = callerConnect("W1ABC", "K2DEF");
    AnsweringStation automatic(true);
    AnsweringStation manual(false);
    automatic.hear(connect);
    manual.hear(connect);

    if (automatic.answers.size() != 1 ||
        automatic.answers[0].type != v2::FrameType::CONNECT_ACK) {
        FAIL("auto-accept did not answer with one CONNECT_ACK");
    }
    if (manual.frames_keyed != 0) FAIL("manual accept keyed before its operator answered");
    if (manual.notices != std::vector<std::string>{"W1ABC"}) FAIL("expected one notice, W1ABC");
    if (manual.engine.isPhyMaskV1Negotiated()) FAIL("PHY_MASK_V1 set while the call is parked");

    manual.wait(1000);
    if (!manual.accept()) FAIL("acceptCall refused a parked call");
    if (manual.answers.size() != 1 || manual.answers[0].type != v2::FrameType::CONNECT_ACK) {
        FAIL("an accept inside the window did not answer at once with one CONNECT_ACK");
    }

    const auto& a = automatic.answers[0];
    const auto& m = manual.answers[0];
    if (m.dst_hash != a.dst_hash || m.dst_hash != v2::hashCallsign("W1ABC")) {
        FAIL("CONNECT_ACK addressed to another station");
    }
    if (m.negotiated_mode != a.negotiated_mode) FAIL("waveform differs from auto-accept");
    if (m.initial_modulation != a.initial_modulation) FAIL("modulation differs from auto-accept");
    if (m.initial_code_rate != a.initial_code_rate) FAIL("code rate differs from auto-accept");
    if (m.data_frame_cw_count != a.data_frame_cw_count) FAIL("cw count differs from auto-accept");
    if (m.ladder_rung_id != a.ladder_rung_id) FAIL("rung id differs from auto-accept");
    if (!a.phy_mask_v1_capability || !m.phy_mask_v1_capability) {
        FAIL("CONNECT_ACK without PHY_MASK_V1");
    }
    if (!automatic.engine.isPhyMaskV1Negotiated() || !manual.engine.isPhyMaskV1Negotiated()) {
        FAIL("responder did not negotiate PHY_MASK_V1");
    }
    if (manual.engine.getState() != automatic.engine.getState()) {
        FAIL("manual accept left the responder in another state");
    }
    if (manual.notices != std::vector<std::string>{"W1ABC", ""}) {
        FAIL("the prompt was not withdrawn after the answer");
    }
    // The CONNECT_ACK leaves once the responder is CONNECTED, as auto-accept's does. Keyed before,
    // the GUI's pre-connection carrier sense held it and dropped it as a stale probe.
    const std::vector<std::string> order{"CONNECTED", "tx CONNECT_ACK"};
    if (automatic.events != order) FAIL("auto-accept: CONNECTED, then the CONNECT_ACK");
    if (manual.events != order) FAIL("manual accept keyed its CONNECT_ACK before CONNECTED");

    PASS();
    return true;
}

bool test_manual_accept_hash_only_caller() {
    TEST("A hash-only CONNECT is accepted and rejected by its hash");

    const Bytes connect = callerConnect("W1ABC", "K2DEF", /*hash_only=*/true);
    const uint32_t caller_hash = v2::hashCallsign("W1ABC");

    AnsweringStation accepting(false);
    accepting.hear(connect);
    if (accepting.notices != std::vector<std::string>{hashName("W1ABC")}) {
        FAIL("a hash-only caller must be shown by its hash");
    }
    if (!accepting.accept()) FAIL("acceptCall refused a hash-only call");
    if (accepting.answers.size() != 1 ||
        accepting.answers[0].type != v2::FrameType::CONNECT_ACK ||
        accepting.answers[0].dst_hash != caller_hash) {
        FAIL("the CONNECT_ACK must go to the caller's hash (was \"REMOTE\")");
    }

    AnsweringStation rejecting(false);
    rejecting.hear(connect);
    if (!rejecting.reject()) FAIL("rejectCall refused a hash-only call");
    if (rejecting.answers.size() != 1 ||
        rejecting.answers[0].type != v2::FrameType::CONNECT_NAK ||
        rejecting.answers[0].dst_hash != caller_hash) {
        FAIL("the CONNECT_NAK must go to the caller's hash");
    }
    if (rejecting.engine.isConnected() || rejecting.engine.hasParkedCall()) {
        FAIL("a rejected call left a session or a parked call");
    }
    if (rejecting.notices != std::vector<std::string>{hashName("W1ABC"), ""}) {
        FAIL("the prompt was not withdrawn after the reject");
    }

    PASS();
    return true;
}

bool test_manual_accept_answer_window() {
    TEST("Manual accept: at once inside the caller's window, else on its next CONNECT");

    const Bytes connect = callerConnect("W1ABC", "K2DEF");
    AnsweringStation now(false);
    const uint32_t window_ms = now.engine.parkedCallAnswerWindowMs();
    const uint32_t limit_ms = now.engine.parkedCallSilenceLimitMs();
    // interval - 3A with interval = 4A + 30: one handshake frame plus a poll (~5 s wideband).
    if (window_ms < 1000 || window_ms >= limit_ms) FAIL("implausible answer window");

    now.hear(connect);
    now.wait(window_ms - 100);
    now.hear(connect);  // a retry while the operator decides: no second prompt
    if (now.notices.size() != 1) FAIL("a retry of the parked call prompted again");
    if (!now.accept() || now.answers.size() != 1) {
        FAIL("an accept inside the window must answer at once");
    }

    for (const bool accept : {true, false}) {
        AnsweringStation late(false);
        late.hear(connect);
        late.wait(window_ms + 200);
        const bool decided = accept ? late.accept() : late.reject();
        if (!decided) FAIL("the decision on a parked call was refused");
        late.wait(5000);
        if (late.frames_keyed != 0) {
            FAIL("an answer past the window keyed while the caller may be keying its retry");
        }
        if (!late.engine.hasParkedCall()) FAIL("the decided call must wait for the next CONNECT");
        late.hear(connect);  // the caller's retry
        const auto expected =
            accept ? v2::FrameType::CONNECT_ACK : v2::FrameType::CONNECT_NAK;
        if (late.answers.size() != 1 || late.answers[0].type != expected) {
            FAIL("the decision was not keyed on the caller's next CONNECT");
        }
        if (late.notices != std::vector<std::string>{"W1ABC", ""}) {
            FAIL("expected the prompt, then its withdrawal");
        }
    }

    PASS();
    return true;
}

bool test_manual_accept_parked_call_expires() {
    TEST("A parked call whose caller falls silent is withdrawn");

    const Bytes connect = callerConnect("W1ABC", "K2DEF");
    AnsweringStation station(false);
    const uint32_t limit_ms = station.engine.parkedCallSilenceLimitMs();
    station.hear(connect);
    station.wait(limit_ms - 1000);
    station.hear(connect);  // a retry restarts the silence
    station.wait(limit_ms - 1000);
    if (!station.engine.hasParkedCall()) FAIL("a call whose caller still retries was dropped");
    station.wait(2000);
    if (station.engine.hasParkedCall()) FAIL("a call silent past the limit is still parked");
    if (station.notices != std::vector<std::string>{"W1ABC", ""}) {
        FAIL("an expired call must be withdrawn with an empty notice");
    }
    if (station.accept()) FAIL("acceptCall took an expired call");
    if (station.frames_keyed != 0) FAIL("an expired call keyed something");

    PASS();
    return true;
}

bool test_manual_accept_one_call_at_a_time() {
    TEST("A second caller is not answered while a call waits for the operator");

    AnsweringStation station(false);
    station.hear(callerConnect("W1ABC", "K2DEF"));
    station.hear(callerConnect("N3XYZ", "K2DEF"));
    if (station.frames_keyed != 0) FAIL("the second caller was answered");
    if (station.notices != std::vector<std::string>{"W1ABC"}) FAIL("the second caller prompted");
    if (!station.accept()) FAIL("acceptCall refused the first call");
    if (station.answers.size() != 1 ||
        station.answers[0].dst_hash != v2::hashCallsign("W1ABC")) {
        FAIL("the accept must answer the first caller");
    }

    PASS();
    return true;
}

bool test_manual_accept_withdrawn_by_own_call_or_auto_accept() {
    TEST("A parked call is withdrawn by our own call, answered when auto-accept returns");

    const Bytes connect = callerConnect("W1ABC", "K2DEF");
    AnsweringStation calling(false);
    calling.hear(connect);
    if (!calling.engine.connect("N3XYZ")) FAIL("connect() refused");
    if (calling.engine.hasParkedCall()) FAIL("connect() kept the parked call");
    if (calling.notices != std::vector<std::string>{"W1ABC", ""}) {
        FAIL("connect() must withdraw the prompt");
    }
    if (calling.accept()) FAIL("acceptCall took a withdrawn call");

    AnsweringStation turned_on(false);
    turned_on.hear(connect);
    turned_on.engine.setAutoAccept(true);
    turned_on.hear(connect);  // the caller's retry, answered by auto-accept
    if (turned_on.answers.size() != 1 ||
        turned_on.answers[0].type != v2::FrameType::CONNECT_ACK) {
        FAIL("auto-accept did not answer the retry");
    }
    if (turned_on.engine.hasParkedCall() ||
        turned_on.notices != std::vector<std::string>{"W1ABC", ""}) {
        FAIL("the call answered automatically must leave no prompt");
    }

    PASS();
    return true;
}

// ============================================================================
// Capability Negotiation Tests
// ============================================================================

bool test_phy_mask_v1_negotiation() {
    TEST("PHY_MASK_V1 negotiation gates CarrierLDPC");

    ConnectionConfig modern;
    modern.auto_accept = true;

    ProtocolEngine stationA(modern);
    ProtocolEngine stationB(modern);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    bool a_enabled = false;
    bool b_enabled = false;
    stationA.setPhyMaskV1NegotiatedCallback([&](bool enabled) { a_enabled = enabled; });
    stationB.setPhyMaskV1NegotiatedCallback([&](bool enabled) { b_enabled = enabled; });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(50, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("modern stations did not connect");
    if (!stationA.isPhyMaskV1Negotiated() || !stationB.isPhyMaskV1Negotiated()) {
        FAIL("modern stations did not negotiate PHY_MASK_V1");
    }
    if (!a_enabled || !b_enabled) FAIL("PHY_MASK_V1 callback not raised on both sides");

    ConnectionConfig legacy = modern;
    legacy.mode_capabilities = ModeCapabilities::ALL;

    ProtocolEngine stationC(modern);
    ProtocolEngine stationD(legacy);
    stationC.setLocalCallsign("W3ABC");
    stationD.setLocalCallsign("K4DEF");

    bool legacy_enabled = false;
    stationC.setPhyMaskV1NegotiatedCallback([&](bool enabled) { legacy_enabled = legacy_enabled || enabled; });
    stationD.setPhyMaskV1NegotiatedCallback([&](bool enabled) { legacy_enabled = legacy_enabled || enabled; });

    SimulatedChannel legacy_channel(stationC, stationD);
    stationC.connect("K4DEF");
    legacy_channel.run(50, 100);

    if (!stationC.isConnected() || !stationD.isConnected()) FAIL("legacy pair did not connect");
    if (stationC.isPhyMaskV1Negotiated() || stationD.isPhyMaskV1Negotiated()) {
        FAIL("PHY_MASK_V1 negotiated with legacy peer");
    }
    if (legacy_enabled) FAIL("PHY_MASK_V1 callback enabled with legacy peer");

    PASS();
    return true;
}

// ============================================================================
// Binary stream / TNC-facing API Tests
// ============================================================================

bool test_physical_turn_provenance_stays_on_input_boundary() {
    TEST("Physical-turn provenance stays on the modem input boundary");

    ConnectionConfig config;
    config.auto_accept = true;
    config.mode_capabilities = ModeCapabilities::OFDM_CHIRP;
    config.preferred_mode = WaveformMode::OFDM_CHIRP;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    stationB.setMeasuredSNR(20.0f, ultra::SNRSource::OFDM_BROADBAND);
    feedChannel(stationB, 20.0f);

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(50, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection not established");
    }

    std::vector<bool> ack_provenance;
    stationB.setTransmitToneBurstAckCallback(
        [&](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&,
            bool physical_complete) {
            ack_provenance.push_back(physical_complete);
        });

    auto make_frame = [&](uint16_t seq, uint8_t flags) {
        auto frame = v2::makeFixedDataFrame(
            "W1ABC", "K2DEF", seq, Bytes{0x42}, stationB.getDataCodeRate());
        frame.flags |= flags;
        return frame.serialize();
    };

    // A frame split across two onRxData calls inherits proof only from the call
    // that supplies its physical end boundary.
    const Bytes split = make_frame(0, v2::Flags::MORE_FRAG);
    const size_t cut = split.size() / 2;
    stationB.onRxData(Bytes(split.begin(), split.begin() + cut), false);
    stationB.onRxData(Bytes(split.begin() + cut, split.end()), true);
    if (ack_provenance.size() != 1 || !ack_provenance.back()) {
        FAIL("Split frame did not receive exactly one physical-boundary ACK");
    }

    // With two complete frames in one callback, only the final parsed frame ends
    // the physical input. FINAL makes the first frame emit an observable ordinary
    // ACK; the second is the single physically-complete boundary ACK.
    const size_t before_concat = ack_provenance.size();
    Bytes concat = make_frame(1, v2::Flags::FINAL);
    const Bytes second = make_frame(2, v2::Flags::MORE_FRAG);
    concat.insert(concat.end(), second.begin(), second.end());
    stationB.onRxData(concat, true);
    if (ack_provenance.size() != before_concat + 2 ||
        ack_provenance[before_concat] || !ack_provenance[before_concat + 1]) {
        FAIL("Concatenated input leaked physical provenance to a non-final member");
    }

    // A malformed physical callback must not leave a sticky bit that a later,
    // unrelated ordinary frame can inherit.
    stationB.onRxData(Bytes{0x00, 0x01}, true);
    const size_t before_ordinary = ack_provenance.size();
    stationB.onRxData(make_frame(3, v2::Flags::FINAL), false);
    if (ack_provenance.size() != before_ordinary + 1 || ack_provenance.back()) {
        FAIL("Malformed input leaked physical provenance to a later frame");
    }

    PASS();
    return true;
}

// BUG-MCDPSK-TAIL-LOST-NO-ACK: the receiver acknowledges a burst at its end-of-turn frame and keeps
// the in-order frames before it silent (one keyup per turn). When that frame is lost, the frames it
// did decode went unanswered until the sender's timeout resent them (GUI Good -6 dB 16-FSK R1/4, seed
// 42: 40 s per lost tail). The decoder now reports such a burst at its end and the protocol answers.
bool test_burst_tail_lost_acknowledges_delivered_frames() {
    TEST("A burst whose end-of-turn frame was lost is acknowledged at its end");

    ConnectionConfig config;
    config.auto_accept = true;
    config.mode_capabilities = ModeCapabilities::OFDM_CHIRP;
    config.preferred_mode = WaveformMode::OFDM_CHIRP;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    stationB.setMeasuredSNR(20.0f, ultra::SNRSource::OFDM_BROADBAND);
    feedChannel(stationB, 20.0f);

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(50, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection not established");
    }

    std::vector<bool> acks;
    stationB.setTransmitToneBurstAckCallback(
        [&](const ultra::waveform::tone_burst_ack::ToneBurstAckPayload&, bool physical_complete) {
            acks.push_back(physical_complete);
        });
    auto make_frame = [&](uint16_t seq, uint8_t flags) {
        auto frame = v2::makeFixedDataFrame(
            "W1ABC", "K2DEF", seq, Bytes{0x42}, stationB.getDataCodeRate());
        frame.flags |= flags;
        return frame.serialize();
    };

    // A three-frame burst: frames 1 and 2 decode (a frame follows each), frame 3 - the one with
    // PHYSICAL_BURST_END - is lost. Nothing answers the two (the mechanism).
    stationB.onRxData(make_frame(0, v2::Flags::MORE_FRAG), false);
    stationB.onRxData(make_frame(1, v2::Flags::MORE_FRAG), false);
    if (!acks.empty()) {
        FAIL("In-order mid-burst frames were acknowledged before the burst ended");
    }

    // The decoder reports the burst's end: exactly one ACK, a turn's end.
    stationB.onMcDpskBurstTailLost(2);
    if (acks.size() != 1 || !acks.back()) {
        FAIL("The burst whose tail was lost got no end-of-turn ACK");
    }
    // Reported again with nothing new: no second keyup.
    stationB.onMcDpskBurstTailLost(2);
    if (acks.size() != 1) {
        FAIL("A tail report with nothing new since the ACK keyed another");
    }

    // A message tail (FINAL) is answered at once; a tail report after it adds no ACK.
    stationB.onRxData(make_frame(2, v2::Flags::FINAL), false);
    const size_t after_final = acks.size();
    if (after_final != 2) {
        FAIL("The FINAL frame was not acknowledged at once");
    }
    stationB.onMcDpskBurstTailLost(1);
    if (acks.size() != after_final) {
        FAIL("A tail report after an ACK that answered every frame keyed another");
    }

    PASS();
    return true;
}

bool test_binary_fragment_reassembly_single_callback() {
    TEST("Binary fragment reassembly emits one data callback");

    ConnectionConfig config;
    config.auto_accept = true;
    config.mode_capabilities = ModeCapabilities::OFDM_CHIRP;
    config.preferred_mode = WaveformMode::OFDM_CHIRP;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    int data_callbacks = 0;
    int message_callbacks = 0;
    bool saw_more_data = false;
    Bytes received;

    stationB.setDataReceivedCallback([&](const Bytes& data, bool more_data) {
        data_callbacks++;
        saw_more_data = saw_more_data || more_data;
        received = data;
    });
    stationB.setMessageReceivedCallback([&](const std::string&, const std::string&) {
        message_callbacks++;
    });

    SimulatedChannel channel(stationA, stationB);

    stationA.connect("K2DEF");
    channel.run(50, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");

    Bytes payload(1024);
    payload[0] = static_cast<uint8_t>(PayloadType::FILE_START);
    payload[1] = static_cast<uint8_t>(PayloadType::FILE_DATA);
    payload[2] = static_cast<uint8_t>(PayloadType::FILE_BLOCK);
    for (size_t i = 3; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37 + 11) & 0xFF);
    }

    if (!stationA.sendBinary(payload)) FAIL("sendBinary() returned false");

    for (int i = 0; i < 300 && data_callbacks == 0; ++i) {
        channel.run(1, 50);
    }
    channel.run(60, 50);

    if (data_callbacks != 1) {
        std::cout << "(callbacks " << data_callbacks << ") ";
        FAIL("Expected exactly one reassembled data callback");
    }
    if (saw_more_data) FAIL("Data callback should only receive complete payloads");
    if (message_callbacks != 0) FAIL("Binary payload should not be delivered as text");
    if (received != payload) FAIL("Reassembled binary payload mismatch");

    PASS();
    return true;
}

bool test_send_binary_roundtrip_arbitrary_bytes() {
    TEST("sendBinary roundtrip preserves arbitrary bytes");

    ConnectionConfig config;
    config.auto_accept = true;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    stationB.setMeasuredSNR(25.0f);  // Keep this byte-preservation test on OFDM.
    feedChannel(stationB, 25.0f);

    Bytes received;
    stationB.setDataReceivedCallback([&](const Bytes& data, bool more_data) {
        if (!more_data) {
            received = data;
        }
    });

    SimulatedChannel channel(stationA, stationB);

    stationA.connect("K2DEF");
    channel.run(50, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");

    Bytes payload;
    payload.reserve(260);
    payload.push_back(static_cast<uint8_t>(PayloadType::FILE_START));
    payload.push_back(0x00);
    payload.push_back(0xFF);
    payload.push_back(static_cast<uint8_t>(PayloadType::FILE_DATA));
    payload.push_back(static_cast<uint8_t>(PayloadType::FILE_BLOCK));
    for (int i = 0; i < 255; ++i) {
        payload.push_back(static_cast<uint8_t>(i));
    }

    if (!stationA.sendBinary(payload)) FAIL("sendBinary() returned false");

    for (int i = 0; i < 360 && received.empty(); ++i) {
        channel.run(1, 50);
    }

    if (received != payload) FAIL("Binary roundtrip payload mismatch");

    PASS();
    return true;
}

bool test_forced_tiny_capacity_text_message_roundtrip_and_status() {
    TEST("255-byte text message fragments exactly at tiny negotiated capacity");

    ConnectionConfig config;
    config.auto_accept = true;
    config.mode_capabilities = ModeCapabilities::OFDM_CHIRP;
    config.preferred_mode = WaveformMode::OFDM_CHIRP;

    // One codeword per frame through the forced-frame-size knob (ULTRA_FRAME_CW), which both
    // ends apply at connect (responder bootstrap, initiator CONNECT_ACK).
    ScopedEnvVar frame_cw("ULTRA_FRAME_CW");
    frame_cw.set("1");
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    stationA.setForcedModulation(Modulation::QPSK);
    stationA.setForcedCodeRate(CodeRate::R1_4);  // QPSK R1/4 cw1: the smallest production geometry
    int stationA_cw = 0;
    int stationB_cw = 0;
    stationA.setDataModeChangedCallback(
        [&](Modulation, CodeRate, int cw, float, float, int, int, bool) { stationA_cw = cw; });
    stationB.setDataModeChangedCallback(
        [&](Modulation, CodeRate, int cw, float, float, int, int, bool) { stationB_cw = cw; });

    std::vector<std::pair<std::string, std::string>> received;
    std::vector<Connection::MessageTxStatusEvent> statuses;
    stationB.setMessageReceivedCallback(
        [&](const std::string& from, const std::string& text) {
            received.emplace_back(from, text);
        });
    stationA.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
        });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(80, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection not established");
    }
    if (stationA.getDataCodeRate() != CodeRate::R1_4 || stationA_cw != 1 || stationB_cw != 1) {
        FAIL("Tiny forced data geometry was not negotiated");
    }

    const std::string payload(255, 'M');
    if (!stationA.sendMessage(payload)) FAIL("sendMessage() returned false");
    for (int i = 0; i < 1500 && received.empty(); ++i) {
        channel.run(1, 25);
    }
    channel.run(20, 25);

    if (received.size() != 1 || received.front().first != "W1ABC" ||
        received.front().second != payload) {
        FAIL("Fragmented 255-byte text message was not delivered exactly once and byte-exact");
    }
    int submitted = 0;
    int delivered = 0;
    for (const auto& event : statuses) {
        if (event.text != payload || event.remote_call != "K2DEF") continue;
        submitted += event.status == Connection::MessageTxStatus::SUBMITTED ? 1 : 0;
        delivered += event.status == Connection::MessageTxStatus::DELIVERED ? 1 : 0;
    }
    if (submitted != 1 || delivered != 1) {
        FAIL("Fragmented text message did not publish one SUBMITTED and one DELIVERED result");
    }

    PASS();
    return true;
}

bool test_message_status_dispatch_allows_ordered_reentrant_reset() {
    TEST("Message status FIFO survives reentrant ProtocolEngine reset");

    ConnectionConfig config;
    config.auto_accept = true;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(80, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection not established");
    }

    std::vector<Connection::MessageTxStatusEvent> statuses;
    bool reset_from_submitted = false;
    stationA.setMessageTxStatusCallback(
        [&](const Connection::MessageTxStatusEvent& event) {
            statuses.push_back(event);
            if (!reset_from_submitted &&
                event.status == Connection::MessageTxStatus::SUBMITTED) {
                reset_from_submitted = true;
                // This re-enters the engine while its callback dispatcher is
                // active. FAILED must append behind SUBMITTED, never overtake it
                // or deadlock on the non-recursive state mutex.
                stationA.reset();
            }
        });

    const int tx_before = channel.getTxCountA();
    if (!stationA.sendMessage("engine-reset-after-submit")) {
        FAIL("sendMessage() returned false");
    }
    if (channel.getTxCountA() != tx_before + 1) {
        FAIL("Physical DATA handoff did not complete before SUBMITTED callback");
    }
    if (!reset_from_submitted || stationA.getState() != ConnectionState::DISCONNECTED) {
        FAIL("Reentrant reset did not leave ProtocolEngine disconnected");
    }
    if (statuses.size() != 2 ||
        statuses[0].status != Connection::MessageTxStatus::SUBMITTED ||
        statuses[1].status != Connection::MessageTxStatus::FAILED ||
        !statuses[0].sequence_valid || !statuses[1].sequence_valid ||
        statuses[0].text != "engine-reset-after-submit" ||
        statuses[1].text != "engine-reset-after-submit") {
        FAIL("Status dispatcher did not preserve SUBMITTED then FAILED ordering");
    }

    PASS();
    return true;
}

bool test_binary_delivery_callback_can_reenter_protocol_engine() {
    TEST("Binary delivery callback can re-enter ProtocolEngine");

    ConnectionConfig config;
    config.auto_accept = true;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    stationB.setMeasuredSNR(25.0f);  // Keep this callback-contract test on OFDM.
    feedChannel(stationB, 25.0f);

    bool callback_entered = false;
    bool callback_saw_connected = false;
    size_t callback_backlog = 0;
    Bytes received;
    stationB.setDataReceivedCallback([&](const Bytes& data, bool more_data) {
        if (more_data) {
            return;
        }
        callback_entered = true;
        received = data;
        // Public callbacks run outside ProtocolEngine's non-recursive mutex.
        // Before the pending-data queue, either getter deadlocked here.
        callback_saw_connected = stationB.isConnected();
        callback_backlog = stationB.getTxBacklogBytes();
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(50, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) {
        FAIL("Connection not established");
    }

    const Bytes payload{0x00, 0x42, 0xFF, 0x17};
    if (!stationA.sendBinary(payload)) FAIL("sendBinary() returned false");
    for (int i = 0; i < 300 && !callback_entered; ++i) {
        channel.run(1, 50);
    }

    if (!callback_entered) FAIL("Binary callback did not run");
    if (!callback_saw_connected) FAIL("Re-entrant state getter returned stale state");
    if (callback_backlog != 0) FAIL("Receiver unexpectedly had TX backlog");
    if (received != payload) FAIL("Re-entrant callback payload mismatch");

    PASS();
    return true;
}

std::string createPseudoRandomTestFile(const std::filesystem::path& dir,
                                       const std::string& name,
                                       size_t size) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) return "";

    std::string path = (dir / name).string();
    std::ofstream f(path, std::ios::binary);
    if (!f) return "";

    uint32_t state = 0x13579BDFu;
    for (size_t i = 0; i < size; i++) {
        state = state * 1664525u + 1013904223u;
        f.put(static_cast<char>((state >> 24) & 0xFF));
    }
    f.close();
    return path;
}

bool test_file_transfer_receiver_cancel_propagates_and_frees_link() {
    TEST("Receiver file cancel propagates and frees link");

    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    ultra::test::TempDir temp_dir("ultra_protocol_rx_cancel_test");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();

    const size_t FILE_SIZE = 32768;
    std::string src_path = createPseudoRandomTestFile(test_dir, "rx_cancel_source.bin", FILE_SIZE);
    if (src_path.empty()) FAIL("Could not create cancel test file");

    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);

    bool receive_started = false;
    bool receive_cancelled = false;
    bool sender_cancelled = false;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) {
            receive_started = true;
        }
    });
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string& error) {
        if (!success && error == "Transfer cancelled") {
            receive_cancelled = true;
        }
    });
    stationA.setFileSentCallback([&](bool success, const std::string& error) {
        if (!success && error == "Transfer cancelled") {
            sender_cancelled = true;
        }
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(src_path)) FAIL("A sendFile() returned false");

    for (int i = 0; i < 400 && !receive_started; i++) {
        channel.run(1, 50);
    }
    if (!receive_started) FAIL("B did not start receiving file");

    stationB.cancelFileTransfer();
    for (int i = 0; i < 1200 && (!receive_cancelled || !sender_cancelled); i++) {
        channel.run(1, 50);
    }

    if (channel.getFileCancelCountB() < 1) FAIL("Receiver did not transmit FILE_CANCEL");
    if (!receive_cancelled) FAIL("Receiver did not report transfer cancelled");
    if (!sender_cancelled) FAIL("Sender did not report transfer cancelled");

    PASS();
    return true;
}

// BUG-PEER-CANCEL-DROPS-QUEUED-FILE: a peer FILE_CANCEL acts on the transfer in flight only. The sender
// cancels its file and at once submits the next one, which waits in the queue (the cancel's guard). The
// receiver's FILE_CANCEL confirming the first cancel then arrives with no transfer in flight - it is a
// confirmation, and the queued file was counted as an active transfer and killed by it.
bool test_peer_cancel_keeps_our_queued_file() {
    TEST("Next file right after our cancel survives the peer's confirmation");

    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    ultra::test::TempDir temp_dir("ultra_protocol_peer_cancel_queued");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();
    std::string first = createPseudoRandomTestFile(test_dir, "first.bin", 32768);
    std::string second = createPseudoRandomTestFile(test_dir, "second.bin", 4000);
    if (first.empty() || second.empty()) FAIL("Could not create test files");
    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);

    bool receive_started = false;
    int sent_ok = 0, sent_failed = 0, received_ok = 0;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) receive_started = true;
    });
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string&) {
        if (success) ++received_ok;
    });
    std::string results;
    stationA.setFileSentCallback([&](bool success, const std::string& error) {
        (success ? sent_ok : sent_failed)++;
        results += (success ? "ok;" : error + ";");
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(first)) FAIL("A sendFile(first) returned false");
    for (int i = 0; i < 400 && !receive_started; i++) channel.run(1, 50);
    if (!receive_started) FAIL("B did not start receiving the first file");

    stationA.cancelFileTransfer();
    if (sent_failed != 1) FAIL("A's cancel did not report the first file cancelled");
    if (!stationA.sendFile(second)) FAIL("A's next file was not accepted");
    for (int i = 0; i < 2400 && (sent_ok + sent_failed == 1 || received_ok == 0); i++) {
        channel.run(1, 50);
    }
    std::printf("[A file results: %s received=%d, B cancels=%d] ", results.c_str(), received_ok,
                channel.getFileCancelCountB());
    if (sent_failed != 1) FAIL("the peer's cancel confirmation failed the queued next file");
    if (sent_ok != 1) FAIL("the queued next file did not complete exactly once");
    if (received_ok != 1) FAIL("B did not receive the next file");

    PASS();
    return true;
}

// Audit 2026-12-08: the sender cancels and its FILE_CANCEL is lost on the air. The receiver is
// still receiving the cancelled transfer when the sender's next file arrives: the next file must
// reach the receiver, never be reported sent while the receiver drops it.
bool test_file_transfer_next_file_after_lost_sender_cancel() {
    TEST("Next file after a lost sender FILE_CANCEL is received");

    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    ultra::test::TempDir temp_dir("ultra_protocol_lost_cancel_test");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();
    std::string first = createPseudoRandomTestFile(test_dir, "first.bin", 32768);
    std::string second = createPseudoRandomTestFile(test_dir, "second.bin", 4000);
    if (first.empty() || second.empty()) FAIL("Could not create test files");
    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);

    bool receive_started = false;
    int sent_ok = 0;
    int received_ok = 0;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) receive_started = true;
    });
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string&) {
        if (success) ++received_ok;
    });
    stationA.setFileSentCallback([&](bool success, const std::string&) {
        if (success) ++sent_ok;
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(first)) FAIL("A sendFile(first) returned false");
    for (int i = 0; i < 400 && !receive_started; i++) channel.run(1, 50);
    if (!receive_started) FAIL("B did not start receiving the first file");

    channel.dropNextFileCancelAToB();
    stationA.cancelFileTransfer();
    // The next file at once: it waits in the queue for the cancel's guard, and its transfer id tells
    // the receiver it is not the cancelled one (BUG-FILE-CANCEL-NAMES-NO-TRANSFER).
    if (!stationA.sendFile(second)) FAIL("A sendFile(second) returned false");
    for (int i = 0; i < 2400 && (sent_ok == 0 || received_ok == 0); i++) channel.run(1, 50);

    std::cout << "[sent_ok=" << sent_ok << " received_ok=" << received_ok
              << " cancels_tx=" << channel.getFileCancelCountA() << "] ";
    if (sent_ok > 0 && received_ok == 0) FAIL("A reported the second file sent; B never received it");
    if (received_ok == 0) FAIL("B never received the second file");
    PASS();
    return true;
}

// BUG-FILE-LOST-CANCEL-RECEIVER-STUCK: the sender cancels, its FILE_CANCEL is lost and no next
// file follows. The receiver, still RECEIVING, must get the turn back (its own message reaches the
// peer) and its host must hear that the file failed.
bool test_file_transfer_receiver_recovers_after_lost_cancel_without_next_file() {
    TEST("Receiver recovers after a lost FILE_CANCEL with no next file");
    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    ultra::test::TempDir temp_dir("ultra_protocol_stuck_receiver");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();
    std::string first = createPseudoRandomTestFile(test_dir, "first.bin", 32768);
    if (first.empty()) FAIL("Could not create test file");
    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);
    bool receive_started = false;
    int b_failed = 0;
    std::string a_got;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) receive_started = true;
    });
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string&) {
        if (!success) ++b_failed;
    });
    stationA.setMessageReceivedCallback([&](const std::string&, const std::string& t) { a_got = t; });
    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(first)) FAIL("A sendFile returned false");
    for (int i = 0; i < 400 && !receive_started; i++) channel.run(1, 50);
    if (!receive_started) FAIL("B did not start receiving");
    channel.dropNextFileCancelAToB();
    stationA.cancelFileTransfer();
    channel.run(100, 50);
    if (!stationB.sendMessage("reply from B")) FAIL("B sendMessage returned false");
    int ticks = 0;
    for (; ticks < 2400 && a_got.empty(); ticks++) channel.run(1, 50);
    std::cout << "[A got='" << a_got << "' after " << ticks * 50 << " ms; B failure reports="
              << b_failed << "] ";
    if (a_got != "reply from B") FAIL("B's message never reached A");
    if (b_failed != 1) FAIL("B's host was not told the file failed");
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("the session dropped");
    PASS();
    return true;
}

// The same receiver with a LIVE file and its own message queued: no standalone TURN_REQUEST while
// the file is fed, the file arrives intact, then the message goes.
bool test_file_transfer_live_receive_with_queued_message_sends_no_standalone_request() {
    TEST("Live file + receiver's queued message: no mid-file TURN_REQUEST");
    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;
    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);
    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");
    ultra::test::TempDir temp_dir("ultra_protocol_live_receive_queue");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();
    std::string file = createPseudoRandomTestFile(test_dir, "live.bin", 32768);
    if (file.empty()) FAIL("Could not create test file");
    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);
    bool receive_started = false;
    int b_ok = 0;
    int b_failed = 0;
    std::string a_got;
    int requests_during_file = -1;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) receive_started = true;
    });
    SimulatedChannel channel(stationA, stationB);
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string&) {
        if (success) {
            ++b_ok;
            requests_during_file = channel.getTurnRequestCountB();
        } else {
            ++b_failed;
        }
    });
    stationA.setMessageReceivedCallback([&](const std::string&, const std::string& t) { a_got = t; });
    stationA.connect("K2DEF");
    channel.run(30, 100);
    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(file)) FAIL("A sendFile returned false");
    for (int i = 0; i < 400 && !receive_started; i++) channel.run(1, 50);
    if (!receive_started) FAIL("B did not start receiving");
    const int requests_before = channel.getTurnRequestCountB();
    if (!stationB.sendMessage("queued during the file")) FAIL("B sendMessage returned false");
    for (int i = 0; i < 4000 && (b_ok == 0 || a_got.empty()); i++) channel.run(1, 50);
    std::cout << "[file ok=" << b_ok << " failed=" << b_failed << " standalone requests mid-file="
              << (requests_during_file - requests_before) << " A got='" << a_got << "'] ";
    if (b_ok != 1 || b_failed != 0) FAIL("the live file did not arrive intact");
    if (requests_during_file != requests_before) FAIL("a standalone TURN_REQUEST was sent mid-file");
    if (a_got != "queued during the file") FAIL("the queued message never reached A");
    PASS();
    return true;
}

bool test_file_transfer_sender_cancel_propagates_and_frees_link() {
    TEST("Sender file cancel propagates and frees link");

    ConnectionConfig config;
    config.auto_accept = true;
    config.arq.ack_timeout_ms = 200;

    ProtocolEngine stationA(config);
    ProtocolEngine stationB(config);

    stationA.setLocalCallsign("W1ABC");
    stationB.setLocalCallsign("K2DEF");

    ultra::test::TempDir temp_dir("ultra_protocol_tx_cancel_test");
    if (!temp_dir.valid()) FAIL("Could not create temp test directory");
    const auto& test_dir = temp_dir.path();

    const size_t FILE_SIZE = 32768;
    std::string src_path = createPseudoRandomTestFile(test_dir, "tx_cancel_source.bin", FILE_SIZE);
    if (src_path.empty()) FAIL("Could not create sender-cancel test file");

    std::string rx_dir = (test_dir / "rx").string();
    std::filesystem::create_directories(rx_dir);
    stationB.setReceiveDirectory(rx_dir);

    bool receive_started = false;
    bool receive_cancelled = false;
    bool sender_cancelled = false;
    stationB.setFileProgressCallback([&](const FileTransferProgress& p) {
        if (!p.is_sending && p.total_bytes > 0) {
            receive_started = true;
        }
    });
    stationB.setFileReceivedCallback([&](const std::string&, bool success, const std::string& error) {
        if (!success && error == "Transfer cancelled") {
            receive_cancelled = true;
        }
    });
    stationA.setFileSentCallback([&](bool success, const std::string& error) {
        if (!success && error == "Transfer cancelled") {
            sender_cancelled = true;
        }
    });

    SimulatedChannel channel(stationA, stationB);
    stationA.connect("K2DEF");
    channel.run(30, 100);

    if (!stationA.isConnected() || !stationB.isConnected()) FAIL("Connection not established");
    if (!stationA.sendFile(src_path)) FAIL("A sendFile() returned false");

    for (int i = 0; i < 400 && !receive_started; i++) {
        channel.run(1, 50);
    }
    if (!receive_started) FAIL("B did not start receiving file");

    stationA.cancelFileTransfer();
    for (int i = 0; i < 1200 && (!receive_cancelled || !sender_cancelled); i++) {
        channel.run(1, 50);
    }

    if (channel.getFileCancelCountA() < 1) FAIL("Sender did not transmit FILE_CANCEL");
    if (!sender_cancelled) FAIL("Sender did not report transfer cancelled");
    if (!receive_cancelled) FAIL("Receiver did not report transfer cancelled");

    PASS();
    return true;
}

// ============================================================================
// Compression Tests
// ============================================================================

bool test_compression_basic() {
    TEST("Basic compression/decompression");

    std::string text = "Hello World! This is a test of the compression system. ";
    for (int i = 0; i < 10; i++) {
        text += text;
    }
    Bytes input(text.begin(), text.end());

    auto compressed = Compression::compress(input);
    if (!compressed) FAIL("Compression failed");
    if (compressed->size() >= input.size()) FAIL("Compression didn't reduce size");

    auto decompressed = Compression::decompress(*compressed, input.size() * 2);
    if (!decompressed) FAIL("Decompression failed");
    if (*decompressed != input) FAIL("Decompressed data doesn't match original");

    PASS();
    return true;
}

// ============================================================================
// Main
// ============================================================================

// INV-HANDSHAKE-TONE-ACK-001: a responder answers an initiator that hears tone CONNECT_ACKs with one
// tone burst in the call's CRC domain (no CONNECT_ACK frame); the initiator, listening in that
// domain, connects on it with the responder's pick. A responder whose tone would not be the shorter
// sends the frame, and an initiator that does not advertise the tone gets the frame.
bool test_tone_connect_ack() {
    TEST("Tone CONNECT_ACK: the handshake on one tone burst, the frame as fallback");
    namespace tba = ultra::waveform::tone_burst_ack;
    for (int arm = 0; arm < 3; ++arm) {
        const bool initiator_hears_tone = arm != 2;
        const bool responder_keys_tone = arm == 0;
        ConnectionConfig config;
        config.auto_accept = true;
        config.connect_retries = 3;
        config.mode_capabilities = ModeCapabilities::OFDM_CHIRP;
        config.preferred_mode = WaveformMode::OFDM_CHIRP;
        ProtocolEngine stationA(config);
        ProtocolEngine stationB(config);
        stationA.setLocalCallsign("W1ABC");
        stationB.setLocalCallsign("K2DEF");
        stationB.setMeasuredSNR(20.0f, ultra::SNRSource::OFDM_BROADBAND);
        feedChannel(stationB, 20.0f);

        std::vector<std::pair<uint16_t, uint32_t>> expects;  // (domain, window)
        if (initiator_hears_tone) {
            stationA.setExpectConnectAckToneCallback(
                [&](uint16_t domain, uint32_t window_ms, bool) { expects.push_back({domain, window_ms}); });
        }
        int tone_offers = 0;
        std::optional<tba::ToneBurstAckPayload> tone;
        uint16_t tone_domain = 0;
        stationB.setTransmitConnectAckToneCallback(
            [&](const tba::ToneBurstAckPayload& payload, uint16_t domain, uint32_t robust_ms,
                uint32_t fast_ms, bool) {
                ++tone_offers;
                if (!(robust_ms > fast_ms && fast_ms > 0)) return false;
                if (!responder_keys_tone) return false;
                tone = payload;
                tone_domain = domain;
                return true;
            });

        SimulatedChannel channel(stationA, stationB);
        if (!stationA.connect("K2DEF")) FAIL("connect() returned false");
        for (int i = 0; i < 50 && !stationB.isConnected(); i++) channel.run(1, 100);
        if (!stationB.isConnected()) FAIL("the responder did not accept the CONNECT");

        if (!initiator_hears_tone) {
            if (tone_offers != 0) FAIL("a tone was offered to an initiator that does not hear one");
        } else if (tone_offers != 1) {
            FAIL("the responder did not offer the tone exactly once");
        }
        if (!responder_keys_tone) {
            // The frame went: the initiator connects on it as before.
            for (int i = 0; i < 50 && !stationA.isConnected(); i++) channel.run(1, 100);
            if (!stationA.isConnected()) FAIL("the initiator did not connect on the CONNECT_ACK frame");
            if (initiator_hears_tone && (expects.empty() || expects.back().first != 0))
                FAIL("connected on the frame, the tone wait is not over");
            continue;
        }
        channel.run(5, 100);
        if (stationA.isConnected()) FAIL("the initiator connected without the tone (a frame went too?)");
        if (!tone) FAIL("no tone CONNECT_ACK was keyed");
        if (expects.empty() || expects.back().first != tone_domain || expects.back().second == 0)
            FAIL("the initiator does not listen in the responder's CRC domain");
        if (tone_domain != v2::connectAckCrcDomain(v2::hashCallsign("W1ABC"), v2::hashCallsign("K2DEF")))
            FAIL("the domain is not the call's");
        if (!stationA.isToneBurstAckCandidatePlausible(*tone))
            FAIL("the initiator's gate refuses the responder's word");
        tba::ToneBurstAckDetection d;
        d.payload = *tone;
        d.symbol_ms_used = 25;
        stationA.onToneBurstAck(d);
        if (!stationA.isConnected()) FAIL("the initiator did not connect on the tone");
        if (stationA.getDataModulation() != stationB.getDataModulation() ||
            stationA.getDataCodeRate() != stationB.getDataCodeRate())
            FAIL("the initiator's data mode differs from the responder's pick");
        if (expects.back().first != 0) FAIL("connected, the tone wait is not over (domain left set)");
        // A responder replays its CONNECT_ACK as the tone (a duplicate CONNECT).
    }
    PASS();
    return true;
}

int main() {
    std::cout << "=== Protocol Test Suite (v2 Frames) ===\n\n";

    std::cout << "v2 Frame Tests:\n";
    test_control_frame_serialization();
    test_data_frame_serialization();
    test_frame_crc();
    test_control_frame_types();
    test_callsign_validation();
    test_callsign_hash();

    std::cout << "\nTwo-Station Simulation:\n";
    test_connection_establishment();
    test_tone_connect_ack();
    test_disconnect_and_abort_return_to_idle();
    test_third_station_connect_does_not_cancel_our_call();
    test_session_peer_calling_again_starts_a_new_session();
    test_peer_tx_release_is_the_sessions();
    test_cancelled_call_disconnects_its_target();
    test_forced_modulation_selects_its_waveform();
    test_environment_force_handshake_precedence();
    test_nonphysical_snr_sources_do_not_drive_negotiation();
    test_disconnect();
    test_long_callsign_session();
    test_disconnected_disconnect_does_not_emit_stale_state();
    test_teardown_purges_earlier_deferred_protocol_tx();
    test_crossed_disconnect_converges_without_acks();
    test_manual_accept();
    test_manual_accept_answers_like_auto_accept();
    test_manual_accept_hash_only_caller();
    test_manual_accept_answer_window();
    test_manual_accept_parked_call_expires();
    test_manual_accept_one_call_at_a_time();
    test_manual_accept_withdrawn_by_own_call_or_auto_accept();

    std::cout << "\nCapability Negotiation:\n";
    test_phy_mask_v1_negotiation();

    std::cout << "\nBinary Stream / TNC API Tests:\n";
    test_physical_turn_provenance_stays_on_input_boundary();
    test_burst_tail_lost_acknowledges_delivered_frames();
    test_binary_fragment_reassembly_single_callback();
    test_send_binary_roundtrip_arbitrary_bytes();
    test_forced_tiny_capacity_text_message_roundtrip_and_status();
    test_message_status_dispatch_allows_ordered_reentrant_reset();
    test_binary_delivery_callback_can_reenter_protocol_engine();

    std::cout << "\nFile Transfer Tests:\n";
    // File data bursts through the modem (on_transmit_burst_ -> encodeBurstLight -> RX
    // burst_group_callback_), which a frame-level SimulatedChannel cannot carry, so file
    // transfer itself is gated on the faithful GUI/OTASim path (gui_qso_scenario.sh).
    test_file_transfer_receiver_cancel_propagates_and_frees_link();
    test_file_transfer_sender_cancel_propagates_and_frees_link();
    test_file_transfer_next_file_after_lost_sender_cancel();
    test_peer_cancel_keeps_our_queued_file();
    test_file_transfer_receiver_recovers_after_lost_cancel_without_next_file();
    test_file_transfer_live_receive_with_queued_message_sends_no_standalone_request();

    std::cout << "\nCompression Tests:\n";
    test_connect_ack_fading_unmeasured_is_unknown();
    test_compression_basic();

    std::cout << "\n=== Results: " << tests_passed << "/" << tests_run << " passed ===\n";

    return (tests_passed == tests_run) ? 0 : 1;
}
