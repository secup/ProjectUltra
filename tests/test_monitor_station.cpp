// Monitor mode (docs/MONITOR_MODE_DESIGN_2026_12_07.md): a listening station follows other
// stations' sessions with their own receivers, driven by what it heard.
//
//  1. SessionFollower: the station actions it derives from heard frames - CONNECT (the responder's
//     receiver connected and confirmed on the CONNECT's waveform estimate, the initiator's
//     CONNECTING), CONNECT_ACK (the connect pick on both, the initiator's handshake confirmed),
//     DISCONNECT (both to the close) and its ACK (the end), CONNECT_NAK, and the end past the
//     protocol's own peer-silent link-loss bound.
//  2. Per-direction session addresses: a compact DATA frame (OFDM and MC-DPSK) decodes in the
//     receiver of its own direction and not in the other's - the CRC is seeded from the ordered pair
//     (INV-OFDM-FRAME-001, INV-MCDPSK-FRAME-001), through the shared applyStationAction.
//  3. MonitorEventQueue: bounded, never blocks the producer, drops and counts when full, FIFO.
//  4. MonitorStation end to end on one CONNECT: the idle receiver that decoded it becomes the
//     responder's receiver, the initiator's is created, a new idle receiver takes its place.
//  5. The sequence number a monitor shows: only for the frame types whose builder sets it from
//     ARQ state (wire/v2_frame.cpp; monitorFrameSeqMeaningful).
//  6. Joining mid-QSO (INV-MONITOR-SEED-001): two compact DATA frames of a session never heard
//     connecting - held, then confirmed by the second frame's seed (another seq) and shown under
//     placeholder addresses; a control frame naming the pair identifies them and joins the
//     session; the next frame carries the stations' addresses. Off: nothing is seen. On noise:
//     nothing is shown.
//     The same on an MC-DPSK session (BUG-MONITOR-MCDPSK-NO-JOIN), and the seed solve's CPU bound;
//     a station's receivers never enter the seed search.
//  7. BUG-MONITOR-LONE-FRAME-NO-PICK: a receiver never told the connect pick decodes a lone frame
//     at another rung through its rung ladder, within the stated bound; without it, the frame is
//     lost. Wideband (16QAM R2/3) and 500 Hz (QPSK R2/3, on a pilot grid the receiver's own rung
//     does not use: the frame-structure search must test the ladder's grids to acquire it at all).
//  9. The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001, BUG-MONITOR-TONE-CONNECT-ACK): a CONNECT
//     with CONNECT_TONE_ACK_OK sets the initiator's receiver waiting for one in the call's CRC
//     domain, for the initiator's window (a retry re-arms it); the CONNECT_ACK or the session's
//     traffic ends the wait. End to end: the monitor reads the pick from a real tone in the call's
//     domain and shows it; a tone in another call's domain, a data ACK, or a tone after a CONNECT
//     that did not ask for one shows nothing.
//  8. The callbook (INV-CALLBOOK-001): a heard CONNECT whose callsign hashes to its address is
//     learned (its peer, named by hash alone, is not); a later monitor run names a station heard by
//     its address alone from it, as remembered ("~CALL"), never as a callsign heard.

#include "gui/modem/callbook.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/monitor_station.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "gui/modem/station_action.hpp"
#include "wire/connect_ack_tone.hpp"
#include "protocol/connection.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::ConnectionState;
using protocol::WaveformMode;
using Cmd = SessionFollower::Command;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

const std::string kAlpha = "VE2ABC";
const std::string kBravo = "VE2XYZ";
const uint32_t kA = v2::hashCallsign(kAlpha);
const uint32_t kB = v2::hashCallsign(kBravo);

SessionFollower::Heard heard(int64_t t_ms, v2::FrameType type, uint32_t src, uint32_t dst) {
    SessionFollower::Heard h;
    h.t_ms = t_ms;
    h.type = type;
    h.src_hash = src;
    h.dst_hash = dst;
    return h;
}

SessionFollower::Heard connectFrom(int64_t t_ms, uint8_t forced_waveform, bool narrowband,
                                   bool idle) {
    auto f = heard(t_ms, v2::FrameType::CONNECT, kA, kB);
    auto c = v2::ConnectFrame::makeConnect(kAlpha, kBravo,
                                           protocol::ConnectionConfig{}.mode_capabilities,
                                           forced_waveform);
    f.connect = v2::ConnectFrame::deserialize(c.serialize());
    f.narrowband_call = narrowband;
    f.decoded_by_idle = idle;
    return f;
}

SessionFollower::Heard connectAckFrom(int64_t t_ms, WaveformMode wf, Modulation mod, CodeRate rate,
                                      int cw, bool idle) {
    auto f = heard(t_ms, v2::FrameType::CONNECT_ACK, kB, kA);
    auto ack = v2::ConnectFrame::makeConnectAck(kBravo, kAlpha, static_cast<uint8_t>(wf), mod, rate,
                                                12.0f, 0.3f, static_cast<uint8_t>(cw));
    v2::setPhyMaskV1Capability(ack);
    f.connect = v2::ConnectFrame::deserialize(ack.serialize());
    f.decoded_by_idle = idle;
    return f;
}

// The actions one direction gets, in order, as "Kind[:detail]" tokens.
std::vector<std::string> actionsFor(const std::vector<Cmd>& cmds, int dir) {
    std::vector<std::string> out;
    for (const auto& c : cmds) {
        if (c.direction != dir) continue;
        switch (c.kind) {
            case Cmd::Kind::AdoptDecoder: out.push_back("adopt"); break;
            case Cmd::Kind::CreateReceiver: out.push_back("create"); break;
            case Cmd::Kind::Apply: {
                const auto& a = c.action;
                switch (a.kind) {
                    case StationAction::Kind::ConnectionState:
                        out.push_back(std::string("state:") +
                                      protocol::connectionStateToString(
                                          static_cast<ConnectionState>(a.state)));
                        break;
                    case StationAction::Kind::Waveform:
                        out.push_back(std::string("waveform:") +
                                      protocol::waveformModeToString(a.waveform));
                        break;
                    case StationAction::Kind::PhyMask:
                        out.push_back(a.enabled ? "phymask:on" : "phymask:off");
                        break;
                    case StationAction::Kind::DataMode:
                        out.push_back(std::string("mode:") + modulationToString(a.modulation) + "/" +
                                      codeRateToString(a.code_rate) + "/" +
                                      std::to_string(a.cw_count));
                        break;
                    case StationAction::Kind::HandshakeConfirmed:
                        out.push_back("confirmed");
                        break;
                    case StationAction::Kind::ConnectAckToneWait:
                        out.push_back(
                            a.crc_domain == waveform::tone_burst_ack::kDataAckCrcDomain
                                ? std::string("tonewait:off")
                                : a.crc_domain == v2::connectAckCrcDomain(kA, kB)
                                      ? std::string("tonewait:call")
                                      : std::string("tonewait:other"));
                        break;
                    default:
                        out.push_back("other");
                        break;
                }
                break;
            }
        }
    }
    return out;
}

std::string join(const std::vector<std::string>& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : " ") + x;
    return s;
}

void expectActions(const std::vector<Cmd>& cmds, int dir, const std::string& want,
                   const std::string& what) {
    const std::string got = join(actionsFor(cmds, dir));
    check(got == want, what + " (got \"" + got + "\", want \"" + want + "\")");
}

std::string state(ConnectionState s) {
    return std::string("state:") + protocol::connectionStateToString(s);
}

void testFollowerDerivation() {
    std::printf("\n--- SessionFollower: actions from heard frames ---\n");
    const std::string connected = state(ConnectionState::CONNECTED);
    const std::string connecting = state(ConnectionState::CONNECTING);
    const std::string disconnecting = state(ConnectionState::DISCONNECTING);
    const std::string wide = std::string("waveform:") +
                             protocol::waveformModeToString(WaveformMode::OFDM_CHIRP);
    const std::string narrow = std::string("waveform:") +
                               protocol::waveformModeToString(WaveformMode::OFDM_NARROW);
    const std::string mcdpsk = std::string("waveform:") +
                               protocol::waveformModeToString(WaveformMode::MC_DPSK);
    {
        SessionFollower f(kA, kB, 0);
        const auto c = f.onFrame(connectFrom(1000, 0xFF, false, true));
        expectActions(c, SessionFollower::kHearsInitiator,
                      "adopt " + wide + " phymask:on " + connected + " confirmed",
                      "CONNECT (idle, wideband): the responder's receiver adopts the decoder, connected, "
                      "handshake confirmed");
        expectActions(c, SessionFollower::kHearsResponder, "create " + connecting,
                      "CONNECT: the initiator's receiver is created CONNECTING (awaits CONNECT_ACK)");
        check(f.onFrame(connectFrom(9000, 0xFF, false, false)).empty(),
              "a CONNECT retry changes nothing");
        check(f.addresses(SessionFollower::kHearsInitiator).local_hash == kB &&
                  f.addresses(SessionFollower::kHearsInitiator).peer_hash == kA &&
                  f.addresses(SessionFollower::kHearsResponder).local_hash == kA &&
                  f.addresses(SessionFollower::kHearsResponder).peer_hash == kB,
              "direction addresses: local = the hearing station, peer = the sender");

        const auto a = f.onFrame(connectAckFrom(12000, WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                                CodeRate::R1_2, 8, false));
        expectActions(a, SessionFollower::kHearsResponder,
                      wide + " phymask:on " + connected + " confirmed mode:QPSK/R1/2/8",
                      "CONNECT_ACK: the initiator's receiver gets the pick, connects, confirms");
        expectActions(a, SessionFollower::kHearsInitiator, wide + " phymask:on mode:QPSK/R1/2/8",
                      "CONNECT_ACK: the responder's receiver gets the exact pick (already connected)");
        check(f.connectPickKnown(), "the pick is known after CONNECT_ACK");

        check(f.onFrame(heard(20000, v2::FrameType::DATA, kA, kB)).empty() &&
                  f.onFrame(heard(21000, v2::FrameType::DATA, kB, kA)).empty(),
              "DATA in either direction changes no receiver (each group's descriptor sets its rung)");
        check(f.established(), "data heard: the session is established");
        check(f.onFrame(heard(21500, v2::FrameType::DATA, 0x123456, kB)).empty() &&
                  f.directionOfSender(0x123456) == -1,
              "a third station's frame is no direction of this session");

        const auto x = f.onFrame(heard(40000, v2::FrameType::DISCONNECT, kA, kB));
        expectActions(x, SessionFollower::kHearsInitiator, disconnecting,
                      "DISCONNECT: the responder's receiver to the close");
        expectActions(x, SessionFollower::kHearsResponder, disconnecting,
                      "DISCONNECT: the initiator's receiver to the close");
        check(!f.ended(), "not ended before the close ACK");
        auto closeAck = [](int64_t t, uint32_t src, uint32_t dst, uint16_t seq) {
            auto h = heard(t, v2::FrameType::ACK, src, dst);
            h.seq = seq;
            h.disconnect_ack = seq == v2::DISCONNECT_SEQ;
            return h;
        };
        auto sackAtFFFF = closeAck(40500, kB, kA, v2::DISCONNECT_SEQ);
        sackAtFFFF.disconnect_ack = false;
        f.onFrame(sackAtFFFF);
        check(!f.ended(), "a SACK at base 0xFFFF (not the close's ACK) does not close it");
        f.onFrame(closeAck(41000, kA, kB, v2::DISCONNECT_SEQ));
        check(!f.ended(), "the DISCONNECT sender's own teardown ACK does not close it");
        f.onFrame(closeAck(42000, kB, kA, 17));
        check(!f.ended(), "a data ACK from the peer does not close it");
        f.onFrame(closeAck(43000, kB, kA, v2::DISCONNECT_SEQ));
        check(f.ended() && f.endReason() == "DISCONNECT acknowledged",
              "the peer's ACK at the DISCONNECT's sequence ends the session");
    }
    {
        // BUG-MONITOR-MISSED-DISCONNECT-NO-END: the DISCONNECT lost to the monitor's own path, the
        // close's ACK heard - the session ends on it, not at the link-loss timeout.
        SessionFollower f(kA, kB, 0);
        f.onFrame(connectFrom(1000, 0xFF, false, true));
        f.onFrame(connectAckFrom(12000, WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2, 8,
                                 false));
        f.onFrame(heard(20000, v2::FrameType::DATA, kA, kB));
        auto ackAt = [](int64_t t, uint32_t src, uint32_t dst, uint16_t seq) {
            auto h = heard(t, v2::FrameType::ACK, src, dst);
            h.seq = seq;
            h.disconnect_ack = seq == v2::DISCONNECT_SEQ;
            return h;
        };
        f.onFrame(ackAt(21000, kB, kA, 17));
        check(!f.ended(), "unclosed: a data ACK does not end it");
        auto sack = ackAt(21500, kB, kA, v2::DISCONNECT_SEQ);
        sack.disconnect_ack = false;  // the session's first frame lost: SACK base rx_base - 1 = 0xFFFF
        f.onFrame(sack);
        check(!f.ended(), "unclosed: a SACK at base 0xFFFF does not end it");
        f.onFrame(ackAt(22000, kB, 0x123456, v2::DISCONNECT_SEQ));
        check(!f.ended(), "unclosed: a teardown ACK to a station outside the session does not end it");
        check(f.onFrame(ackAt(40000, kB, kA, v2::DISCONNECT_SEQ)).empty() && f.ended() &&
                  f.endReason() == "DISCONNECT acknowledged (the DISCONNECT itself not heard)",
              "unclosed: the peer's ACK at the DISCONNECT's sequence ends the session");
        SessionFollower g(kA, kB, 0);
        g.onFrame(connectFrom(1000, 0xFF, false, true));
        g.onFrame(heard(20000, v2::FrameType::DATA, kA, kB));
        g.onFrame(ackAt(40000, kA, kB, v2::DISCONNECT_SEQ));
        check(g.ended(), "unclosed: either station's teardown ACK ends it (the other one closed)");
    }
    {
        SessionFollower f(kA, kB, 0);
        expectActions(f.onFrame(connectFrom(1000, 0xFF, true, true)), SessionFollower::kHearsInitiator,
                      "adopt " + narrow + " phymask:on " + connected + " confirmed",
                      "CONNECT on a 500 Hz chirp: OFDM_NARROW");
        SessionFollower g(kA, kB, 0);
        expectActions(g.onFrame(connectFrom(1000, static_cast<uint8_t>(WaveformMode::MC_DPSK), false,
                                            false)),
                      SessionFollower::kHearsInitiator,
                      "create " + mcdpsk + " phymask:on " + connected + " confirmed",
                      "CONNECT asking for MC-DPSK (heard by a session receiver: created, not adopted)");
    }
    {
        // The CONNECT_ACK lost to the monitor's own fade: the first frame past the handshake (either
        // station's) connects the initiator's receiver as the CONNECT left the responder's.
        SessionFollower f(kA, kB, 0);
        f.onFrame(connectFrom(1000, 0xFF, true, true));
        expectActions(f.onFrame(heard(30000, v2::FrameType::TURN_REQUEST, kB, kA)),
                      SessionFollower::kHearsResponder,
                      narrow + " phymask:on " + connected + " confirmed",
                      "CONNECT_ACK missed: traffic past the handshake connects the initiator's receiver "
                      "(the CONNECT's waveform, no pick)");
        check(f.onFrame(heard(31000, v2::FrameType::DATA, kA, kB)).empty(),
              "...once");
        check(!f.connectPickKnown(), "the pick stays unknown");
    }
    {
        // Only the responder is heard: the CONNECT_ACK opens the follow.
        SessionFollower f(kA, kB, 0);
        const auto a = f.onFrame(connectAckFrom(5000, WaveformMode::MC_DPSK, Modulation::MFSK16_FAST,
                                                CodeRate::R1_4, 3, true));
        expectActions(a, SessionFollower::kHearsResponder,
                      "adopt " + mcdpsk + " phymask:on " + connected + " confirmed mode:16FSK-F/R1/4/3",
                      "CONNECT_ACK first (idle): the initiator's receiver adopts the decoder");
        expectActions(a, SessionFollower::kHearsInitiator,
                      "create " + mcdpsk + " phymask:on " + connected + " confirmed mode:16FSK-F/R1/4/3",
                      "CONNECT_ACK first: the responder's receiver is created with the pick, connected");
    }
    {
        SessionFollower f(kA, kB, 0);
        f.onFrame(connectFrom(1000, 0xFF, false, true));
        f.onFrame(heard(9000, v2::FrameType::CONNECT_NAK, kB, kA));
        check(f.ended() && f.endReason() == "CONNECT_NAK", "CONNECT_NAK ends the session");
    }
    {
        // The tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001): the CONNECT says its sender hears one.
        auto toneConnect = [](int64_t t_ms, bool narrowband, bool idle) {
            auto c = connectFrom(t_ms, 0xFF, narrowband, idle);
            c.connect->flags |= v2::Flags::CONNECT_TONE_ACK_OK;
            return c;
        };
        SessionFollower f(kA, kB, 0);
        const auto c = f.onFrame(toneConnect(1000, false, true));
        expectActions(c, SessionFollower::kHearsResponder, "create " + connecting + " tonewait:call",
                      "CONNECT asking for a tone CONNECT_ACK: the initiator's receiver waits for one "
                      "in the call's CRC domain");
        namespace cp = protocol::connection_policy;
        const protocol::ConnectionConfig config{};
        auto interval = [&](bool narrowband) {
            return cp::connectRetryIntervalMs(cp::handshakeControlFrameAirtimeMs(
                Modulation::DBPSK, config.mc_dpsk_num_carriers, config.mc_dpsk_samples_per_symbol,
                narrowband, v2::kConnectFrameCodewords));
        };
        uint32_t window = 0;
        bool narrow_flag = true;
        for (const auto& cmd : c) {
            if (cmd.kind == Cmd::Kind::Apply &&
                cmd.action.kind == StationAction::Kind::ConnectAckToneWait) {
                window = cmd.action.window_ms;
                narrow_flag = cmd.action.enabled;
            }
        }
        check(window == interval(false) + interval(false) / 2 && !narrow_flag,
              "...for the initiator's longest wait: its retry interval plus the retry back-off (" +
                  std::to_string(window) + " ms), on the wideband band");
        expectActions(f.onFrame(toneConnect(9000, false, false)), SessionFollower::kHearsResponder,
                      "tonewait:call", "a CONNECT retry re-arms the wait (the cached answer is a tone)");
        const auto a = f.onFrame(connectAckFrom(12000, WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                                CodeRate::R1_2, 8, false));
        expectActions(a, SessionFollower::kHearsResponder,
                      wide + " phymask:on " + connected + " confirmed mode:QPSK/R1/2/8 tonewait:off",
                      "the CONNECT_ACK ends the wait (after the pick: the session's band)");
        check(f.onFrame(toneConnect(14000, false, false)).empty(),
              "a CONNECT after the pick: no new wait");

        SessionFollower g(kA, kB, 0);
        const auto gc = g.onFrame(toneConnect(1000, true, true));
        for (const auto& cmd : gc) {
            if (cmd.kind == Cmd::Kind::Apply &&
                cmd.action.kind == StationAction::Kind::ConnectAckToneWait) {
                window = cmd.action.window_ms;
                narrow_flag = cmd.action.enabled;
            }
        }
        check(narrow_flag && window == interval(true) + interval(true) / 2 &&
                  interval(true) > interval(false),
              "a 500 Hz call: its band and its longer handshake's window (" +
                  std::to_string(window) + " ms)");
        expectActions(g.onFrame(heard(30000, v2::FrameType::TURN_REQUEST, kB, kA)),
                      SessionFollower::kHearsResponder,
                      narrow + " phymask:on " + connected + " confirmed tonewait:off",
                      "the CONNECT_ACK missed: the session's traffic ends the wait");

        SessionFollower h(kA, kB, 0);
        expectActions(h.onFrame(connectFrom(1000, 0xFF, false, true)), SessionFollower::kHearsResponder,
                      "create " + connecting,
                      "a CONNECT that does not ask for a tone CONNECT_ACK: no wait");
    }
    {
        // Silence: the protocol's peer-silent link-loss bound (Connection::peerSilentLinkLostMs) at
        // the session's rung - never sooner than four retransmission rounds or 180 s, never past
        // the sender's retry budget.
        SessionFollower f(kA, kB, 0);
        f.onFrame(connectFrom(1000, 0xFF, false, true));
        f.onFrame(connectAckFrom(5000, WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2, 8,
                                 false));
        f.onFrame(heard(10000, v2::FrameType::DATA, kA, kB));
        // Connection::configureArqForCurrentDataMode for wideband OFDM: the window's RTO with the
        // sliding SACK delay (one frame + its ACK + the carrier-sense coalesce), 15 retries.
        namespace cp = protocol::connection_policy;
        const auto timing = cp::wideOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_2, 8);
        const uint32_t rto = cp::computeWideOFDMAckTimeoutMs(
            Modulation::QPSK, CodeRate::R1_2, cp::ofdmWindowSize(Modulation::QPSK, CodeRate::R1_2),
            timing.data_ms + timing.ack_ms + cp::kCarrierSenseSackCoalesceMs, 8);
        const uint64_t budget = 16ull * rto;
        const uint64_t want = std::min<uint64_t>(budget, std::max<uint64_t>(4ull * rto, 180000));
        check(SessionFollower::linkLossHorizonMs(WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                                 CodeRate::R1_2, 8) == want,
              "link-loss bound at the pick = min(16 RTO, max(4 RTO, 180 s)) (" +
                  std::to_string(want) + " ms, RTO " + std::to_string(rto) + " ms)");
        const uint32_t horizon = f.silenceHorizonMs();
        const uint32_t robust = std::max(
            SessionFollower::linkLossHorizonMs(WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                               CodeRate::R1_4, 0),
            SessionFollower::linkLossHorizonMs(WaveformMode::MC_DPSK, Modulation::MFSK16,
                                               CodeRate::R1_4, 0));
        check(horizon == std::max<uint32_t>(static_cast<uint32_t>(want), robust) &&
                  horizon >= 180000u,
              "silence horizon = the longest of the pick's and the robust rungs' bounds (" +
                  std::to_string(horizon) + " ms)");
        f.onTime(10000 + horizon);
        check(!f.ended(), "alive at the horizon");
        f.onTime(10000 + horizon + 1);
        check(f.ended(), "ended past the horizon: " + f.endReason());
        check(SessionFollower::longestSilenceHorizonMs() >= horizon,
              "the longest horizon bounds every session's");
    }
}

// ---------------------------------------------------------------------------------------------
constexpr size_t kChunk = 960;

std::vector<float> onAir(const std::vector<float>& burst, uint32_t seed) {
    std::vector<float> air(48000 / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + 3 * 48000, 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

int decodedData(ModemEngine& rx, const std::vector<float>& air, const std::string& text) {
    int n = 0;
    auto count = [&](const Bytes& data) {
        auto df = v2::DataFrame::deserialize(data);
        if (df && df->payloadAsText() == text) ++n;
    };
    rx.setRawDataCallback([&](const Bytes& data, bool) { count(data); });
    rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>& frames, bool, float, uint16_t,
                                 uint8_t, bool) {
        for (const auto& f : frames) count(f);
    });
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
    return n;
}

// A direction receiver connected to a session on `wf` at (mod, rate, cw) with `dir`'s addresses,
// through the shared applyStationAction. The data mode goes first: a session's groups each carry a
// descriptor that sets the decoder's rung, a lone test frame has none - and a data mode applied
// after CONNECTED is overtaken in the decoder by the one setConnected queued (found 2026-12-07, see
// docs/MONITOR_MODE_DESIGN_2026_12_07.md).
void followAs(ModemEngine& rx, const SessionFollower& f, int dir, WaveformMode wf, Modulation mod,
              CodeRate rate, int cw) {
    rx.setSynchronousMode(true);
    auto apply = [&](StationAction a) { applyStationAction(rx, a, f.addresses(dir)); };
    StationAction a;
    a.kind = StationAction::Kind::DataMode;
    a.modulation = mod;
    a.has_modulation = true;
    a.code_rate = rate;
    a.has_code_rate = true;
    a.cw_count = cw;
    apply(a);
    a = StationAction{};
    a.kind = StationAction::Kind::Waveform;
    a.waveform = wf;
    a.has_waveform = true;
    apply(a);
    a = StationAction{};
    a.kind = StationAction::Kind::PhyMask;
    a.enabled = true;
    apply(a);
    a = StationAction{};
    a.kind = StationAction::Kind::ConnectionState;
    a.state = static_cast<int>(ConnectionState::CONNECTED);
    apply(a);
    a = StationAction{};
    a.kind = StationAction::Kind::HandshakeConfirmed;
    apply(a);
}

void testPerDirectionAddresses() {
    std::printf("\n--- Per-direction session addresses (compact DATA CRC seeds) ---\n");
    SessionFollower f(kA, kB, 0);  // ALPHA called BRAVO
    {
        // OFDM: ALPHA's compact DATA frame, sent as a connected session sends it.
        ModemEngine tx;
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        tx.setCarrierLdpcInterleaver(true);
        tx.setMcDpskSessionAddresses(kA, kB);  // the sender: local ALPHA, peer BRAVO
        const int cw = tx.getFixedFrameCodewords();
        const std::string text = "monitor OFDM direction";
        auto frame = v2::makeFixedDataFrame(kAlpha, kBravo, 1, Bytes(text.begin(), text.end()),
                                            CodeRate::R1_2, cw);
        const auto air = onAir(tx.transmit(frame.serialize()), 7);
        ModemEngine hears_alpha, hears_bravo;
        followAs(hears_alpha, f, SessionFollower::kHearsInitiator, WaveformMode::OFDM_CHIRP,
                 Modulation::QPSK, CodeRate::R1_2, cw);
        followAs(hears_bravo, f, SessionFollower::kHearsResponder, WaveformMode::OFDM_CHIRP,
                 Modulation::QPSK, CodeRate::R1_2, cw);
        check(decodedData(hears_alpha, air, text) == 1,
              "OFDM: ALPHA's frame decodes in the receiver that hears ALPHA");
        check(decodedData(hears_bravo, air, text) == 0,
              "OFDM: ...and not in the receiver of the other direction");
    }
    {
        // MC-DPSK: the session rung's compact frame (ROBUST: DQPSK R1/4).
        const auto rung =
            protocol::connection_policy::ladderRungForId(protocol::LadderRungId::ROBUST);
        ModemEngine tx;
        tx.setMCDPSKProfile(rung.num_carriers, rung.samples_per_symbol, 2);
        tx.joinConnectedSession(WaveformMode::MC_DPSK, rung.modulation, rung.code_rate);
        tx.setDataMode(rung.modulation, rung.code_rate);
        tx.setFixedFrameCodewords(rung.cw_count);
        tx.setMcDpskSessionAddresses(kA, kB);
        const std::string text = "monitor MC-DPSK";
        const auto air = onAir(tx.transmit(v2::DataFrame::makeData(kAlpha, kBravo, 1, text).serialize()),
                               9);
        ModemEngine hears_alpha, hears_bravo;
        followAs(hears_alpha, f, SessionFollower::kHearsInitiator, WaveformMode::MC_DPSK,
                 rung.modulation, rung.code_rate, rung.cw_count);
        followAs(hears_bravo, f, SessionFollower::kHearsResponder, WaveformMode::MC_DPSK,
                 rung.modulation, rung.code_rate, rung.cw_count);
        check(decodedData(hears_alpha, air, text) == 1,
              "MC-DPSK: ALPHA's frame decodes in the receiver that hears ALPHA");
        check(decodedData(hears_bravo, air, text) == 0,
              "MC-DPSK: ...and not in the receiver of the other direction");
        // A station's receiver never runs the monitor's seed search (BUG-MONITOR-MCDPSK-NO-JOIN):
        // with the session's addresses the compact decode is the station's, unchanged.
        check(hears_alpha.mcDpskSeedSearchDecodes() == 0 && hears_bravo.mcDpskSeedSearchDecodes() == 0,
              "MC-DPSK: a station's receivers never enter the seed search");
    }
}

// ---------------------------------------------------------------------------------------------
void testQueue() {
    std::printf("\n--- MonitorEventQueue: bounded, never blocks the producer ---\n");
    {
        MonitorEventQueue q(8);
        int accepted = 0;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 100; ++i) {
            MonitorEvent ev;
            ev.seq = static_cast<uint16_t>(i);
            if (q.push(std::move(ev))) ++accepted;
        }
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0).count();
        check(accepted == 8 && q.dropped() == 92,
              "no consumer: 8 kept, 92 dropped and counted");
        check(ms < 100.0, "a full queue returns at once (" + std::to_string(ms) + " ms for 100 pushes)");
        bool fifo = true;
        MonitorEvent ev;
        for (int i = 0; i < 8; ++i) fifo = fifo && q.pop(ev) && ev.seq == i;
        check(fifo && !q.pop(ev), "FIFO, then empty");
        MonitorEvent again;
        again.seq = 1234;
        check(q.push(std::move(again)) && q.pop(ev) && ev.seq == 1234, "room again after draining");
    }
    {
        // A slow consumer on its own thread: every event is either delivered in order or counted
        // as dropped, and the producer never waits.
        MonitorEventQueue q(64);
        constexpr int kEvents = 200000;
        std::atomic<bool> done{false};
        std::atomic<int> popped{0};
        std::atomic<bool> ordered{true};
        std::thread consumer([&] {
            int last = -1;
            MonitorEvent ev;
            while (!done.load() || q.size() > 0) {
                if (q.pop(ev)) {
                    const int v = static_cast<int>(ev.t_ms);
                    if (v <= last) ordered = false;
                    last = v;
                    popped.fetch_add(1);
                    if ((v & 1023) == 0) std::this_thread::sleep_for(std::chrono::microseconds(200));
                }
            }
        });
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < kEvents; ++i) {
            MonitorEvent ev;
            ev.t_ms = i;
            q.push(std::move(ev));
        }
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0).count();
        done = true;
        consumer.join();
        check(popped.load() + static_cast<int>(q.dropped()) == kEvents,
              "slow consumer: delivered + dropped = produced (" + std::to_string(popped.load()) +
                  " + " + std::to_string(q.dropped()) + ")");
        check(ordered.load(), "delivered events keep their order");
        check(ms < 2000.0, "producer never waited (" + std::to_string(ms) + " ms for 200k pushes)");
    }
}

// ---------------------------------------------------------------------------------------------
void testMonitorStationConnect() {
    std::printf("\n--- MonitorStation: a heard CONNECT opens a followed session ---\n");
    ModemEngine tx;
    auto connect = v2::ConnectFrame::makeConnect(kAlpha, kBravo,
                                                 protocol::ConnectionConfig{}.mode_capabilities,
                                                 0xFF);
    const auto air = onAir(tx.transmit(connect.serialize()), 11);
    MonitorStation monitor;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        monitor.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
    }
    bool started = false, connect_seen = false;
    std::string from;
    MonitorEvent ev;
    while (monitor.events().pop(ev)) {
        std::printf("  event: %s\n", ev.summary.c_str());
        if (ev.kind == MonitorEvent::Kind::SessionStart) started = true;
        if (ev.kind == MonitorEvent::Kind::Frame && ev.has_frame_type &&
            ev.frame_type == v2::FrameType::CONNECT) {
            connect_seen = true;
            from = ev.from;
        }
    }
    check(connect_seen && from == kAlpha, "the CONNECT is reported, its sender named");
    check(started && monitor.followedSessions() == 1, "one session followed");
    constexpr size_t kScouts = 2;  // join_mid_qso, the default: the wideband and the 500 Hz scout
    check(monitor.receiverCount() == 3 + kScouts,
          "receivers: a new idle one, the responder's (the adopted decoder), the initiator's, the "
          "two scouts (" + std::to_string(monitor.receiverCount()) + ")");
    monitor.finish();
    bool ended = false;
    while (monitor.events().pop(ev)) ended = ended || ev.kind == MonitorEvent::Kind::SessionEnd;
    check(ended && monitor.followedSessions() == 0 && monitor.receiverCount() == 1 + kScouts,
          "end of audio ends the session and frees its receivers");
}


// ---------------------------------------------------------------------------------------------
// The sequence number a monitor shows (MonitorStation's summary, the GUI window, the TNC FRAME
// line): only where the frame's builder sets it from ARQ state (wire/v2_frame.cpp). DATA: the
// per-direction ARQ frame number (any value, 65535 included: the 16-bit sequence wraps). ACK /
// NACK: the acknowledged frame; MODE_CHANGE, BURST_HEADER: their own counters; DISCONNECT_SEQ on
// an ACK is the close's sentinel. Every other builder writes a constant (TURNOVER, TURN_REQUEST,
// FILE_CANCEL, CONNECT*, ...: seq = 0) - nothing to show.
void testSeqShownOnlyWhereMeaningful() {
    std::printf("\n--- The seq a monitor shows: only where it carries information ---\n");
    using FT = v2::FrameType;
    struct Case {
        FT type;
        uint16_t seq;
        bool shown;
    };
    const Case cases[] = {
        {FT::DATA, 0, true},           {FT::DATA, 65535, true},       {FT::DATA_START, 3, true},
        {FT::DATA_CONT, 4, true},      {FT::DATA_END, 5, true},       {FT::ACK, 7, true},
        {FT::ACK, 0, true},            {FT::ACK, v2::DISCONNECT_SEQ, false},
        {FT::NACK, 9, true},           {FT::MODE_CHANGE, 2, true},    {FT::BURST_HEADER, 1, true},
        {FT::TURNOVER, 0, false},      {FT::TURN_REQUEST, 0, false},  {FT::FILE_CANCEL, 0, false},
        {FT::DISCONNECT, v2::DISCONNECT_SEQ, false},                   {FT::CONNECT, 0, false},
        {FT::CONNECT_ACK, 0, false},   {FT::CONNECT_NAK, 0, false},   {FT::KEEPALIVE, 0, false},
        {FT::PROBE, 0, false},         {FT::PROBE_ACK, 0, false},     {FT::BEACON, 0, false},
    };
    int right = 0;
    for (const auto& c : cases) {
        const bool shown = monitorFrameSeqMeaningful(c.type, c.seq);
        if (shown == c.shown) {
            ++right;
        } else {
            std::printf("  %s seq %u: shown=%d, want %d\n", v2::frameTypeToString(c.type),
                        static_cast<unsigned>(c.seq), shown ? 1 : 0, c.shown ? 1 : 0);
        }
    }
    check(right == static_cast<int>(std::size(cases)),
          "seq shown for DATA, ACK/NACK (not the close's sentinel), MODE_CHANGE, BURST_HEADER; "
          "never for TURNOVER / TURN_REQUEST / FILE_CANCEL / the handshake / DISCONNECT");
    // The builders the rule rests on (wire/v2_frame.cpp): a constant seq where none is shown.
    check(v2::ControlFrame::makeTurnRequest(kAlpha, kBravo).seq == 0 &&
              v2::ControlFrame::makeTurnover(kAlpha, kBravo).seq == 0 &&
              v2::ControlFrame::makeFileCancel(kAlpha, kBravo).seq == 0 &&
              v2::ControlFrame::makeDisconnect(kAlpha, kBravo).seq == v2::DISCONNECT_SEQ &&
              v2::ControlFrame::makeAck(kAlpha, kBravo, 42).seq == 42,
          "the builders: TURN_REQUEST / TURNOVER / FILE_CANCEL write 0, DISCONNECT the sentinel, "
          "ACK the acknowledged frame");

    // The close's ACK against a SACK with the same header: SelectiveRepeatARQ::sendSack builds a
    // NACK frame typed ACK at base rx_base - 1, 0xFFFF while nothing is in order yet.
    auto sackAt = [](uint16_t base, uint32_t bitmap) {
        auto f = v2::ControlFrame::makeNack(kBravo, kAlpha, base, bitmap);
        f.type = v2::FrameType::ACK;
        return f;
    };
    const auto close_ack = v2::ControlFrame::makeCloseAck(kBravo, kAlpha);
    const auto wire = v2::ControlFrame::deserialize(close_ack.serialize());
    check(v2::isDisconnectAck(close_ack) && wire && v2::isDisconnectAck(*wire),
          "isDisconnectAck: the close's ACK (Connection::handleDisconnect's makeCloseAck), also off the wire");
    check(!v2::isDisconnectAck(v2::ControlFrame::makeAck(kBravo, kAlpha, v2::DISCONNECT_SEQ)),
          "isDisconnectAck: an ACK at DISCONNECT_SEQ that does not identify its sender is not the close's");
    check(!v2::isDisconnectAck(sackAt(v2::DISCONNECT_SEQ, 0)) &&
              !v2::isDisconnectAck(sackAt(v2::DISCONNECT_SEQ, 0x2)) &&
              !v2::isDisconnectAck(sackAt(v2::DISCONNECT_SEQ, 0x30002)),
          "isDisconnectAck: never a SACK at base 0xFFFF (empty bitmap, a hole, an epoch echo)");
    check(!v2::isDisconnectAck(v2::ControlFrame::makeAck(kBravo, kAlpha, 42)) &&
              !v2::isDisconnectAck(v2::ControlFrame::makeDisconnect(kAlpha, kBravo)),
          "isDisconnectAck: not a data ACK, not the DISCONNECT itself");
}

// ---------------------------------------------------------------------------------------------

Bytes textBytes(const std::string& s) { return Bytes(s.begin(), s.end()); }

struct Collected {
    std::vector<MonitorEvent> events;
    std::vector<std::string> data_texts;  // DATA payloads, in the order shown
    std::vector<std::string> data_from;   // their sender names
    std::vector<uint32_t> data_from_hash;
};

void feedMonitor(MonitorStation& m, const std::vector<float>& air, Collected& c) {
    for (size_t i = 0; i < air.size(); i += kChunk) {
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        MonitorEvent ev;
        while (m.events().pop(ev)) {
            std::printf("  event: %s\n", ev.summary.c_str());
            if (ev.kind == MonitorEvent::Kind::Frame && ev.has_frame_type &&
                v2::isDataFrame(ev.frame_type)) {
                if (auto df = v2::DataFrame::deserialize(ev.frame)) {
                    c.data_texts.push_back(df->payloadAsText());
                    c.data_from.push_back(ev.from);
                    c.data_from_hash.push_back(ev.from_hash);
                }
            }
            c.events.push_back(std::move(ev));
        }
    }
}

// `bursts` one after another, 3 s of silence after each, a little noise throughout.
std::vector<float> airOf(const std::vector<std::vector<float>>& bursts, uint32_t seed) {
    std::vector<float> air(48000 / 2, 0.0f);
    for (const auto& b : bursts) {
        air.insert(air.end(), b.begin(), b.end());
        air.resize(air.size() + 3 * 48000, 0.0f);
    }
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

// The tone CONNECT_ACK end to end (INV-HANDSHAKE-TONE-ACK-001, BUG-MONITOR-TONE-CONNECT-ACK): the
// CONNECT, then the responder's answer as one tone burst (25 ms symbols), each from its own
// transmitter. Only the call's own domain, after a CONNECT that asked for a tone, is the answer.
// One arm per call (CTest MonitorStation_tone0..3): the four ran 654-918 s together under ASan
// and timed out at the 1200 s guard on a slower runner (CI 2026-12-09).
constexpr int kToneArms = 4;
void testToneConnectAck(int only_arm) {
    std::printf("\n--- MonitorStation: a tone CONNECT_ACK read in the call's CRC domain (arm %d) ---\n",
                only_arm);
    namespace tba = waveform::tone_burst_ack;
    v2::ConnectAckTone pick;
    pick.waveform = WaveformMode::OFDM_CHIRP;
    pick.modulation = Modulation::QPSK;
    pick.code_rate = CodeRate::R1_2;
    pick.cw_count = 4;
    pick.rung = protocol::LadderRungId::OFDM_CHIRP;
    pick.phy_mask_v1 = true;
    pick.snr_db = 12.0f;
    pick.fading_index = 0.2f;
    const uint32_t kW = v2::hashCallsign("W1AW");
    struct Arm {
        const char* what;
        bool asks_for_tone;
        uint16_t domain;
        bool shown;
    };
    const Arm arms[] = {
        {"the call's domain", true, v2::connectAckCrcDomain(kA, kB), true},
        {"another call's domain (VE2ABC -> W1AW)", true, v2::connectAckCrcDomain(kA, kW), false},
        {"a data ACK (domain 0)", true, tba::kDataAckCrcDomain, false},
        {"the CONNECT did not ask for a tone", false, v2::connectAckCrcDomain(kA, kB), false},
    };
    static_assert(sizeof(arms) / sizeof(arms[0]) == kToneArms, "one CTest per arm");
    for (int a = 0; a < kToneArms; a++) {
        if (a != only_arm) continue;
        const Arm& arm = arms[a];
        const uint32_t seed = 31u + static_cast<uint32_t>(a);  // the air each arm heard as one test
        ModemEngine alpha;
        auto connect = v2::ConnectFrame::makeConnect(
            kAlpha, kBravo, protocol::ConnectionConfig{}.mode_capabilities, 0xFF);
        if (arm.asks_for_tone) connect.flags |= v2::Flags::CONNECT_TONE_ACK_OK;
        ModemEngine bravo;
        const auto tone = bravo.transmitConnectAckTone(
            v2::connectAckTonePayload(v2::packConnectAckWord(pick)), 25, arm.domain, false);
        MonitorStation monitor;
        Collected c;
        feedMonitor(monitor, airOf({alpha.transmit(connect.serialize()), tone}, seed), c);
        int acks = 0;
        std::string summary;
        for (const auto& ev : c.events) {
            if (ev.kind == MonitorEvent::Kind::Frame && ev.has_frame_type &&
                ev.frame_type == v2::FrameType::CONNECT_ACK) {
                ++acks;
                summary = ev.summary;
                check(ev.from_hash == kB && ev.to_hash == kA && ev.frame_bytes == 4 && !ev.has_mode &&
                          !std::isfinite(ev.cfo_hz),
                      std::string(arm.what) + ": from the responder to the initiator, the word's 4 "
                      "bytes, no frame mode, no CFO (a tone pins it only to half a hypothesis step)");
            }
        }
        if (arm.shown) {
            check(acks == 1 && summary.find("(tone, 25 ms symbols)") != std::string::npos &&
                      summary.find("OFDM-CHIRP QPSK R1/2, 4 codewords/frame, peer SNR 12.0 dB") !=
                          std::string::npos,
                  std::string(arm.what) + ": the CONNECT_ACK and its pick shown once (\"" +
                      summary + "\")");
        } else {
            check(acks == 0, std::string(arm.what) + ": no CONNECT_ACK shown (" +
                                 std::to_string(acks) + ")");
        }
        check(monitor.followedSessions() == 1, std::string(arm.what) + ": the call followed");
    }
}

void testJoinBySeedThenIdentified() {
    std::printf("\n--- Joining mid-QSO: a direction known by its CRC seed, then named ---\n");
    ModemEngine tx;  // ALPHA's transmitter, mid-session (QPSK R1/2)
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    tx.setCarrierLdpcInterleaver(true);
    tx.setMcDpskSessionAddresses(kA, kB);
    const int cw = tx.getFixedFrameCodewords();
    auto data = [&](uint16_t seq, const std::string& text) {
        return tx.transmit(
            v2::makeFixedDataFrame(kAlpha, kBravo, seq, textBytes(text), CodeRate::R1_2, cw).serialize());
    };
    MonitorStation monitor;
    Collected c;
    // 1. Two DATA frames: the first is a held candidate, the second (another seq, same seed)
    //    confirms it; both are shown under placeholder addresses.
    feedMonitor(monitor, airOf({data(7, "joined late, one")}, 21), c);
    check(c.data_texts.empty(), "one frame of an unknown direction: held, nothing shown");
    feedMonitor(monitor, airOf({data(8, "joined late, two")}, 22), c);
    const bool placeholders = c.data_texts.size() == 2 && c.data_texts[0] == "joined late, one" &&
                              c.data_texts[1] == "joined late, two" && !c.data_from.empty() &&
                              c.data_from[0].size() > 1 && c.data_from[0][0] == '?' &&
                              c.data_from_hash[0] != kA;
    check(placeholders, "a second frame of the seed: both shown, in order, from a placeholder (" +
                            (c.data_from.empty() ? std::string("none") : c.data_from[0]) + ")");
    auto js = monitor.joinStats();
    check(js.candidates == 2 && js.seeds_confirmed == 1 && js.joins == 0,
          "two candidates, one seed confirmed by its second frame, no session joined yet");
    // 2. BRAVO's TURN_REQUEST names the pair: the placeholder direction is identified as
    //    ALPHA -> BRAVO, and their session is joined.
    feedMonitor(monitor,
                airOf({tx.transmit(v2::ControlFrame::makeTurnRequest(kBravo, kAlpha).serialize())}, 23), c);
    bool identified = false, joined = false;
    for (const auto& ev : c.events) {
        if (ev.kind == MonitorEvent::Kind::Identified) {
            identified = ev.from_hash == kA && ev.to_hash == kB && !ev.alias_from.empty() &&
                         ev.alias_from[0] == '?' && !c.data_from_hash.empty() &&
                         ev.alias_from_hash == c.data_from_hash[0];
        }
        if (ev.kind == MonitorEvent::Kind::SessionStart) {
            joined = ev.joined && ((ev.from_hash == kB && ev.to_hash == kA) ||
                                   (ev.from_hash == kA && ev.to_hash == kB));
        }
    }
    check(identified, "the TURN_REQUEST identifies the placeholders as ALPHA -> BRAVO");
    check(joined && monitor.followedSessions() == 1, "and joins their session (SessionStart, joined)");
    // 3. ALPHA's next frame is shown with the stations' addresses.
    const size_t before = c.data_texts.size();
    feedMonitor(monitor, airOf({data(9, "joined late, three")}, 24), c);
    check(c.data_texts.size() == before + 1 && c.data_texts.back() == "joined late, three" &&
              c.data_from_hash.back() == kA,
          "the next frame: shown once, from ALPHA's own address");
    js = monitor.joinStats();
    std::printf("  join stats: %llu candidates, %llu confirmed, %llu by pair, %llu joins, %llu "
                "identified; ladder %llu frames / %llu demods / %llu decodes / %llu recovered\n",
                static_cast<unsigned long long>(js.candidates),
                static_cast<unsigned long long>(js.seeds_confirmed),
                static_cast<unsigned long long>(js.seeds_by_pair),
                static_cast<unsigned long long>(js.joins),
                static_cast<unsigned long long>(js.identified),
                static_cast<unsigned long long>(js.ladder_frames),
                static_cast<unsigned long long>(js.ladder_demodulations),
                static_cast<unsigned long long>(js.ladder_decodes),
                static_cast<unsigned long long>(js.ladder_recovered));
    check(js.identified == 1 && js.joins == 1, "one identification, one join");
}

// The MC-DPSK session the join tests hear: ALPHA's transmitter mid-session on the ROBUST rung
// (DQPSK R1/4, 4 codewords).
struct McDpskSessionTx {
    ModemEngine tx;
    McDpskSessionTx() {
        const auto rung = protocol::connection_policy::ladderRungForId(protocol::LadderRungId::ROBUST);
        tx.setMCDPSKProfile(rung.num_carriers, rung.samples_per_symbol, 2);
        tx.joinConnectedSession(WaveformMode::MC_DPSK, rung.modulation, rung.code_rate);
        tx.setDataMode(rung.modulation, rung.code_rate);
        tx.setFixedFrameCodewords(rung.cw_count);
        tx.setMcDpskSessionAddresses(kA, kB);
    }
    std::vector<float> data(uint16_t seq, const std::string& text) {
        return tx.transmit(v2::DataFrame::makeData(kAlpha, kBravo, seq, text).serialize());
    }
};

// BUG-MONITOR-MCDPSK-NO-JOIN: the same join on an MC-DPSK session - the wideband scout's dual-listen
// MC-DPSK decoder solves the seed of a compact frame no hypothesis verifies; a second frame of the
// seed (another seq) confirms it.
void testMcDpskJoinBySeed() {
    std::printf("\n--- Joining mid-QSO an MC-DPSK session: its direction known by its CRC seed ---\n");
    McDpskSessionTx session;
    auto data = [&](uint16_t seq, const std::string& text) { return session.data(seq, text); };
    {
        MonitorStation monitor;
        Collected c;
        feedMonitor(monitor, airOf({data(7, "mc joined late, one")}, 41), c);
        check(c.data_texts.empty(), "MC-DPSK: one frame of an unknown direction: held, nothing shown");
        feedMonitor(monitor, airOf({data(8, "mc joined late, two")}, 42), c);
        const bool placeholders = c.data_texts.size() == 2 && c.data_texts[0] == "mc joined late, one" &&
                                  c.data_texts[1] == "mc joined late, two" && !c.data_from.empty() &&
                                  c.data_from[0].size() > 1 && c.data_from[0][0] == '?' &&
                                  c.data_from_hash[0] != kA;
        check(placeholders, "MC-DPSK: a second frame of the seed: both shown, in order, from a placeholder");
        auto js = monitor.joinStats();
        check(js.candidates == 2 && js.seeds_confirmed == 1 && js.mcdpsk_ambiguous == 0,
              "MC-DPSK: two candidates (one per frame, not per stage or hypothesis), one seed confirmed (" +
                  std::to_string(js.candidates) + " candidates)");
        feedMonitor(monitor, airOf({data(9, "mc joined late, three")}, 43), c);
        check(c.data_texts.size() == 3 && c.data_texts.back() == "mc joined late, three",
              "MC-DPSK: the next frame verifies by the known seed: shown once");
        check(monitor.joinStats().candidates == 2, "MC-DPSK: ...without another candidate");
    }
}

// The CPU bound on the MC-DPSK seed solve: a monitor told it is behind (setSeedSolveAllowed(false))
// solves nothing and counts the skips, and joins as soon as it is allowed again.
void testMcDpskSeedSolveBound() {
    std::printf("\n--- The MC-DPSK seed solve's CPU bound: a monitor behind real time solves nothing ---\n");
    McDpskSessionTx session;
    auto data = [&](uint16_t seq, const std::string& text) { return session.data(seq, text); };
    {
        MonitorStation monitor;
        Collected c;
        monitor.setSeedSolveAllowed(false);
        // 10 s more: the last frame's final stage waits for the longest rung's span (16-FSK).
        feedMonitor(monitor,
                    airOf({data(7, "mc behind, one"), data(8, "mc behind, two"),
                           std::vector<float>(10 * 48000, 0.0f)},
                          44),
                    c);
        auto js = monitor.joinStats();
        check(c.data_texts.empty() && js.candidates == 0 && js.mcdpsk_solve_skipped == 2,
              "CPU bound: a monitor behind real time solves nothing and counts the skips (" +
                  std::to_string(js.mcdpsk_solve_skipped) + " skipped)");
        monitor.setSeedSolveAllowed(true);
        feedMonitor(monitor, airOf({data(9, "mc caught up, one"), data(10, "mc caught up, two")}, 45), c);
        check(c.data_texts.size() == 2 && c.data_texts[0] == "mc caught up, one" &&
                  monitor.joinStats().mcdpsk_solve_skipped == 2,
              "CPU bound: allowed again, it joins on the next two frames");
    }
}

void testJoinOffFollowsNothing() {
    std::printf("\n--- join_mid_qso off: the frames of a session not heard connecting stay unseen ---\n");
    ModemEngine tx;
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    tx.setCarrierLdpcInterleaver(true);
    tx.setMcDpskSessionAddresses(kA, kB);
    const int cw = tx.getFixedFrameCodewords();
    MonitorStation::Options o;
    o.join_mid_qso = false;
    MonitorStation monitor(o);
    Collected c;
    const auto one = tx.transmit(
        v2::makeFixedDataFrame(kAlpha, kBravo, 1, textBytes("a"), CodeRate::R1_2, cw).serialize());
    const auto two = tx.transmit(
        v2::makeFixedDataFrame(kAlpha, kBravo, 2, textBytes("b"), CodeRate::R1_2, cw).serialize());
    feedMonitor(monitor, airOf({one, two}, 25), c);
    check(c.data_texts.empty() && monitor.receiverCount() == 1,
          "no scouts, no frames: the step-4 monitor (" + std::to_string(monitor.receiverCount()) +
              " receiver)");
}

void testCallbookNames() {
    std::printf("\n--- Callbook: learned from a heard CONNECT; a station heard by hash named as remembered ---\n");
    auto book = std::make_shared<Callbook>();
    MonitorStation::Options o;
    o.callbook = book;
    ModemEngine tx;  // not in a session: handshake frames go out as they do at a call
    {
        MonitorStation monitor(o);
        Collected c;
        auto connect = v2::ConnectFrame::makeConnect(kAlpha, kBravo,
                                                     protocol::ConnectionConfig{}.mode_capabilities, 0xFF);
        feedMonitor(monitor, airOf({tx.transmit(connect.serialize())}, 31), c);
        check(book->nameFor(kA) == kAlpha && book->nameFor(kB).empty() && book->size() == 1,
              "the CONNECT's sender is learned (its callsign hashes to its address), its peer "
              "(a hash in that frame) is not");
    }
    // A later run: BRAVO answers ALPHA's hash with a CONNECT_NAK (BRAVO's callsign, ALPHA's hash).
    MonitorStation monitor(o);
    Collected c;
    feedMonitor(monitor,
                airOf({tx.transmit(v2::ConnectFrame::makeConnectNakByHash(kBravo, kA).serialize())}, 32), c);
    bool seen = false;
    std::string from, to;
    for (const auto& ev : c.events) {
        if (ev.kind == MonitorEvent::Kind::Frame && ev.has_frame_type &&
            ev.frame_type == v2::FrameType::CONNECT_NAK) {
            seen = true;
            from = ev.from;
            to = ev.to;
        }
    }
    check(seen && from == kBravo && to == "~" + kAlpha,
          "the NAK: BRAVO as heard, ALPHA as remembered (from '" + from + "', to '" + to + "')");
    check(book->nameFor(kB) == kBravo && book->size() == 2, "BRAVO learned from its own NAK");
}

void testLongCallsignNames() {
    std::printf("\n--- An 11-character callsign with SSID: the monitor names both stations in full ---\n");
    // INV-CALLSIGN-CODEC-001: nothing cut (8P/VE2ABC was shown as 8P/VE2AB until 2026-12-10).
    const std::string kLong = "VP2V/VE2ABC-15";
    const std::string kShort = "W1AW";
    const uint32_t long_hash = v2::hashCallsign(kLong);
    const uint32_t short_hash = v2::hashCallsign(kShort);
    ModemEngine tx;
    MonitorStation monitor;
    Collected c;
    const auto connect = v2::ConnectFrame::makeConnect(kLong, kShort,
                                                       protocol::ConnectionConfig{}.mode_capabilities, 0xFF);
    const auto ack = v2::ConnectFrame::makeConnectAck(kShort, kLong, static_cast<uint8_t>(protocol::WaveformMode::MC_DPSK), Modulation::DBPSK, CodeRate::R1_4,
                                                      10.0f, 0.2f, 1);
    feedMonitor(monitor,
                airOf({tx.transmit(connect.serialize()), tx.transmit(ack.serialize()),
                       tx.transmit(v2::ControlFrame::makeIdent(kLong, kShort).serialize())},
                      33),
                c);
    bool connect_named = false, ack_named = false, ident_named = false;
    for (const auto& ev : c.events) {
        if (ev.kind != MonitorEvent::Kind::Frame || !ev.has_frame_type) continue;
        if (ev.frame_type == v2::FrameType::CONNECT) connect_named = ev.from == kLong;
        if (ev.frame_type == v2::FrameType::CONNECT_ACK) ack_named = ev.from == kShort && ev.to == kLong;
        if (ev.frame_type == v2::FrameType::IDENT) ident_named = ev.from == kLong;
    }
    check(connect_named && ack_named, "the CONNECT and its ACK show both full callsigns");
    check(ident_named, "the IDENT shows the full callsign");
    check(monitor.nameOf(long_hash) == kLong && monitor.nameOf(short_hash) == kShort,
          "both stations named in full ('" + monitor.nameOf(long_hash) + "', '" +
              monitor.nameOf(short_hash) + "')");
}

void testNoiseShowsNothing() {
    std::printf("\n--- A joining monitor on noise: nothing shown ---\n");
    MonitorStation monitor;
    std::vector<float> air(30 * 48000);
    std::mt19937 rng(31);
    std::normal_distribution<double> noise(0.0, 0.05);
    for (auto& v : air) v = static_cast<float>(noise(rng));
    Collected c;
    feedMonitor(monitor, air, c);
    size_t frames = 0, sessions = 0;
    for (const auto& ev : c.events) {
        frames += ev.kind == MonitorEvent::Kind::Frame ? 1 : 0;
        sessions += ev.kind == MonitorEvent::Kind::SessionStart ? 1 : 0;
    }
    const auto js = monitor.joinStats();
    std::printf("  30 s of noise: %zu frames, %zu sessions, %llu seed candidates\n", frames, sessions,
                static_cast<unsigned long long>(js.candidates));
    check(frames == 0 && sessions == 0, "30 s of noise: no frame, no session");
}

// BUG-MONITOR-LONE-FRAME-NO-PICK: a direction receiver that never heard the connect pick (its
// session joined mid-QSO, or its CONNECT_ACK missed) and a lone frame at another rung. The rung
// ladder (StreamingDecoder::setMonitorRungLadder) recovers it; without it the frame is lost.
void loneFrameRungLadder(WaveformMode wf, Modulation mod, CodeRate rate, const std::string& text,
                         uint32_t seed, uint64_t max_demods, uint64_t max_decodes) {
    std::printf("\n--- A lone frame at a rung the receiver was never told: the rung ladder (%s %s %s) ---\n",
                protocol::waveformModeToString(wf), modulationToString(mod), codeRateToString(rate));
    SessionFollower f(kA, kB, 0);
    ModemEngine tx;
    tx.joinConnectedSession(wf, mod, rate);
    tx.setCarrierLdpcInterleaver(true);
    tx.setMcDpskSessionAddresses(kA, kB);
    const int cw = tx.getFixedFrameCodewords();
    const auto air = onAir(
        tx.transmit(v2::makeFixedDataFrame(kAlpha, kBravo, 3, textBytes(text), rate, cw).serialize()),
        seed);
    auto connectNoPick = [&](ModemEngine& rx, bool ladder) {
        rx.setSynchronousMode(true);
        auto apply = [&](StationAction a) {
            applyStationAction(rx, a, f.addresses(SessionFollower::kHearsInitiator));
        };
        StationAction a;
        a.kind = StationAction::Kind::Waveform;
        a.waveform = wf;
        a.has_waveform = true;
        apply(a);
        a = StationAction{};
        a.kind = StationAction::Kind::PhyMask;
        a.enabled = true;
        apply(a);
        a = StationAction{};
        a.kind = StationAction::Kind::ConnectionState;
        a.state = static_cast<int>(ConnectionState::CONNECTED);
        apply(a);
        a = StationAction{};
        a.kind = StationAction::Kind::HandshakeConfirmed;
        apply(a);
        rx.setMonitorRungLadder(ladder);
    };
    ModemEngine without, with;
    connectNoPick(without, false);
    connectNoPick(with, true);
    check(decodedData(without, air, text) == 0,
          "ladder off: the frame is lost at the receiver's default rung (the bug)");
    check(decodedData(with, air, text) == 1, "ladder on: the frame decodes");
    const auto s = with.monitorLadderStats();
    std::printf("  ladder: %llu frames, %llu demodulations, %llu decodes, %llu recovered\n",
                static_cast<unsigned long long>(s.frames),
                static_cast<unsigned long long>(s.demodulations),
                static_cast<unsigned long long>(s.decodes),
                static_cast<unsigned long long>(s.recovered));
    check(s.recovered == 1 && s.demodulations <= max_demods && s.decodes <= max_decodes,
          "one frame recovered within the stated bound (<= " + std::to_string(max_demods) +
              " demodulations, <= " + std::to_string(max_decodes) + " decodes)");
    check(without.monitorLadderStats().frames == 0, "a receiver without the ladder never runs it");
}

void testLoneFrameRungLadder() {
    // The bounds stated in StreamingDecoder::recoverLoneFrameAtMonitorRungs: 7 demodulations and
    // 7 decodes wideband, 10 decodes at 500 Hz (+1 restoring demodulation only when none decodes).
    loneFrameRungLadder(WaveformMode::OFDM_CHIRP, Modulation::QAM16, CodeRate::R2_3,
                        "lone frame, 16QAM session", 41, 7, 7);
    loneFrameRungLadder(WaveformMode::OFDM_NARROW, Modulation::QPSK, CodeRate::R2_3,
                        "lone frame, 500 Hz QPSK R2/3 session", 43, 7, 10);
}

}  // namespace

int main(int argc, char** argv) {
    // `test_monitor_station debug [test]`: the modem's log at that level; a test name runs only it.
    LogLevel level;
    if (argc > 1 && parseLogLevel(argv[1], level)) setLogLevel(level);
    // CTest runs one test per process (tests/CMakeLists.txt MonitorStation_<name>): under ASan the
    // whole file took ~1100-1500 s against its 1200 s guard (CI 2026-12-08); one test each stays far
    // inside it and the sections run in parallel.
    const std::string only = argc > 2 ? argv[2] : "";
    bool matched = only.empty();
    auto run = [&](const char* name, void (*fn)()) {
        if (only.empty() || only == name) {
            matched = true;
            fn();
        }
    };
    run("follower", testFollowerDerivation);
    run("queue", testQueue);
    run("addresses", testPerDirectionAddresses);
    run("connect", testMonitorStationConnect);
    run("seq", testSeqShownOnlyWhereMeaningful);
    run("joinoff", testJoinOffFollowsNothing);
    run("join", testJoinBySeedThenIdentified);
    run("mcjoin", testMcDpskJoinBySeed);
    run("mcbehind", testMcDpskSeedSolveBound);
    run("ladder", testLoneFrameRungLadder);
    run("noise", testNoiseShowsNothing);
    run("callbook", testCallbookNames);
    run("long callsigns", testLongCallsignNames);
    run("tone0", [] { testToneConnectAck(0); });
    run("tone1", [] { testToneConnectAck(1); });
    run("tone2", [] { testToneConnectAck(2); });
    run("tone3", [] { testToneConnectAck(3); });
    if (!matched) {
        std::printf("no test named \"%s\"\n", only.c_str());
        return 2;
    }
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
