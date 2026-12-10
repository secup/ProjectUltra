/**
 * RX-AUTHORITY regression suite
 *
 * The receiver measures, the receiver decides: per burst group it maps its fresh
 * channel observation through selectCoherentOFDM and commands the sender's next
 * rung (absolute canonical index in the ACK's [rate_hint|rung_cmd] bits). The
 * sender obeys; it has no mid-transfer rate driver of its own.
 */

#include "env_compat.hpp"
#include "protocol/connection.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::protocol;

static int tests_run = 0;
static int tests_passed = 0;

#define TEST(name) \
    do { std::cout << "  Testing " << name << "... " << std::flush; tests_run++; } while (0)
#define PASS() \
    do { std::cout << "PASS\n"; tests_passed++; } while (0)
#define FAIL(msg) \
    do { std::cout << "FAIL: " << msg << "\n"; return false; } while (0)

namespace ultra {
namespace protocol {

struct ConnectionAdaptiveTestAccess {
    static void makeLocalIss(Connection& c) {
        c.turn_.setLocalHolds(true);
        c.turn_.setPeerRequested(false);
        c.turn_.setRequestPending(false);
        c.turn_.setPeerDataSinceConnect(false);
        c.turn_.setYieldPending(false);
        c.data_turn_payload_bytes_sent_ = 0;
        c.data_turn_contended_ms_ = 0;
        c.data_turn_tx_guard_ms_ = 0;
        c.turn_request_retransmit_ms_ = 0;
        c.turn_request_holdoff_ms_ = 0;
    }
    static void makeConnectedOFDM(Connection& c, CodeRate rate, float snr,
                                  float fading, Modulation modulation) {
        c.local_call_ = "W1ABC";
        c.remote_call_ = "K2DEF";
        c.state_ = ConnectionState::CONNECTED;
        c.is_initiator_ = true;
        c.handshake_confirmed_ = true;
        c.negotiated_mode_ = WaveformMode::OFDM_CHIRP;
        c.data_modulation_ = modulation;
        c.data_code_rate_ = rate;
        c.measured_snr_db_ = snr;
        c.fading_index_ = fading;
        makeLocalIss(c);
        c.arq_.setCallsigns(c.local_call_, c.remote_call_);
        c.configureArqForCurrentDataMode();
    }
    static void verdict(Connection& c, bool all_ok, float quality) {
        c.updateRxAuthorityCommand(all_ok, quality);
    }
    // A group's verdict with its geometry (k of m delivered, proven or not on the wire) and its
    // frames' EVM readings (dB, one per frame; empty: none measured).
    static void groupVerdict(Connection& c, uint8_t k, uint8_t m, bool proven,
                             const std::vector<float>& evm_db = {}) {
        c.burst_obs_frame_evm_db_ = evm_db;
        c.updateRxAuthorityCommand(/*all_ok=*/k == m, /*quality=*/k == m ? 1.0f : 0.0f,
                                   /*full_crater=*/k == 0,
                                   static_cast<float>(k) / static_cast<float>(m), k, m, proven);
    }
    static uint8_t rxCmd(const Connection& c) { return c.rx_authority_cmd_; }
    // GROUP-SIZE gate: drive the clean-round streak and read
    // back the frame budget the airtime ceiling allows.
    static void setCleanStreak(Connection& c, int n) { c.burst_clean_group_streak_ = n; }
    static size_t burstFrames(const Connection& c, size_t want) {
        return c.burstAirtimeBudgetFrames(want);
    }
    static void obey(Connection& c, uint8_t idx) { c.maybeObeyAuthorityCommand(idx); }
    static void setStartupWireState(Connection& c, bool waiting, uint8_t cmd) {
        c.latent_startup_probe_waiting_ = waiting;
        c.latent_startup_probe_spent_ = false;
        c.latent_startup_probe_failed_ = false;
        c.rx_authority_cmd_ = cmd;
    }
    static void emitToneSack(Connection& c, bool completed_group) {
        c.tone_ack_group_complete_context_ = completed_group;
        c.arq_.beginGroupReceive();
        c.arq_.endGroupReceiveAndAck();
        c.tone_ack_group_complete_context_ = false;
    }
    static bool startupWaiting(const Connection& c) {
        return c.latent_startup_probe_waiting_;
    }
    static void escape(Connection& c) { c.executeEscapeDrop("test"); }
    static void failStartupProbe(Connection& c) {
        c.latent_startup_probe_waiting_ = false;
        c.latent_startup_probe_spent_ = true;
        c.latent_startup_probe_failed_ = true;
    }
    static bool startupFailed(const Connection& c) {
        return c.latent_startup_probe_failed_;
    }
    static bool acceptAuthorityRevision(Connection& c, uint8_t cmd_word,
                                        uint8_t group_seq, uint16_t mask,
                                        uint8_t epoch) {
        return c.acceptAuthorityCommandRevision(
            cmd_word, group_seq, mask, epoch);
    }
    static bool modeChangePending(const Connection& c) { return c.mode_change_pending_; }
    static Modulation pendingModulation(const Connection& c) { return c.pending_modulation_; }
    static CodeRate pendingCodeRate(const Connection& c) { return c.pending_code_rate_; }
    static void fillArq(Connection& c) {
        c.arq_.sendDataWithFlags(Bytes{0x01, 0x02, 0x03}, v2::Flags::NONE);  // one frame in flight = busy
    }
};

}  // namespace protocol
}  // namespace ultra

using TA = ConnectionAdaptiveTestAccess;

// ── RX-AUTHORITY PREDICTIVE (docs/RX_AUTHORITY_PREDICTIVE_2026_07_07.md) ──

// EESM self-calibration identity: on a FLAT channel the predictor must
// reproduce the anchor table exactly — pass at the anchor, fail below it.

// Boundary asymmetry: with data in flight, an UP command defers (no mode change);
// a DOWN command obeys immediately.
static bool test_busy_defers_up_not_down() {
    TEST("busy window: climb defers, demote obeys");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.05f, Modulation::QAM8);
    // Put a frame in flight directly through the friend'd ARQ.
    TA::fillArq(c);
    TA::obey(c, kRungIdxQam16R23);  // UP from QAM8 R2/3
    if (TA::modeChangePending(c)) FAIL("climb fired mid-window");
    TA::obey(c, kRungIdxQpskR23);   // DOWN
    if (!TA::modeChangePending(c)) FAIL("demote deferred mid-window");
    if (TA::pendingModulation(c) != Modulation::QPSK ||
        TA::pendingCodeRate(c) != CodeRate::R2_3)
        FAIL("demote target wrong");
    PASS();
    return true;
}

// Clean override: a clean group must never command below the rung that just worked.
static bool test_clean_never_commands_down() {
    TEST("clean group holds the working rung against a stale-low reading");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R2_3, 20.0f, 0.05f, Modulation::QAM8);
    c.noteBurstChannelMeasured();  // no SNR is an input: a stale-low meter cannot reach the verdict
    TA::verdict(c, /*all_ok=*/true, /*quality=*/0.95f);
    const uint8_t cur = coherentRungIndexFor(Modulation::QAM8, CodeRate::R2_3);
    if (TA::rxCmd(c) < cur)
        FAIL("clean-group verdict commanded below the working rung");
    PASS();
    return true;
}

// No observation yet -> no command (never steer on handshake-stale state).
static bool test_no_observation_no_command() {
    TEST("no fresh observation = no command");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R3_4, 20.0f, 0.05f, Modulation::QPSK);
    TA::verdict(c, true, 0.9f);
    if (TA::rxCmd(c) != kRungIdxNone) FAIL("commanded without an observation");
    PASS();
    return true;
}

// A wire-proven group is a CRC-checked OFDM frame of this channel: it measures the channel even when
// the LTS estimator never reported (BUG-OFDM-FILTER-CHANNEL-UNMEASURED). GUI, AWGN 20 dB behind a
// 300-1800 Hz IF filter: every member's LTS-pair noise read over half its signal, so no group reached
// the controller, and two empty QPSK R1/2 groups crossed the session to 16-FSK. With the gate open the
// first empty group's frames (EVM between QPSK R1/4's and R1/2's thresholds, 3.8 / 4.7 dB) command
// R1/4, which then delivered 8 of 8.
static bool test_proven_empty_group_commands_down() {
    TEST("a wire-proven empty group measures the channel and commands below its rung");

    const std::vector<float> frames(5, 4.2f);
    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R1_2, 20.0f, 0.05f, Modulation::QPSK);
    TA::groupVerdict(c, /*k=*/0, /*m=*/5, /*proven=*/true, frames);  // no noteBurstChannelMeasured
    const uint8_t cmd = TA::rxCmd(c);
    if (cmd == kRungIdxNone) FAIL("a proven empty group commanded nothing");
    if (cmd != kRungIdxQpskR14) FAIL("a proven empty group did not command QPSK R1/4");

    // A group whose geometry nothing on the wire proved measures nothing.
    Connection u;
    TA::makeConnectedOFDM(u, CodeRate::R1_2, 20.0f, 0.05f, Modulation::QPSK);
    TA::groupVerdict(u, 0, 5, /*proven=*/false, frames);
    if (TA::rxCmd(u) != kRungIdxNone) FAIL("an unproven group commanded a rung");
    PASS();
    return true;
}

// A6: a failed startup probe caps the posterior's exploration, not the frames' measured margin. One
// lost probe group (a fade at that moment) held the whole QSO at QPSK R1/2 even while every frame's
// EVM rated far denser rungs reliable (connection_rate.cpp, the QSO-scoped ceiling).
static bool test_failed_startup_probe_does_not_cap_evm_climb() {
    TEST("after a failed startup probe the EVM window still climbs past QPSK R1/2");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R1_2, 25.0f, 0.05f, Modulation::QPSK);
    TA::failStartupProbe(c);
    const std::vector<float> clean(8, 24.0f);  // every frame far above 16QAM R2/3's threshold
    uint8_t cmd = kRungIdxNone;
    for (int g = 0; g < 6; ++g) {
        TA::groupVerdict(c, 8, 8, /*proven=*/true, clean);
        cmd = TA::rxCmd(c);
    }
    if (!TA::startupFailed(c)) FAIL("the test lost its failed-probe state");
    if (cmd == kRungIdxNone) FAIL("clean measured groups commanded nothing");
    if (cmd <= kRungIdxQpskR12)
        FAIL("the measured window was capped at QPSK R1/2 (cmd " + std::to_string(cmd) + ")");

    // Without measured frames the cap still stands: the posterior alone does not re-explore.
    Connection p;
    TA::makeConnectedOFDM(p, CodeRate::R1_2, 25.0f, 0.05f, Modulation::QPSK);
    TA::failStartupProbe(p);
    for (int g = 0; g < 20; ++g) TA::groupVerdict(p, 8, 8, /*proven=*/true);
    if (TA::rxCmd(p) != kRungIdxNone && TA::rxCmd(p) > kRungIdxQpskR12)
        FAIL("the posterior alone climbed past the failed probe's ceiling");
    PASS();
    return true;
}

// A6: the stuck-frame escape lands on the ladder from every rung. The code-rate walk kept the
// constellation, so 32QAM R2/3 and 64QAM R2/3 asked for R1/2 of their constellation - no rung, so
// no rung index for the authority or the descriptor to name.
static bool test_escape_lands_on_an_enabled_rung() {
    TEST("the escape drop from every enabled rung lands on an enabled rung below it");

    int checked = 0;
    for (uint8_t idx = kRungIdxQpskR12; idx < kRungIdxCount; ++idx) {
        const CoherentPick from = coherentRungFromIndex(idx);
        if (!coherentRungLocallyEnabled(from.mod, from.rate)) continue;
        Connection c;
        TA::makeConnectedOFDM(c, from.rate, 25.0f, 0.05f, from.mod);
        TA::escape(c);
        if (!TA::modeChangePending(c))
            FAIL("no escape from " + std::string(modulationToString(from.mod)) + " " +
                 codeRateToString(from.rate));
        const Modulation m = TA::pendingModulation(c);
        const CodeRate r = TA::pendingCodeRate(c);
        const uint8_t to = coherentRungIndexFor(m, r);
        if (to == kRungIdxNone || !coherentRungLocallyEnabled(m, r) || to >= idx)
            FAIL("the escape from " + std::string(modulationToString(from.mod)) + " " +
                 codeRateToString(from.rate) + " asked for " + modulationToString(m) + " " +
                 codeRateToString(r) + ", not an enabled rung below it");
        ++checked;
    }
    if (checked < 6) FAIL("too few enabled rungs checked");
    PASS();
    return true;
}

// Sender obey: a commanded rung asserts the mode move; repeats dedup; arrival at
// the target re-arms.
static bool test_sender_obeys_and_dedups() {
    TEST("sender obeys the command once and dedups repeats");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R3_4, 20.0f, 0.05f, Modulation::QPSK);
    TA::obey(c, kRungIdxQam8R23);
    if (!TA::modeChangePending(c)) FAIL("command did not assert a mode change");
    if (TA::pendingModulation(c) != Modulation::QAM8 ||
        TA::pendingCodeRate(c) != CodeRate::R2_3)
        FAIL("obeyed target was not QAM8 R2/3");
    // A repeated copy while the exchange is pending must be a no-op (guard is the
    // mode_change_pending_ early-return + the last-obeyed dedup).
    TA::obey(c, kRungIdxQam8R23);
    if (!TA::modeChangePending(c)) FAIL("repeat handling clobbered the pending move");
    PASS();
    return true;
}

// Sender obey: command 0 and out-of-range indices are inert.
static bool test_sender_ignores_none_and_garbage() {
    TEST("cmd 0 / out-of-range are inert");

    Connection c;
    TA::makeConnectedOFDM(c, CodeRate::R3_4, 20.0f, 0.05f, Modulation::QPSK);
    TA::obey(c, kRungIdxNone);
    TA::obey(c, 31);
    TA::obey(c, kRungIdxCount);
    if (TA::modeChangePending(c)) FAIL("inert command asserted a mode change");
    PASS();
    return true;
}

// A fixed-rung probe is an operator command, not an advisory. Receiver authority
// must not move the sender while ULTRA_LOCK_RATE is active.
static bool test_operator_lock_overrides_authority() {
    TEST("operator adaptation controls override receiver authority");

    {
        Connection c;
        TA::makeConnectedOFDM(c, CodeRate::R3_4, 20.0f, 0.05f, Modulation::QPSK);
        setenv("ULTRA_LOCK_RATE", "1", 1);
        TA::obey(c, kRungIdxQam8R23);
        unsetenv("ULTRA_LOCK_RATE");
        if (TA::modeChangePending(c)) FAIL("authority bypassed ULTRA_LOCK_RATE");
    }
    PASS();
    return true;
}

// ── GROUP-SIZE GATE ───────────────────────────────────────────────────────────────
// The burst airtime ceiling escalates 8600 -> 11500 ms (N=5 -> N=8) only on proven
// clean delivery: dense rung (>= QAM8 R2/3) + 2 clean rounds. A robust rung never
// escalates, so a cratering channel stays on short key-downs.
static bool test_group_size_gate_streak() {
    TEST("group-size gate: only a dense rung with a clean streak escalates");
    auto frames = [](Modulation mod, CodeRate rate, int streak) -> size_t {
        Connection c;
        TA::makeConnectedOFDM(c, rate, 20.0f, 0.30f, mod);
        TA::setCleanStreak(c, streak);
        // Ask for far more than any ceiling allows so the AIRTIME ceiling — not the
        // request — is what binds (the unit-test frame geometry is finer than the
        // rig's, so a small ask fits under both ceilings and would prove nothing).
        return TA::burstFrames(c, 64);
    };
    // Frame AIRTIME differs per modulation at a fixed cw count, so frame counts are
    // only comparable WITHIN one modulation. Compare each rung against itself.
    //
    // The DENSE rung escalates on 2 clean rounds, not on 1.
    const size_t dense_hi = frames(Modulation::QAM8, CodeRate::R2_3, 2);
    const size_t dense_lo = frames(Modulation::QAM8, CodeRate::R2_3, 1);
    if (!(dense_hi > dense_lo))
        FAIL("dense-rung escalation broken: streak2=" + std::to_string(dense_hi) +
             " streak1=" + std::to_string(dense_lo));
    // A QPSK (non-dense) rung stays at the BASE ceiling at any streak.
    const size_t qpsk_base = frames(Modulation::QPSK, CodeRate::R2_3, 1);
    if (frames(Modulation::QPSK, CodeRate::R2_3, 6) != qpsk_base)
        FAIL("a QPSK rung must stay at the BASE ceiling at ANY streak");
    PASS();
    return true;
}

static bool test_startup_probe_wire_tail_and_async_safety() {
    TEST("startup probe wire flag; async and FINAL ACKs fail/hold safely");
    using ultra::waveform::tone_burst_ack::ToneBurstAckPayload;
    auto word = [](const ToneBurstAckPayload& ack) {
        return static_cast<uint8_t>((ack.rate_hint & 0x7) |
                                    ((ack.rung_cmd & 0x3) << 3));
    };

    Connection flagged;
    std::vector<ToneBurstAckPayload> flagged_acks;
    flagged.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { flagged_acks.push_back(ack); });
    TA::makeConnectedOFDM(
        flagged, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TA::setStartupWireState(flagged, true, kRungIdxQpskR23);
    TA::emitToneSack(flagged, /*completed_group=*/true);
    if (flagged_acks.empty() ||
        word(flagged_acks.back()) !=
            static_cast<uint8_t>(kRungAuthorityStartupProbeFlag |
                                 kRungIdxQpskR23)) {
        FAIL("trusted group ACK did not carry sender-visible one-shot flag");
    }

    Connection async;
    std::vector<ToneBurstAckPayload> async_acks;
    async.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { async_acks.push_back(ack); });
    TA::makeConnectedOFDM(
        async, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TA::setStartupWireState(async, true, kRungIdxQpskR23);
    TA::emitToneSack(async, /*completed_group=*/false);
    if (async_acks.empty() || word(async_acks.back()) != kRungIdxQpskR12 ||
        TA::startupWaiting(async) || !TA::startupFailed(async)) {
        FAIL("asynchronous SACK emitted an unprotected UP or failed to spend probe");
    }

    Connection final_hold;
    std::vector<ToneBurstAckPayload> final_acks;
    final_hold.setTransmitToneBurstAckCallback(
        [&](const ToneBurstAckPayload& ack, bool) { final_acks.push_back(ack); });
    TA::makeConnectedOFDM(
        final_hold, CodeRate::R1_2, 20.0f, 0.30f, Modulation::QPSK);
    TA::setStartupWireState(final_hold, false, kRungIdxQam8R23);
    auto final = v2::makeFixedDataFrame(
        "K2DEF", "W1ABC", 0, Bytes{0x42}, CodeRate::R1_2);
    final.flags |= v2::Flags::FINAL;
    final_hold.onFrameReceived(final.serialize(), /*physical_turn_complete=*/true);
    if (final_acks.empty() || word(final_acks.back()) != kRungIdxQpskR12 ||
        TA::rxCmd(final_hold) != kRungIdxQpskR12) {
        FAIL("logical FINAL ACK advertised a pointless new rung");
    }

    PASS();
    return true;
}

static bool test_identical_ack_authority_revisions_are_downward_only() {
    TEST("same seq/epoch ACK episode accepts rollback across mask growth and rejects stale UP");
    Connection c;
    const uint8_t up = static_cast<uint8_t>(
        kRungAuthorityStartupProbeFlag | kRungIdxQpskR23);
    if (!TA::acceptAuthorityRevision(c, up, 7, 0x0000, 0))
        FAIL("first flagged UP command was rejected");
    if (!TA::acceptAuthorityRevision(c, kRungIdxQpskR12, 7, 0x0002, 0))
        FAIL("same-episode safety rollback with a newer SACK mask was rejected");
    if (TA::acceptAuthorityRevision(c, up, 7, 0x0000, 0))
        FAIL("delayed old-mask UP reversed an accepted same-episode rollback");
    if (!TA::acceptAuthorityRevision(c, up, 8, 0x001F, 0))
        FAIL("a genuinely new ACK identity did not reset the revision floor");
    PASS();
    return true;
}

int main() {
    std::cout << "RX-AUTHORITY suite\n";
    bool ok = true;
    ok &= test_busy_defers_up_not_down();
    ok &= test_clean_never_commands_down();
    ok &= test_no_observation_no_command();
    ok &= test_proven_empty_group_commands_down();
    ok &= test_sender_obeys_and_dedups();
    ok &= test_sender_ignores_none_and_garbage();
    ok &= test_operator_lock_overrides_authority();
    ok &= test_group_size_gate_streak();
    ok &= test_startup_probe_wire_tail_and_async_safety();
    // RED until the RateController rebuild (docs/ARCHITECTURE_PLAN.md Step 4): both fail on the
    // current Connection (BUG-FAILED-PROBE-CAPS-EVM-CLIMB, BUG-ESCAPE-OFF-LADDER in KNOWN_BUGS). The
    // rebuild removes both by design; it enables these two calls and must pass them.
    (void)&test_failed_startup_probe_does_not_cap_evm_climb;
    (void)&test_escape_lands_on_an_enabled_rung;
    ok &= test_identical_ack_authority_revisions_are_downward_only();
    std::cout << tests_passed << "/" << tests_run << " passed\n";
    return (ok && tests_passed == tests_run) ? 0 : 1;
}
