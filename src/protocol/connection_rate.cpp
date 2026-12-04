// Connection - rate authority: escape drops, RX authority commands, retx pacing,
// data-mode application, ladder telemetry, mode-change commits
// Split from connection.cpp (code move only).

#include <chrono>
#include <atomic>
#include "connection.hpp"
#include <map>
#include "link_control_plan.hpp"
#include "mcdpsk_frame.hpp"
#include "connection_policy.hpp"
#include "descriptor_window_anchor.hpp"
#include "sync/acquisition_mode.hpp"
#include "ofdm/carrier_motion.hpp"
#include "waveform_selection.hpp"
#include "ultra/logging.hpp"
#include <algorithm>
#include <bit>
#include <cctype>
#include <limits>
#include <filesystem>
#include "connection_internal.hpp"

namespace ultra {
namespace protocol {

namespace {
float modeEfficiency(Modulation mod, CodeRate rate) {
    return estimateWideOFDMRawBps(mod, rate);
}

bool isFasterMode(Modulation candidate_mod, CodeRate candidate_rate,
                  Modulation current_mod, CodeRate current_rate) {
    return modeEfficiency(candidate_mod, candidate_rate) >
           modeEfficiency(current_mod, current_rate) + 0.05f;
}

}

// Retransmit depth at which a stuck in-flight frame triggers a one-rung ESCAPE-drop. 5 is well
// above the 1-3 retx a frame needs at a SUSTAINABLE rate on a fading channel, and well below
// max_retries (15) — so a frame the current (over-climbed) rate genuinely cannot push through
// drops to a robust rung before it dies, but ordinary Moderate retx don't trip it.
static constexpr int kStuckRetransmitEscape = 5;



bool Connection::entryRateCapsApply() const {
    return negotiated_mode_ == WaveformMode::OFDM_CHIRP;
}

bool Connection::rateAdaptationActive() const {
    if (!adaptive_rate_enabled_) return false;
    // enterConnected(false) is the QSO-scoped operator-profile pin established by
    // either serialized CONNECT fields or a valid environment force.  It must gate
    // every actuator (receiver authority, escapes and the legacy controller), not just
    // the latent startup probe.  Keep the live env check too so a force applied while
    // connected fails closed; an invalid value is AUTO and does not freeze anything.
    if (!latent_startup_probe_allowed_ || environmentForcesDataProfile()) return false;
    const char* l = std::getenv("ULTRA_LOCK_RATE");
    if (l != nullptr && std::atoi(l) != 0) return false;  // operator pin always wins
    // Connected wideband OFDM adapts (the fade-riding ladder); narrowband with its switch.
    // MC-DPSK has its own rung commands.
    return ofdmRateLadderActive();
}

bool Connection::ofdmRateLadderActive() const {
    return negotiated_mode_ == WaveformMode::OFDM_CHIRP ||
           (negotiated_mode_ == WaveformMode::OFDM_NARROW &&
            connection_policy::narrowRateAdaptationEnabled());
}

// Shared escape ACTION (§RETX_PACING_DESIGN_2026_07_03 §2.2 — refactored out of
// maybeEscapeStuckFrame so the collapse-conditioned round escape REUSES it, not forks it).
// All guards (rateAdaptationActive, CONNECTED, mode_change_pending_, floor, in-flight)
// stay with the CALLERS — they keep first refusal exactly as before.
//
// DESC-SWITCH Phase-1 scope gate (docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §7):
// the escape drops fire MID-WINDOW (frames in flight, bypassing the clean-boundary gate
// BY DESIGN) — a descriptor-committed regrid here is only era-safe under the move-epoch
// machinery. These sender-initiated escapes stay on the legacy
// requestModeChange exchange — DELIBERATELY, Phase 2 included: they
// fire on zero-ACK evidence, i.e. precisely when the tone-burst control plane from the
// peer has gone silent, so a descriptor-only (announce-and-hope) commit would be aimed
// at a receiver that is demonstrably not confirming reception — the synchronized
// exchange doubles as the deaf-peer escalation (§6.5/§6 row 7). The RECEIVER-commanded
// demote (RX-RATE-CMD Phase 2, maybeApplyRxRateCommand below) is the mid-window case
// that DOES ride the descriptor commit: a command in hand proves the reverse control
// channel is alive, and the ARQ abort inside commitLocalModeSwitch bumps the epoch
// (setCodeRate rate-abort, or the abortPendingTx payload-drop bump for same-rate regrids) for era safety.
void Connection::executeEscapeDrop(const char* trigger) {
    if (data_modulation_ == Modulation::QAM16 ||
        data_modulation_ == Modulation::QAM8) {
        // QAM8 takes the same dense-constellation escape EXIT as QAM16 (never the
        // rate walk, which slides QAM8 to the strictly-dominated R1/4). Differences handled below: no
        // noteQam16Demoted (QAM8 has no climb-in cooldown to meter) and no midrung
        // landing (that lever targets 16QAM R1/2).
        const bool esc_is_qam16 = data_modulation_ == Modulation::QAM16;
        // QAM16 top-gear stuck on a fade. When QAM16 craters off the decodability cliff it may emit
        // NO tone-burst ack at all, so the receiver authority never commands down from it - this
        // escape is the sender's only exit. Demote STRAIGHT to the robust QPSK R3/4 home gear (not a
        // QAM16 code-rate step - from EITHER QAM16 rate). requestModeChange re-anchors both
        // stations at a clean boundary.
        // MID-RUNG landing: the escape lands at 16QAM R1/2 (raw ~2.45k, ~2x the
        // FEC margin; the channel that craters R2/3 often still carries R1/2, and it
        // stays on QAM16 ⇒ no reclimb cooldown) unless already there — a second escape
        // then takes the QPSK R3/4 exit below.
        const bool midrung_exit = esc_is_qam16 && data_code_rate_ != CodeRate::R1_2;
        Modulation esc_mod =
            midrung_exit ? Modulation::QAM16 : Modulation::QPSK;
        CodeRate esc_rate =
            midrung_exit ? CodeRate::R1_2 : CodeRate::R3_4;
        // ENABLED-LADDER: escape landings are fixed rungs — snap them
        // through the enabled table like every other rung-index consumer.
        {
            const uint8_t esc_snapped = snapRungIndexDownToEnabled(
                coherentRungIndexFor(esc_mod, esc_rate));
            if (esc_snapped != kRungIdxNone) {
                const CoherentPick p = coherentRungFromIndex(esc_snapped);
                esc_mod = p.mod;
                esc_rate = p.rate;
            }
        }
        // Log-truth + no-op guard: snapshot the CURRENT rung BEFORE the
        // descriptor commit mutates data_modulation_/data_code_rate_, so the log
        // names the real from -> to rungs. And if the escape target IS the current
        // rung (e.g. it raced an authority obey that already landed there),
        // skip: re-committing burns an epoch bump + re-encode for nothing.
        const Modulation esc_from_mod = data_modulation_;
        const CodeRate esc_from_rate = data_code_rate_;
        if (esc_mod == esc_from_mod && esc_rate == esc_from_rate) {
            LOG_MODEM(WARN,
                      "Connection: ESCAPE-drop target %s %s == current rung (%s) — "
                      "already landed (authority/escape race), skipping",
                      modulationToString(esc_mod), codeRateToString(esc_rate), trigger);
            return;
        }
        // Silence is negative evidence: unlike a receiver-carried rung command,
        // it does not prove the peer can hear a descriptor.  A unilateral regrid
        // here can leave the receiver slicing the new rate as the stale one for
        // minutes.  Always use the synchronized MODE_CHANGE exchange; the
        // peer keeps the old geometry until it decodes and ACKs the request.
        ++consecutive_escape_drops_;
        LOG_MODEM(WARN, "Connection: ESCAPE-drop %s %s -> %s %s (%s) via MODE_CHANGE",
                  modulationToString(esc_from_mod),
                  codeRateToString(esc_from_rate), modulationToString(esc_mod),
                  codeRateToString(esc_rate), trigger);
        // Wire SNR embed: freshness-gated pool aggregate (stale sentinel when nothing
        // < 3*Tc).
        requestModeChange(esc_mod, esc_rate, wireSnrDb(),
                          v2::ModeChangeReason::CHANNEL_DEGRADED);
        return;
    }

    // A frame/window the current (over-climbed) rate genuinely cannot push through: the fade
    // troughs are killing it. It produces NO group ACK, so the ack-driven RateController never sees
    // it, and the clean-boundary gate defers any change because the stuck frame keeps the window
    // busy — so without this it grinds to max_retries and fails the whole transfer (Moderate@18:
    // adapt climbed R1/4->R3/4, a frame stuck 248 retx and died; locked R1/4 completed). Force a
    // ONE-rung drop to a more robust rate so the frame can punch through. requestModeChange
    // re-anchors both stations; setCodeRate re-sends the in-flight frames at the new rate KEEPING
    // their seqs (tx_next=tx_base) so there is no receiver seq-hole; the receiver authority then
    // commands the rung from what it measures.
    const CodeRate robust = moreRobustOfdmCodeRate(data_code_rate_);
    if (robust == data_code_rate_) return;
    const Modulation esc_from_mod = data_modulation_;
    const CodeRate esc_from_rate = data_code_rate_;
    ++consecutive_escape_drops_;
    LOG_MODEM(WARN, "Connection: ESCAPE-drop %s -> %s (%s) via MODE_CHANGE",
              codeRateToString(esc_from_rate), codeRateToString(robust), trigger);
    requestModeChange(esc_from_mod, robust, wireSnrDb(),
                      v2::ModeChangeReason::CHANNEL_DEGRADED);
}

void Connection::failClosedLatentStartupProbeUnknown(const char* origin) {
    if (!latent_startup_probe_waiting_) return;

    latent_startup_probe_waiting_ = false;
    latent_startup_probe_spent_ = true;
    latent_startup_probe_clean_groups_ = 0;
    latent_startup_probe_pending_base_groups_ = 0;
    latent_startup_probe_rollback_pending_ = true;
    latent_startup_probe_failed_ = true;

    const uint8_t cur = coherentRungIndexFor(data_modulation_, data_code_rate_);
    rx_authority_cmd_ =
        (cur != kRungIdxNone && cur < kRungIdxQpskR12)
            ? cur
            : kRungIdxQpskR12;
    LOG_MODEM(WARN,
              "Connection: LATENT startup probe fail-closed (%s) — command idx %u; "
              "hold through one trusted clean base group",
              origin ? origin : "unknown physical outcome", rx_authority_cmd_);
}

// ═══════════ RX-AUTHORITY receiver verdict ═══════════
// Called per delivered/failed burst group, BEFORE the group's ACK emits. Maps the
// receiver's FRESH channel observation (broadband SNR EMA + coherence-adjusted
// fading, fed via setBurstChannelObservation from the decoder's per-frame atomics)
// through selectCoherentOFDM — the SAME anchor tables used at connect — into an
// absolute canonical rung command. Multi-rung moves in both directions are the
// point: the map's input is already alpha-smoothed, so stability lives in the
// measurement, not in streak counters. Two decode-evidence overrides keep the
// verdict honest when the meter and the decoder disagree:
//   - CRATER (quality <= 0): never command AT or ABOVE the rung that just failed —
//     clamp to one canonical step below the current rung, whatever the SNR map
//     says (the map's fading class lags a fresh trough).
//   - CLEAN group: never command BELOW the current rung (the rung is proven
//     working THIS group; a stale-low SNR reading must not thrash it downward).
void Connection::updateRxAuthorityCommand(bool all_ok, float quality, bool full_crater,
                                          float delivered_fraction,
                                          uint8_t delivered_frames,
                                          uint8_t group_size,
                                          bool geometry_proven) {
    if (state_ != ConnectionState::CONNECTED || !ofdmRateLadderActive()) {
        rx_authority_cmd_ = kRungIdxNone;
        return;
    }
    if (burst_obs_snr_db_ < 0.0f) {
        // No fresh observation yet this connection — command nothing rather than
        // steer on handshake-stale state.
        rx_authority_cmd_ = kRungIdxNone;
        return;
    }
    const uint8_t cur = coherentRungIndexFor(data_modulation_, data_code_rate_);

    // QSO-scoped clean-delivery evidence, shared by burst-ceiling prediction and the latent
    // selector.
    if (all_ok) ++rx_auth_clean_streak_;
    else rx_auth_clean_streak_ = 0;

    // ── LATENT-STATE PATH (the rung selector)
    //
    // Consumes NO SNR ESTIMATE. It fits a latent operating point from OUTCOMES (frames
    // SACKed per group) against a link model measured directly as FER-vs-SNR
    // (docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md §1), so every group updates the
    // predicted success of ALL rungs at once and the evidence survives a rung change.
    //
    // THE POINT OF THE SHAPE: with P_r = f(x - theta_r) and x fitted from outcomes, adding a
    // constant to every theta_r is absorbed by x. COMMON-MODE CALIBRATION ERROR CANCELS
    // EXACTLY, so this path needs no SNR calibration shim
    // (connection_policy::kOfdmLegacyAnchorScaleOffsetDb is never consumed here):
    // snr_avg is never read, so no estimator offset can influence the decision.
    //
    // No dwell, no ratchet, no penalty array, no crater trigger: Minstrel's discipline, that
    // stability belongs in the estimator and not in the actuator.
    const auto now_tp = std::chrono::steady_clock::now();
    float group_s = 10.0f;
    if (goodput_last_verdict_valid_) {
        const auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               now_tp - goodput_last_verdict_).count();
        if (dt_ms > 1000 && dt_ms < 60000) group_s = static_cast<float>(dt_ms) / 1000.0f;
    }
    goodput_last_verdict_ = now_tp;
    goodput_last_verdict_valid_ = true;

    if (!latent_ctl_.havePrior()) {
        // Seed from the connect-time pick expressed as a LADDER POSITION, not as an SNR:
        // use the theta of the automatic pick BEFORE the conservative first-group
        // cap.  The cap is an acquisition-safety probe, not evidence that the link
        // lives at R1/2.  Forced modes replace this bootstrap at the handshake sites.
        // This keeps even the prior free of the calibration chain while avoiding an
        // artificial multi-group slow-start after a clean probe.
        const uint8_t seed_rung =
            latent_bootstrap_rung_ != kRungIdxNone
                ? latent_bootstrap_rung_
                : cur;
        // A 500 Hz session fits its posterior against the narrowband link model: the
        // wideband table's rung spacing and slope are measured where a fade takes part of
        // 59 carriers, and a 500 Hz channel fades flat.
        const bool narrow_link = negotiated_mode_ == WaveformMode::OFDM_NARROW;
        latent_ctl_.setLinkGeometry(narrow_link ? LatentLinkGeometry::Narrowband
                                                : LatentLinkGeometry::Wideband);
        evm_selector_.setFlatFadingLink(narrow_link);
        latent_ctl_.seedPrior(latent_ctl_.seedXFor(seed_rung), 3.0f);
        latent_bootstrap_rung_ = kRungIdxNone;
    }

    // Consume the descriptor's REAL group geometry. Production dynamically switches
    // between five- and eight-frame turns (and emits shorter file tails); reducing 6/8
    // to round(0.75*5)=4/5 changes both the posterior and the predicted cycle economics.
    // Anchored-no-descriptor backstops have no group_size and retain the conservative
    // five-frame fallback.
    const int M = group_size > 0 ? static_cast<int>(group_size) : 5;
    const int k = group_size > 0
                      ? std::clamp(static_cast<int>(delivered_frames), 0, M)
                      : ((delivered_fraction >= 0.0f)
                             ? static_cast<int>(std::lround(delivered_fraction * M))
                             : (all_ok ? M : 0));
    constexpr int kStartupMinTrustedGroupFrames = 4;
    const bool geometry_known = geometry_proven && group_size > 0;
    const bool trusted_group =
        geometry_known && group_size >= kStartupMinTrustedGroupFrames;
    const bool exact_clean_group = trusted_group && all_ok && k == M;
    const bool fail_unknown_probe = latent_startup_probe_waiting_ && !trusted_group;
    if (fail_unknown_probe) {
        // Do this BEFORE any posterior update or ACK emission.  A descriptorless
        // callback may carry a plausible stale k/M; it is neither success nor failure
        // evidence for the one-shot probe and must not leave the standing UP command.
        failClosedLatentStartupProbeUnknown("group geometry not wire-proven");
    }
    // Never fabricate a denominator from stale fallback geometry.  Proven short
    // physical tails remain valid general posterior evidence, but cannot qualify
    // the startup probe's two full-group gate.
    if (geometry_known) {
        latent_ctl_.observe(cur, k, M);
    }
    // ULTRA_RATE_EVM: this group's frames join the effective-SNR window (and calibrate
    // its margin against what they delivered). Consumed once per group.
    const bool evm_rate = evmRateSelectionEnabled();
    if (evm_rate && geometry_known) {
        evm_selector_.observeGroup(cur, burst_obs_frame_evm_db_, k, M, burst_obs_frame_eff_evm_db_);
    }
    burst_obs_frame_evm_db_.clear();
    burst_obs_frame_eff_evm_db_.clear();
    // This group's worst within-frame variation joins the steadiness record (any unmeasured frame
    // makes the group's entry -1: it proves nothing).
    if (geometry_known) {
        // Each frame's within-frame channel motion: sqrt of its normalized lag-1 autocovariance of
        // the pilot magnitudes (white impairments contribute nothing; NaN: unmeasured).
        float worst = burst_obs_frame_tcv_.empty() ? -1.0f : 0.0f;
        for (const float ac : burst_obs_frame_tcv_) {
            const float motion = std::isfinite(ac) ? ofdm::CarrierMotionAccumulator::motion(ac) : -1.0f;
            if (motion < 0.0f) { worst = -1.0f; break; }
            worst = std::max(worst, motion);
        }
        recent_group_max_tcv_[recent_group_tcv_count_ % recent_group_max_tcv_.size()] = worst;
        ++recent_group_tcv_count_;
        if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
            LOG_MODEM(INFO, "Connection: group within-frame variation %.3f (bound %.3f)", worst,
                      connection_policy::steadyMaxTemporalCv());
        }
    }
    burst_obs_frame_tcv_.clear();
    // Forget at the rate the ionosphere actually moves. THE ONE FREE PARAMETER; see the
    // header. Too small freezes the controller and looks perfect on OTASim (stationary
    // Watterson, no ITV) while failing on the rig.
    constexpr float kRelaxDb = 0.35f;
    if (geometry_known) {
        latent_ctl_.relax(kRelaxDb);
    }

    // Code-faithful bulk-transfer geometry. The old objective both compressed airtime
    // by 1/eta AND multiplied value by eta, rewarding dense rungs twice. It also ignored
    // modulation-aware CW normalisation (QPSK=8, 8PSK=12, 16QAM=16), which makes the
    // active rungs nearly equal-duration frames. Build useful file bytes and burst
    // airtime from the same production helpers used by TX, then add the rig-measured
    // median non-data turnaround.  IMPORTANT: M above belongs only to the OBSERVATION.
    // Every candidate gets its own CW/window/duty-ceiling-derived frame count; reusing
    // observed M here overvalues whichever rungs happen to fit fewer frames per turn.
    // The full 1.2 s anchor is already in burst airtime.
    LatentRateController::RungGeometryTable geometry{};
    std::array<int, kRungIdxCount> candidate_cw{};
    std::array<bool, kRungIdxCount> candidate_full_anchor{};
    for (uint8_t r = kRungIdxQpskR14; r < kRungIdxCount; ++r) {
        const CoherentPick candidate = coherentRungFromIndex(r);
        if (!coherentRungLocallyEnabled(candidate.mod, candidate.rate)) continue;
        // The receiver commands only a rung.  Its local fading estimate is not
        // transmitted and therefore cannot determine the sender's next CW shape;
        // the following descriptor will announce the sender's actual choice.  Price
        // the logical CW from the peer-independent baseline and resolve any explicitly
        // configured long-file representation through the same CW/Z contract as TX.
        // Every descriptor-committed rung move arms one extra full group-start
        // anchor.  It consumes both airtime and enough of the first cycle's PA
        // ceiling to reduce N on several profiles, so a non-incumbent must be
        // priced as the first burst the sender will actually emit.
        // Only a 500 Hz switch to a low rung anchors (rateSwitchCarriesAnchor); pricing
        // one elsewhere would be a phantom switching penalty (one frame of budget plus
        // 1.2 s per cycle, ~25 % at 8PSK R2/3).
        const bool force_full_group_start = r != cur && rateSwitchCarriesAnchor(r);
        const auto physical = latentRateCandidateGeometryFor(
            candidate.mod, candidate.rate, force_full_group_start);
        candidate_cw[r] = physical.cw_count;
        candidate_full_anchor[r] = physical.force_full_group_start;
        geometry[r] = physical.value;
    }
    const uint8_t latent_ceiling = latentConfiguredRungCeiling();
    const auto best = latent_ctl_.best(geometry, latent_ceiling);
    // EFFECTIVE-SNR DECISION (ULTRA_RATE_EVM): when the window holds enough measured
    // frames, the rung comes from every rung's counterfactual success on them, priced on
    // the same geometry. The latent posterior keeps learning and remains the fallback.
    bool evm_decided = false;
    LatentRateController::Pick evm_pick;
    if (evm_rate && evm_selector_.ready()) {
        // What is left of this transfer, when the receiver knows it: the selector then
        // minimises the time to deliver it (tail rounds included) instead of the long-run
        // rate, which over-values a lossy rung on a transfer of a few groups.
        float remaining = 0.0f;
        if (file_transfer_.getState() == FileTransferState::RECEIVING) {
            const auto progress = file_transfer_.getProgress();
            if (progress.total_bytes > progress.received_bytes) {
                remaining = static_cast<float>(progress.total_bytes - progress.received_bytes);
            }
        }
        if (evmRateSelectionMode() == EvmRateMode::Full) {
            evm_pick = evm_selector_.best(geometry, latent_ceiling, remaining);
            evm_decided = evm_pick.rung != kRungIdxNone;
        } else {
            // CLIMB: lift the latent pick only to a rung the recent frames say decodes as
            // reliably as the controller ever credits any rung.
            const uint8_t latent_rung = best.rung != kRungIdxNone ? best.rung : cur;
            // One group is one fade realization: until the window holds two, climb at most
            // to the next enabled rung (EvmRateSelector::kMinGroupsForMultiRungClimb).
            uint8_t climb_ceiling = latent_ceiling;
            if (!evm_selector_.multiRungClimbReady()) {
                const uint8_t next_up = snapRungIndexUpToEnabled(std::max(cur, latent_rung));
                if (next_up != kRungIdxNone &&
                    (climb_ceiling == kRungIdxNone || next_up < climb_ceiling)) {
                    climb_ceiling = next_up;
                }
            }
            const uint8_t up = evm_selector_.bestReliable(
                geometry, climb_ceiling, LatentRateController::kCapProb);
            if (up != kRungIdxNone && up > latent_rung) {
                evm_pick.rung = up;
                evm_pick.goodput = geometry[up].useful_bytes_per_frame *
                                   static_cast<float>(geometry[up].frames_per_cycle) *
                                   LatentRateController::kCapProb / geometry[up].cycle_s;
                evm_decided = true;
            } else if (latent_rung != kRungIdxNone && cur < kRungIdxCount &&
                       latent_rung > cur && geometry[latent_rung].valid() &&
                       geometry[cur].valid() &&
                       evmPredictedGoodput(geometry, latent_rung) <
                           evmPredictedGoodput(geometry, cur)) {
                // CLIMB MUST PAY (BUG-LATENT-RATE-CLIMB-NO-BACKOFF). The latent
                // posterior prices rungs with ONE slope (0.41 /dB, fitted on fading) and the
                // ITU Good thetas, so on a steady channel - where a code's waterfall is ~1 dB
                // wide and adjacent QPSK rates sit 1.4 dB apart, not 2.4 - clean R1/4 groups
                // ("x is well above 4.9") and failing R1/2 groups ("x is below 7.3") settle
                // where it predicts R1/2 at ~50 % and, at twice the bytes, commands it:
                // R1/4 <-> R1/2 flaps with every R1/2 group 0/4, each switch aborting the
                // frames in flight. The window's own frames
                // measure the margin the outcome model cannot (channel-independent effective
                // SNR): an upward move it predicts to DELIVER LESS than the incumbent is
                // held. The mirror of the climb above, which lifts only at no reliability
                // cost; demotions stay with the posterior and the dead-rung veto below.
                evm_pick.rung = cur;
                evm_pick.goodput = evmPredictedGoodput(geometry, cur);
                evm_decided = true;
            } else if (latent_rung != kRungIdxNone && evm_selector_.demotionReady() &&
                       evm_selector_.successProb(latent_rung) <
                           LatentRateController::kDeadProb) {
                // DEAD-RUNG VETO, the climb's mirror. The posterior learns only from
                // outcomes and, seeded high, can hold a rung whose measured frames
                // predict a few % success for whole groups. The window's own
                // frames say it is DEAD by the criterion the controller itself uses
                // (p < kDeadProb: "dead, not merely bad"), so command the best rung below
                // it they do not rule out, or the most robust one when they rule out all.
                const uint8_t below = latent_rung > kRungIdxQpskR14
                                          ? static_cast<uint8_t>(latent_rung - 1)
                                          : kRungIdxQpskR14;
                const uint8_t down = evm_selector_.bestReliable(
                    geometry, below, LatentRateController::kDeadProb);
                evm_pick.rung = down != kRungIdxNone ? down : kRungIdxQpskR14;
                evm_pick.goodput = geometry[evm_pick.rung].valid()
                    ? geometry[evm_pick.rung].useful_bytes_per_frame *
                          static_cast<float>(geometry[evm_pick.rung].frames_per_cycle) *
                          std::min(evm_selector_.successProb(evm_pick.rung),
                                   LatentRateController::kCapProb) /
                          geometry[evm_pick.rung].cycle_s
                    : 0.0f;
                evm_decided = evm_pick.rung < latent_rung;
                if (!evm_decided) evm_pick = {};
            } else if (latent_rung != kRungIdxNone && latent_rung > kRungIdxQpskR14 &&
                       latent_rung < kRungIdxCount && geometry[latent_rung].valid() &&
                       evm_selector_.demotionReady()) {
                // HOLD MUST PAY (BUG-LATENT-CRATER-ONE-RUNG), the climb-must-pay
                // rule's mirror. A 0/M crater moves the posterior about one rung (its
                // likelihood is flat far below theta), so after a sudden drop it would hold
                // a rung the window's frames measure as bad but not dead, until the sender's
                // escape much later.
                // The same metric that holds an upward move delivering less moves down when a
                // lower rung is predicted to deliver more (long-run rate, dead rungs excluded),
                // so the two rules cannot flap against each other.
                const uint8_t lower = evm_selector_.demoteIfLowerPays(geometry, latent_rung);
                if (lower != kRungIdxNone) {
                    evm_pick.rung = lower;
                    evm_pick.goodput = evmPredictedGoodput(geometry, lower);
                    evm_decided = true;
                }
            }
        }
    }
    uint8_t lat_cmd = evm_decided ? evm_pick.rung
                                  : ((best.rung != kRungIdxNone) ? best.rung : cur);
    if (lat_cmd != cur) {
        const uint8_t snapped = snapRungIndexDownToEnabled(lat_cmd);
        lat_cmd = (snapped != kRungIdxNone) ? snapped : cur;
    }
    // 500 Hz: a climb rests on the window's measured frames, never on the posterior alone
    // (BUG-NARROW-LATENT-CLIMB-ON-PRIOR). The narrowband posterior is seeded where the connect pick
    // succeeds with p = 0.9 - x 5.6 for a QPSK R1/4 pick, whatever the channel (the bottom rung has no
    // lower bound) - and a flat-fading 500 Hz link's slope (0.29 /dB) lets a clean group move it
    // little, so after ONE clean R1/4 group its argmax commanded QPSK R2/3 at AWGN 0 and -3 dB, where
    // the group's own frames rated R2/3 at 58 % and 8 %; the switch's full-anchor group was lost, no
    // frame decoded again, nothing stepped down and the link died (GUI, 500 Hz IF filter, 2 KB). Until
    // the EVM window decides, an upward command goes no higher than the rung those frames already
    // rate as reliable as the controller credits any rung (the EVM climb's own rule, one rung at a
    // time until two groups); with no frames, the incumbent holds. Wideband keeps its startup path.
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW && !evm_decided && cur != kRungIdxNone &&
        cur < kRungIdxCount && lat_cmd > cur) {
        uint8_t ceiling = lat_cmd;
        if (!evm_selector_.multiRungClimbReady()) {
            const uint8_t next_up = snapRungIndexUpToEnabled(cur);  // first enabled rung above
            if (next_up != kRungIdxNone && next_up < ceiling) ceiling = next_up;
        }
        uint8_t allowed = cur;
        if (evm_selector_.frames() > 0) {
            const uint8_t up =
                evm_selector_.bestReliable(geometry, ceiling, LatentRateController::kCapProb);
            if (up != kRungIdxNone && up > cur) allowed = up;
        }
        if (allowed < lat_cmd) {
            LOG_MODEM(INFO,
                      "Connection: 500 Hz climb idx %u -> %u held at %u: the window's %zu frames "
                      "rate it %.2f (reliable >= %.2f)",
                      static_cast<unsigned>(cur), static_cast<unsigned>(lat_cmd),
                      static_cast<unsigned>(allowed), evm_selector_.frames(),
                      evm_selector_.frames() > 0 ? evm_selector_.successProb(lat_cmd) : -1.0f,
                      LatentRateController::kCapProb);
            lat_cmd = allowed;
        }
    }
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW && !latent_startup_probe_waiting_ &&
        !latent_startup_probe_rollback_pending_) {
        // The one-shot startup probe exists because a clean R1/2 cannot reveal its margin to an
        // outcome-only estimator; a 500 Hz climb reads that margin from the frames (above).
        latent_startup_probe_spent_ = true;
    }
    if (latent_startup_probe_failed_ && lat_cmd > kRungIdxQpskR12) {
        // A failed/unknown one-shot establishes a QSO-scoped safety ceiling.  The
        // posterior may recover after clean base groups, but it may not silently
        // recreate the exploration that was promised to happen only once.
        lat_cmd = kRungIdxQpskR12;
    }

    if (evm_decided && !latent_startup_probe_waiting_ &&
        !latent_startup_probe_rollback_pending_) {
        // The one-shot probe exists only because a clean R1/2 cannot reveal its margin to
        // an outcome-only estimator. The effective-SNR window sees that margin directly.
        latent_startup_probe_spent_ = true;
    }

    // BOUNDED STARTUP EXPLORATION.  R1/2 successes saturate the likelihood, so the
    // estimator cannot learn whether R2/3 works by observing R1/2 forever (fixed04:
    // clean physical N=5 groups until the natural climb at observation 16).  Spend at
    // most ONE higher-rung group per unforced QSO, and only after two consecutive
    // descriptor/tail-proven clean groups.  This is deliberately separate from the
    // periodic tie-probe experiment, which remains default-off after doubling rig-run
    // variance.  Unknown geometry is not positive evidence and a lossy probe rolls
    // back in the ACK for that very group.
    constexpr int kStartupCleanGroupsRequired = 2;
    constexpr int kStartupArmObservationLimit = 4;
    constexpr int kStartupMaxPendingBaseGroups = 2;
    const uint8_t startup_base = kRungIdxQpskR12;
    const uint8_t startup_target = kRungIdxQpskR23;
    const bool target_enabled =
        snapRungIndexDownToEnabled(startup_target) == startup_target &&
        (latent_ceiling == kRungIdxNone || startup_target <= latent_ceiling);
    const float target_p_at_decision =
        latent_ctl_.successProbFor(best.x_used, startup_target);
    const char* startup_note = "";

    const bool automatic_rate_allowed =
        latent_startup_probe_allowed_ && rateAdaptationActive() &&
        latentStartupProbeAllowedByOperator();
    if (!automatic_rate_allowed) {
        // Config-forced CONNECT profiles and live force/lock knobs freeze the WHOLE
        // latent actuator.  Merely suppressing the special probe still let the normal
        // argmax escape an operator's fixed-rung measurement on a later verdict.
        lat_cmd = cur;
        latent_startup_probe_spent_ = true;
        latent_startup_probe_waiting_ = false;
        latent_startup_probe_clean_groups_ = 0;
        latent_startup_probe_pending_base_groups_ = 0;
        latent_startup_probe_rollback_pending_ = false;
        latent_startup_probe_failed_ = false;
        startup_note = " operator-rate-pin";
    } else if (latent_startup_probe_rollback_pending_) {
        // Re-carry the rollback until the sender's descriptor proves it adopted a
        // base-or-lower rung, then keep that rung for one trusted clean group.  This
        // prevents the posterior update from the failed probe undoing the rollback on
        // the very next ACK.
        const uint8_t rollback =
            (cur != kRungIdxNone && cur < startup_base) ? cur : startup_base;
        lat_cmd = rollback;
        if (cur <= startup_base && exact_clean_group) {
            latent_startup_probe_rollback_pending_ = false;
            startup_note = " startup-probe-rollback-settled";
        } else {
            startup_note = " startup-probe-rollback-pending";
        }
    } else if (!geometry_known) {
        // No fresh selector evidence: no new decision.  Keep the command this end
        // issued last - the sender may already be on it behind a descriptor this end
        // lost - and fall back to the physical rung only when there is none.  Holding
        // the physical rung instead reverses this end's own step-down whenever the
        // switch's descriptor is lost: a lower rung commanded and obeyed, its descriptor
        // lost, and the next unproven verdict commands the rung that had just failed.
        // The rollback branch above deliberately has priority so an unknown result
        // cannot erase a safety landing that is already in progress.
        lat_cmd = (rx_authority_cmd_ != kRungIdxNone &&
                   snapRungIndexDownToEnabled(rx_authority_cmd_) == rx_authority_cmd_)
                      ? rx_authority_cmd_
                      : cur;
        latent_startup_probe_clean_groups_ = 0;
        startup_note = " geometry-unproven-hold";
    } else if (latent_startup_probe_waiting_) {
        if (cur == startup_target) {
            // This is the one physical probe group.  A clean result is direct
            // evidence that R2/3 works, so retain it for the next group while the
            // posterior catches up.  Anything else reverts immediately to R1/2.
            if (exact_clean_group) {
                latent_startup_probe_waiting_ = false;
                latent_startup_probe_spent_ = true;
                latent_startup_probe_pending_base_groups_ = 0;
                lat_cmd = startup_target;
                startup_note = " startup-probe-pass";
            } else {
                failClosedLatentStartupProbeUnknown(
                    trusted_group ? "probe group imperfect" : "probe result unknown");
                lat_cmd = startup_base;
                startup_note = " startup-probe-rollback";
            }
        } else if (cur == startup_base && exact_clean_group) {
            // The absolute command may need ACK diversity before the sender adopts it.
            // Clean intervening base-rung groups are not extra probes: keep requesting
            // the same target until its descriptor arrives.
            ++latent_startup_probe_pending_base_groups_;
            if (latent_startup_probe_pending_base_groups_ <=
                    kStartupMaxPendingBaseGroups) {
                lat_cmd = startup_target;
                startup_note = " startup-probe-pending";
            } else {
                failClosedLatentStartupProbeUnknown("target descriptor not adopted");
                lat_cmd = startup_base;
                startup_note = " startup-probe-expired";
            }
        } else {
            // Adoption did not occur and the intervening evidence is imperfect or has
            // no trusted geometry.  Cancel without ever risking the higher rung.
            failClosedLatentStartupProbeUnknown(
                trusted_group ? "unexpected rung before adoption"
                              : "pre-adoption result unknown");
            lat_cmd = (cur != kRungIdxNone && cur < startup_base)
                ? cur
                : startup_base;
            startup_note = " startup-probe-rollback";
        }
    } else if (!latent_startup_probe_spent_) {
        if (cur != startup_base ||
            latent_ctl_.observations() > kStartupArmObservationLimit) {
            // This is a startup-only escape from R1/2 identifiability, not a general
            // periodic probe.  Once the normal selector moves, or four verdicts pass,
            // it is permanently out of the decision path for this QSO.
            latent_startup_probe_spent_ = true;
            latent_startup_probe_clean_groups_ = 0;
        } else {
            latent_startup_probe_clean_groups_ = exact_clean_group
                ? latent_startup_probe_clean_groups_ + 1
                : 0;
            if (latent_startup_probe_clean_groups_ >=
                    kStartupCleanGroupsRequired) {
                // Never override a natural upward argmax, and never probe a target the
                // model itself declares dead.  The clean-pair is the exploration
                // evidence; these gates prevent blind forcing.
                if (lat_cmd != startup_base) {
                    latent_startup_probe_spent_ = true;
                } else if (target_enabled &&
                           target_p_at_decision >=
                               LatentRateController::kDeadProb) {
                    latent_startup_probe_waiting_ = true;
                    latent_startup_probe_pending_base_groups_ = 0;
                    lat_cmd = startup_target;
                    startup_note = " startup-probe-start";
                } else {
                    latent_startup_probe_spent_ = true;
                }
            }
        }
    }
    // Narrowband (ULTRA_NARROW_RATE_ADAPT): the latent and EVM thresholds were measured on the wideband
    // geometry; on 2048/21 every rung above kNarrowCoherentLadder's top (8PSK R2/3) failed its
    // measure_ack_fer run, and an AWGN 20 dB session commanded 64QAM R3/4 and lost its groups.
    static_assert(kRungIdxQam8R23 == 5, "narrowRungCap's default names 8PSK R2/3 by index");
    // Climb-only on a flat-fading link: down only off a dead rung (connection_policy::
    // flatFadingRungCommand). Applied BEFORE the cap, so a closing ceiling still brings a dense rung
    // down when the channel stops holding still.
    if (evm_selector_.flatFadingLink() && cur < kRungIdxCount) {
        const bool incumbent_dead = evm_selector_.ready() && evm_selector_.demotionReady() &&
                                    evm_selector_.successProb(cur) <
                                        LatentRateController::kDeadProb;
        const uint8_t held = connection_policy::flatFadingRungCommand(cur, lat_cmd, incumbent_dead);
        if (held != lat_cmd) {
            LOG_MODEM(INFO,
                      "Connection: flat-fading link holds idx %u (command %u, incumbent P %.2f "
                      "not dead)",
                      static_cast<unsigned>(cur), static_cast<unsigned>(lat_cmd),
                      evm_selector_.ready() ? evm_selector_.successProb(cur) : -1.0f);
            lat_cmd = held;
        }
    }
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW && lat_cmd != kRungIdxNone) {
        // The ceiling opens above 8PSK R2/3 only on a channel that holds still: the incumbent
        // constellation's frames steady over three groups and the last two groups clean.
        bool within_frame_steady = recent_group_tcv_count_ >= recent_group_max_tcv_.size();
        for (const float v : recent_group_max_tcv_) {
            within_frame_steady = within_frame_steady && connection_policy::withinFrameSteady(v);
        }
        const bool steady =
            rx_auth_clean_streak_ >= 2 && within_frame_steady &&
            evm_selector_.steadyChannel(
                connection_policy::steadyEvmSpreadBoundDb(data_modulation_, data_frame_cw_count_),
                /*min_groups=*/3);
        rx_steady_channel_ = steady;
        const uint8_t cap = connection_policy::narrowRungCap(steady);
        if ((lat_cmd & 0x0F) > cap) {
            if (cap > kRungIdxQam8R23 || cur > cap) {
                LOG_MODEM(INFO, "Connection: 500 Hz ceiling idx %u (%s) caps command %u",
                          static_cast<unsigned>(cap), steady ? "steady channel" : "fading",
                          static_cast<unsigned>(lat_cmd));
            }
            lat_cmd = cap;
        }
        if (steady && (lat_cmd & 0x0F) > kRungIdxQam8R23) {
            LOG_MODEM(INFO, "Connection: 500 Hz channel holds still - ceiling open (command %u)",
                      static_cast<unsigned>(lat_cmd));
        }
    }
    rx_authority_cmd_ = lat_cmd;
    std::string evm_note;
    if (evm_rate) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      " EVM-RATE%s n=%zu m=%+.1f P[Q12 %.2f Q23 %.2f Q34 %.2f 8P23 %.2f "
                      "16Q23 %.2f]",
                      evm_decided ? "" : (evm_selector_.ready() ? "(latent)" : "(not ready)"),
                      evm_selector_.frames(),
                      evm_selector_.marginDb(),
                      evm_selector_.successProb(kRungIdxQpskR12),
                      evm_selector_.successProb(kRungIdxQpskR23),
                      evm_selector_.successProb(kRungIdxQpskR34),
                      evm_selector_.successProb(kRungIdxQam8R23),
                      evm_selector_.successProb(kRungIdxQam16R23));
        evm_note = buf;
    }
    LOG_MODEM(INFO,
              "Connection: LATENT-RATE idx %u -> %u  x_p25=%.1f mean=%.1f sd=%.1f "
              "obs=%d  k=%d/%d  group=%.1fs  candidate_CW=%d "
              "candidate_N=%d candidate_FULL=%d  "
              "predicted=%.0fB/s%s%s  "
              "(NO SNR CONSUMED)",
              cur, lat_cmd, best.x_used, latent_ctl_.posteriorMean(),
              latent_ctl_.spreadDb(), latent_ctl_.observations(), k, M, group_s,
              candidate_cw[lat_cmd],
              geometry[lat_cmd].frames_per_cycle,
              candidate_full_anchor[lat_cmd] ? 1 : 0,
              evm_decided ? evm_pick.goodput : best.goodput,
              startup_note, evm_note.c_str());
}

// SENDER side of RX-AUTHORITY: obey a non-zero absolute rung command from the
// receiver's ACK. Dedup by target (repeat ACK copies re-carry the same command);
// clamp to the locally-enabled ladder (env knobs may differ across ends); commit
// via the descriptor (mid-window era-safe) with the legacy MODE_CHANGE fallback.
bool Connection::acceptAuthorityCommandRevision(uint8_t cmd_word, uint8_t group_seq,
                                                uint16_t frame_mask,
                                                uint8_t move_epoch) {
    const uint8_t cmd_idx = static_cast<uint8_t>(
        cmd_word & kRungAuthorityIndexMask);
    const bool same_episode =
        tx_authority_ack_identity_valid_ &&
        tx_authority_ack_group_seq_ == group_seq &&
        tx_authority_ack_move_epoch_ == move_epoch;
    if (same_episode) {
        // An ACK re-emission may revise a startup probe UP into a timeout rollback
        // DOWN while its cumulative SACK bitmap grows.  The bitmap is a revision of
        // the same sequence/epoch episode, not a new authority decision: a delayed
        // older mask must never reverse the safety revision after applyDataMode resets
        // the target dedup latch.
        tx_authority_ack_frame_mask_ = static_cast<uint16_t>(
            tx_authority_ack_frame_mask_ | frame_mask);
        if (cmd_idx != kRungIdxNone &&
            tx_authority_ack_lowest_cmd_ != kRungIdxNone &&
            cmd_idx > tx_authority_ack_lowest_cmd_) {
            LOG_MODEM(WARN,
                      "Connection: stale upward authority revision dropped for "
                      "the same seq/epoch ACK episode (idx=%u floor=%u)",
                      cmd_idx, tx_authority_ack_lowest_cmd_);
            return false;
        }
        if (cmd_idx != kRungIdxNone &&
            (tx_authority_ack_lowest_cmd_ == kRungIdxNone ||
             cmd_idx < tx_authority_ack_lowest_cmd_)) {
            tx_authority_ack_lowest_cmd_ = cmd_idx;
        }
        return true;
    }

    tx_authority_ack_identity_valid_ = true;
    tx_authority_ack_group_seq_ = group_seq;
    tx_authority_ack_frame_mask_ = frame_mask;
    tx_authority_ack_move_epoch_ = move_epoch;
    tx_authority_ack_lowest_cmd_ = cmd_idx;
    return true;
}

bool Connection::startupProbeHasSufficientPayload() const {
    constexpr size_t kMinTrustedProbeFrames = 4;
    if (file_transfer_.getState() != FileTransferState::SENDING) return false;
    const auto progress = file_transfer_.getProgress();
    if (progress.total_bytes <= progress.transferred_bytes) return false;

    const int cw = (config_.forced_cw_count != 0)
        ? v2::sanitizeFixedFrameCodewords(config_.forced_cw_count)
        : connection_policy::recommendCWCountForChannel(
              Modulation::QPSK, CodeRate::R2_3, negotiated_mode_,
              connection_policy::coherenceAdjustedFadingIndex(
                  fading_index_, coherence_score_, coherence_valid_),
              // decisionSnrDb(), NOT wireSnrDb(): the wire value may be the stale
              // sentinel ("no measurement"), which a CW recommendation would read as a
              // catastrophic channel. See connection_policy::decisionSnrFromWire.
              decisionSnrDb());
    const int physical_cw = cw;
    const size_t frame_payload =
        v2::ofdmSessionPayloadCapacity(CodeRate::R2_3, physical_cw);
    if (frame_payload <= FileTransferController::FILE_DATA_OVERHEAD) return false;

    // Four bytes-worth of prospective frames is not enough: all four must fit in
    // ONE physical target-rung key-down, because the receiver deliberately refuses
    // to qualify a startup probe with M<4.  Forced long CWs and unusual airtime
    // ceilings can otherwise pass the byte test below but produce only N=2/3, wasting
    // the QSO-scoped experiment on an outcome we are required to distrust.  Mirror the
    // exact post-switch window/ceiling/re-anchor geometry used by configureArqForCurrentDataMode()
    // and burstAirtimeBudgetFrames().
    size_t target_window = connection_policy::ofdmWindowSizeForChannel(
        Modulation::QPSK, CodeRate::R2_3, fading_index_, rateSelectionSnrDb());
    target_window = std::min<size_t>(
        target_window, connection_policy::kToneBurstAckWindowCapFrames);
    const uint32_t target_ceiling_ms = connection_policy::burstAirtimeCeilingMs(
        Modulation::QPSK, CodeRate::R2_3, burst_clean_group_streak_);
    const size_t target_group_frames =
        connection_policy::wideOFDMBurstFrameBudget(
            Modulation::QPSK, CodeRate::R2_3, physical_cw, target_window,
            target_ceiling_ms);
    if (target_group_frames < kMinTrustedProbeFrames) return false;

    const size_t chunk = frame_payload - FileTransferController::FILE_DATA_OVERHEAD;
    const size_t remaining = progress.total_bytes - progress.transferred_bytes;
    const size_t prospective_frames = (remaining + chunk - 1) / chunk;
    return prospective_frames >= kMinTrustedProbeFrames;
}

bool Connection::authorityClimbHasSufficientPayload(
    Modulation target_mod, CodeRate target_rate,
    int post_ack_clean_streak) const {
    // This is an economic guard for an ACTIVE file only.  Between payloads there is
    // no short tail to strand, and reliability DOWN commands never call this helper.
    if (file_transfer_.getState() != FileTransferState::SENDING) return true;

    // maybeObeyAuthorityCommand calls this only at a clean send boundary, where
    // remainingTxBytes() is exact: all submitted chunks have been ACKed and the value
    // therefore represents the complete unsent tail.  Calling it while the window is
    // busy would under-count already-submitted bytes, so keep the busy guard at the
    // caller immediately ahead of this one.
    const size_t remaining = file_transfer_.remainingTxBytes();
    const int cw = (config_.forced_cw_count != 0)
        ? v2::sanitizeFixedFrameCodewords(config_.forced_cw_count)
        : connection_policy::recommendCWCountForChannel(
              target_mod, target_rate, negotiated_mode_,
              connection_policy::coherenceAdjustedFadingIndex(
                  fading_index_, coherence_score_, coherence_valid_),
              // decisionSnrDb(), NOT wireSnrDb(): the wire value may be the stale
              // sentinel ("no measurement"), which a CW recommendation would read as a
              // catastrophic channel. See connection_policy::decisionSnrFromWire.
              decisionSnrDb());
    const int physical_cw = cw;
    const size_t frame_payload =
        v2::ofdmSessionPayloadCapacity(target_rate, physical_cw);
    if (frame_payload <= FileTransferController::FILE_DATA_OVERHEAD) return false;

    size_t target_window = connection_policy::ofdmWindowSizeForChannel(
        target_mod, target_rate, fading_index_, rateSelectionSnrDb());
    target_window = std::min<size_t>(
        target_window, connection_policy::kToneBurstAckWindowCapFrames);
    const uint32_t target_ceiling_ms = connection_policy::burstAirtimeCeilingMs(
        target_mod, target_rate, post_ack_clean_streak);
    // A 500 Hz burst is narrowOFDMBurstFrames(cw) frames whatever the window (two from the default
    // frame size up). Pricing it with the wideband budget asked for a 10-frame group and refused every
    // 500 Hz climb once fewer than 10 frames remained - the second half of an 8 KB file (GUI AWGN 20:
    // "tail hold 8PSK R2/3 -> 16QAM R3/4 (5 prospective target frame(s) < post-ACK target group 10)").
    const size_t target_group_frames =
        negotiated_mode_ == WaveformMode::OFDM_NARROW
        ? connection_policy::narrowOFDMBurstFrames(physical_cw)
        : connection_policy::wideOFDMBurstFrameBudget(
            target_mod, target_rate, physical_cw, target_window, target_ceiling_ms,
            // A descriptor-committed climb's first target group is deliberately
            // full-anchored. Price the group that can actually be emitted, not its
            // later warm steady-state shape.
            connection_policy::kWideOFDMFullAnchorExtraMs);
    const size_t chunk = frame_payload - FileTransferController::FILE_DATA_OVERHEAD;
    const size_t prospective_frames =
        (remaining == 0) ? 0 : (remaining + chunk - 1) / chunk;

    // The latent argmax prices a steady-state candidate using a full target group.
    // Executing that result as a shorter tail is a different counterfactual.  The
    // final_default_07 trace priced N=8, switched for N=3, decoded 1/3, then paid a
    // synchronized demote and two-chunk rewind.  Refuse only the optimistic move;
    // current-rung refill continues and the logical FINAL ACK neutralizes the command.
    if (target_group_frames == 0 || prospective_frames < target_group_frames) {
        LOG_MODEM(INFO,
                  "Connection: RX-AUTHORITY tail hold %s %s -> %s %s "
                  "(%zu prospective target frame(s) < post-ACK target group %zu; "
                  "%zu byte(s) remain)",
                  modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_),
                  modulationToString(target_mod), codeRateToString(target_rate),
                  prospective_frames, target_group_frames, remaining);
        return false;
    }
    return true;
}

void Connection::maybeObeyAuthorityCommand(uint8_t cmd_idx,
                                           bool accepted_clean_round) {
    // A rung the receiver commanded: a message re-gridded across it keeps its regrid allowance
    // (BUG-MESSAGE-ABANDONED-ON-FOLLOW-FLAP).
    struct ReceiverCommandScope {
        bool& flag;
        bool saved;
        explicit ReceiverCommandScope(bool& f) : flag(f), saved(f) { flag = true; }
        ~ReceiverCommandScope() { flag = saved; }
    } receiver_command_scope(receiver_commanded_geometry_change_);
    const bool startup_probe_command =
        (cmd_idx & kRungAuthorityStartupProbeFlag) != 0;
    cmd_idx &= kRungAuthorityIndexMask;
    if (cmd_idx == kRungIdxNone || cmd_idx >= kRungIdxCount) return;
    if (startup_probe_command && cmd_idx != kRungIdxQpskR23) {
        LOG_MODEM(WARN,
                  "Connection: ignoring malformed startup-probe authority idx=%u",
                  cmd_idx);
        return;
    }
    if (startup_probe_command && !on_transmit_burst_) {
        // The one-physical-group guarantee depends on staged timeout batches.  A
        // transport without burst staging cannot safely run this experiment.
        LOG_MODEM(WARN,
                  "Connection: ignoring startup probe without staged burst egress");
        return;
    }
    if (startup_probe_command && !startupProbeHasSufficientPayload()) {
        LOG_MODEM(INFO,
                  "Connection: ignoring startup probe — remaining payload/physical "
                  "geometry cannot form one trusted four-frame target group");
        return;
    }
    if (state_ != ConnectionState::CONNECTED || !ofdmRateLadderActive()) return;
    // The operator pin is the final authority. Receiver authority replaces the
    // adaptive controller, but it must not bypass ULTRA_LOCK_RATE.
    if (!rateAdaptationActive()) return;
    if (mode_change_pending_) return;  // a move is already in flight — obey later copies
    // The endpoints may have asymmetric environments.  Re-apply the sender-local
    // absolute ceiling before resolving the peer's command; receiver authority is not
    // permission to violate an operator cap on this transmitter.
    const uint8_t ceiling = latentConfiguredRungCeiling();
    if (ceiling != kRungIdxNone && cmd_idx > ceiling) {
        LOG_MODEM(INFO,
                  "Connection: RX-AUTHORITY command idx=%u capped locally to idx=%u",
                  cmd_idx, ceiling);
        cmd_idx = ceiling;
    }
    CoherentPick pick = coherentRungFromIndex(cmd_idx);
    Modulation mod = pick.mod;
    CodeRate rate = pick.rate;
    if (!coherentRungLocallyEnabled(mod, rate)) {
        // Command names a rung the local ladder disabled (knob/build mismatch, or
        // a peer whose stride math predates the enabled-ladder snap). HOLDING here
        // deadlocks: a DOWN command into a disabled hole is refused while the
        // current rung keeps cratering. Obey the nearest enabled rung at
        // or below the command instead — a DOWN command must produce a DOWN move.
        const uint8_t snapped = snapRungIndexDownToEnabled(cmd_idx);
        if (snapped == kRungIdxNone) {
            LOG_MODEM(WARN,
                      "Connection: RX-AUTHORITY command idx=%u (%s %s) has no "
                      "enabled rung at or below it — holding current rung",
                      cmd_idx, modulationToString(mod), codeRateToString(rate));
            return;
        }
        pick = coherentRungFromIndex(snapped);
        LOG_MODEM(WARN,
                  "Connection: RX-AUTHORITY command idx=%u (%s %s) not locally "
                  "enabled — snapping to idx=%u (%s %s)",
                  cmd_idx, modulationToString(mod), codeRateToString(rate),
                  snapped, modulationToString(pick.mod), codeRateToString(pick.rate));
        cmd_idx = snapped;
        mod = pick.mod;
        rate = pick.rate;
    }
    if (mod == data_modulation_ && rate == data_code_rate_) {
        if (tx_latent_startup_probe_active_ && !startup_probe_command &&
            cmd_idx == kRungIdxQpskR23) {
            // The receiver decoded the one physical target group and retained the
            // target without the probe bit: direct success confirmation.
            tx_latent_startup_probe_active_ = false;
            tx_latent_startup_probe_airborne_ = false;
            tx_latent_startup_probe_timeout_rollback_pending_ = false;
            tx_latent_startup_probe_base_rung_ = kRungIdxNone;
            LOG_MODEM(INFO,
                      "Connection: LATENT startup probe confirmed by target-group ACK");
        }
        tx_authority_last_obeyed_ = cmd_idx;  // already there — arm dedup anyway
        return;
    }
    if (cmd_idx == tx_authority_last_obeyed_) {
        // Same target as last obeyed but we're not there yet (descriptor commit
        // still propagating / legacy exchange in flight) — don't re-fire on every
        // repeated ACK copy carrying the same command.
        return;
    }
    const uint8_t current_before_move = coherentRungIndexFor(
        data_modulation_, data_code_rate_);
    const bool valid_startup_probe =
        startup_probe_command && current_before_move == kRungIdxQpskR12 &&
        cmd_idx == kRungIdxQpskR23;
    if (startup_probe_command && !valid_startup_probe) {
        LOG_MODEM(WARN,
                  "Connection: ignoring startup-probe command outside R1/2->R2/3 "
                  "transition (cur=%u target=%u)",
                  current_before_move, cmd_idx);
        return;
    }
    if (tx_latent_startup_probe_active_ && !startup_probe_command) {
        // A non-probe command is the receiver's success/rollback verdict. Let the
        // ordinary authority move below obey it, but disarm RTO interception.
        tx_latent_startup_probe_active_ = false;
        tx_latent_startup_probe_airborne_ = false;
        tx_latent_startup_probe_timeout_rollback_pending_ = false;
        tx_latent_startup_probe_base_rung_ = kRungIdxNone;
    }
    const bool faster = isFasterMode(mod, rate, data_modulation_, data_code_rate_);
    const bool busy = hasGeometryBoundDataOperation();
    if (faster) {
        // UP-commands defer to a CLEAN send boundary: a mid-window switch
        // discards the receiver's buffered frames and rewinds the file cursor by
        // the whole in-flight window — pure gain-chasing must never pay that
        // redundant-airtime tax. The receiver re-stamps the command on every ACK,
        // so the deferred climb re-asserts free at the next full-ack tick.
        // DOWN-commands obey immediately: a failing window never drains (waiting
        // would deadlock), and its frames need resending anyway — the rewind is
        // free information-wise; move-epoch makes it era-safe.
        if (busy) {
            LOG_MODEM(DEBUG,
                      "Connection: RX-AUTHORITY hold climb idx=%u for clean boundary",
                      cmd_idx);
            return;  // do NOT arm dedup — the re-carried command must retry
        }
        // A clean boundary makes remainingTxBytes() exact.  Keep the automatic
        // steady-state argmax from spending a descriptor/MODE_CHANGE on a file tail
        // shorter than the complete target burst it priced.  This return is a real
        // HOLD, not tryDescriptorModeSwitch(false): never fall through to the legacy
        // control exchange, and do not arm the dedup latch.
        // A flagged startup probe has its own deliberately smaller M>=4 evidence
        // contract, checked above.  The ordinary latent argmax instead assumes a
        // complete steady-state target burst.  Account for this accepted clean ACK
        // now, even though noteArqRoundOutcome() commits the streak later in order to
        // preserve the callback's single coalesced refill.
        if (!valid_startup_probe) {
            const int post_ack_clean_streak = burst_clean_group_streak_ +
                (accepted_clean_round ? 1 : 0);
            if (!authorityClimbHasSufficientPayload(
                    mod, rate, post_ack_clean_streak)) {
                // The commanded rung's group would outlast the file's tail. A rung between the
                // current one and the command fills a whole group of its own and is at least as
                // reliable as the rung the receiver commanded: climb to the highest such rung rather
                // than hold (GUI, AWGN 15 dB behind an IF filter, 8 KB: 16QAM R2/3 commanded with
                // 4.9 KB left, held on QPSK R2/3 to the end while 8PSK R2/3 filled its group).
                const uint8_t current_idx =
                    coherentRungIndexFor(data_modulation_, data_code_rate_);
                bool partial = false;
                if (current_idx < kRungIdxCount) {
                    for (int r = static_cast<int>(cmd_idx) - 1; r > static_cast<int>(current_idx);
                         --r) {
                        const CoherentPick cp = coherentRungFromIndex(static_cast<uint8_t>(r));
                        if (!coherentRungLocallyEnabled(cp.mod, cp.rate) ||
                            !isFasterMode(cp.mod, cp.rate, data_modulation_, data_code_rate_)) {
                            continue;
                        }
                        if (!authorityClimbHasSufficientPayload(cp.mod, cp.rate,
                                                                post_ack_clean_streak)) {
                            continue;
                        }
                        LOG_MODEM(INFO,
                                  "Connection: RX-AUTHORITY tail climb %s %s -> %s %s "
                                  "(commanded %s %s does not fill a group)",
                                  modulationToString(data_modulation_),
                                  codeRateToString(data_code_rate_),
                                  modulationToString(cp.mod), codeRateToString(cp.rate),
                                  modulationToString(mod), codeRateToString(rate));
                        cmd_idx = static_cast<uint8_t>(r);
                        mod = cp.mod;
                        rate = cp.rate;
                        partial = true;
                        break;
                    }
                }
                if (!partial) return;
            }
        }
    }
    const uint8_t reason = faster ? v2::ModeChangeReason::CHANNEL_IMPROVED
                                  : v2::ModeChangeReason::CHANNEL_DEGRADED;
    const char* old_mod = modulationToString(data_modulation_);
    const char* old_rate = codeRateToString(data_code_rate_);
    if (valid_startup_probe) {
        // Arm BEFORE the commit: descriptor switching synchronously refills the file,
        // so the first target group can reach noteDataBurstKeydown inside
        // tryDescriptorModeSwitch().
        tx_latent_startup_probe_active_ = true;
        tx_latent_startup_probe_airborne_ = false;
        tx_latent_startup_probe_timeout_rollback_pending_ = false;
        tx_latent_startup_probe_base_rung_ = current_before_move;
        LOG_MODEM(INFO,
                  "Connection: LATENT sender armed one-shot R1/2->R2/3 probe");
    }
    // A DOWN command may arrive mid-window: the descriptor regrid is era-safe there
    // because the ARQ abort bumps the move-epoch.
    const bool desc_committed = tryDescriptorModeSwitch(mod, rate, wireSnrDb(), reason);
    if (!desc_committed) {
        // A legacy synchronized launch needs its own give-up semantics. If the peer
        // applies R2/3 but every control ACK is lost, resuming base-rung DATA would
        // create a split-geometry session. The timeout path recognizes this reason
        // and disconnects instead of resuming ambiguous file intents.
        requestModeChange(
            mod, rate, wireSnrDb(),
            valid_startup_probe ? v2::ModeChangeReason::STARTUP_PROBE_BEGIN
                                : reason);
    }
    tx_authority_last_obeyed_ = cmd_idx;
    LOG_MODEM(INFO, "Connection: RX-AUTHORITY obey %s %s -> %s %s via %s",
              old_mod, old_rate, modulationToString(mod), codeRateToString(rate),
              desc_committed ? "DESC-SWITCH" : "MODE_CHANGE");
}

// An escape-drop needs evidence that the peer hears this end: the latest round drew an ACK. Rounds
// that drew nothing (retransmission timeouts in a row) are no evidence against the rung - a dead
// channel or a dead return path kills every rung, and the drop's MODE_CHANGE cannot land there.
// Queued anyway, it is retried into the silence and committed at the return over a link whose next
// burst decodes at the current rung, the handshake colliding with the burst's ACK
// (BUG-ESCAPE-STALE-AFTER-DEAD-CHANNEL). When the rung really is
// too high the peer still hears the rung-independent descriptor and anchor and answers (crater ACK,
// anchored-burst backstop), and under the receiver authority it commands the rung itself. Silence
// is waveform follow's (the down-crossing's silence clock), or nobody's.
bool Connection::escapeHasPeerEvidence(const char* which) {
    if (rto_rounds_since_peer_ack_ == 0) {
        escape_silence_hold_logged_ = false;
        return true;
    }
    if (!escape_silence_hold_logged_) {
        escape_silence_hold_logged_ = true;
        LOG_MODEM(INFO,
                  "Connection: %s escape held: %d retransmission timeout(s) since the peer was "
                  "last heard (silence is no evidence against the rung)",
                  which, rto_rounds_since_peer_ack_);
    }
    return false;
}

void Connection::maybeEscapeStuckFrame() {
    if (!rateAdaptationActive()) return;
    if (state_ != ConnectionState::CONNECTED) return;
    if (mode_change_pending_) return;             // a rate change is already in flight
    if (!isOFDMMode(negotiated_mode_)) return;    // burst-transport rate ladder only
    if (arq_.getTxInFlightBytes() == 0) return;   // nothing in flight to be stuck
    if (moreRobustOfdmCodeRate(data_code_rate_) == data_code_rate_) return;  // already most robust — irreducible
    // Frame-death evidence: ACK rounds that came back without the frame. Retransmissions into a
    // dead channel are no evidence (INV-RATE-EVIDENCE-001): GUI, follow off, ITU Good dips of
    // 100-145 s - the first ACK after the return carried 8-11 silent "retx" and dropped 8PSK R2/3
    // -> QPSK R3/4 whose MODE_CHANGE then collided twice (~22 s each, 3 of 17 runs).
    if (arq_.maxInFlightHeardMissCount() < kStuckRetransmitEscape) return;
    if (!escapeHasPeerEvidence("stuck-frame")) return;

    // The pathological-single-frame 5-retx backstop, kept verbatim
    // (§RETX_PACING_DESIGN_2026_07_03 §2.3). During genuine collapses the round-conditioned
    // the waveform follow's cross-down typically preempts this; on healthy
    // windows only this backstop can fire.
    char trigger[64];
    std::snprintf(trigger, sizeof(trigger), "frame stuck, missing from %d ACKs (%d retx)",
                  arq_.maxInFlightHeardMissCount(), arq_.maxInFlightRetryCount());
    executeEscapeDrop(trigger);
}

// §RETX_PACING_DESIGN_2026_07_03 §1.3 scope gate: CONNECTED **wideband** OFDM
// (OFDM_CHIRP only) on the unified tone-burst burst path, file SENDING with bytes in
// flight — the mirror of the escape's guards. MC-DPSK and OFDM_NARROW are explicitly OUT
// of scope (§6.2): their ACK timers were just re-derived (BUG-MCDPSK-ACK-COLLISION /
// BUG-MCDPSK-FILE-COMPLETION) and their RTT already dwarfs any Tc.
bool Connection::retxPacingScopeActive() const {
    return state_ == ConnectionState::CONNECTED &&
           negotiated_mode_ == WaveformMode::OFDM_CHIRP &&
           file_transfer_.getState() == FileTransferState::SENDING &&
           arq_.getTxInFlightBytes() > 0;
}

// §RETX-PACING: record the modeled END of an OFDM data-burst key-down (flush time +
// exact emitted samples, including the descriptor, repair anchor, and TX guards). This is
// the reference point for T_defer's t_since_last_tx_end subtraction (§1.2): by the time
// the sender LEARNS a round was zero-progress it has already spent part of Tc listening —
// ~3-4 s on the fast-NACK path (deferral bites), ~10+ s on the RTO path (deferral ≈ 0 at
// Good, correct: the RTO already over-paces that path). Recording is unconditional and
// behavior-free (a clock read + member store); every DECISION stays knob-gated.
Connection::PhysicalDataRoundTiming Connection::physicalDataRoundTiming(
    const std::vector<Bytes>& transmitted_frames,
    bool force_full_group_start) const {
    PhysicalDataRoundTiming result;
    // This model is deliberately the 48 kHz wide OFDM encoder geometry.  Narrow OFDM
    // and MC-DPSK have independent, already-derived RTT policies and must never be
    // re-timed from wide symbols/anchors.
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP ||
        transmitted_frames.empty()) {
        return result;
    }

    // Every transmitted DATA frame is a whole number of 648-bit codeword spans: its airtime
    // follows its header's total_cw (a frame cut at an older geometry keeps its own count).
    uint64_t data_samples = 0;
    uint64_t remaining_data_samples = 0;
    uint32_t max_frame_ms = 0;

    for (size_t i = 0; i < transmitted_frames.size(); ++i) {
        const auto header = v2::parseHeader(transmitted_frames[i]);
        int codewords = data_frame_cw_count_;
        if (header.valid && !header.is_control && header.total_cw > 0) {
            codewords = header.total_cw;
        }

        const uint64_t frame_samples =
            connection_policy::wideOFDMWireFrameSamplesForCodewords(
                data_modulation_, data_code_rate_, codewords);
        const uint32_t frame_ms =
            connection_policy::sampleDurationCeilMs(frame_samples);
        data_samples += frame_samples;
        if (i > 0) {
            remaining_data_samples += frame_samples;
        }
        max_frame_ms = std::max(max_frame_ms, frame_ms);
        result.total_codewords += static_cast<uint32_t>(std::clamp(codewords, 1, 255));
        result.max_codewords = std::max<uint8_t>(
            result.max_codewords, static_cast<uint8_t>(std::clamp(codewords, 1, 255)));
    }

    // Sample-exact default StreamingEncoder shape. A singleton is
    // [full chirp + its LTS/data]. A multi-frame turn is
    // [full descriptor chirp + QPSK-R1/4 descriptor LTS/data] followed by each
    // DATA frame's light-LTS/data block.
    uint64_t burst_samples =
        data_samples + connection_policy::kWideOFDMFullAnchorExtraSamples;
    if (transmitted_frames.size() > 1) {
        burst_samples +=
            connection_policy::wideOFDMWireFrameSamplesForCodewords(
                wideOFDMControlModulationForData(data_modulation_),
                CodeRate::R1_4, 1);
        if (force_full_group_start) {
            // encodeBurstLight(..., force_full_preamble=true) emits a reliability
            // group-start chirp+LTS in addition to the descriptor anchor already
            // present in every multi-frame burst.
            burst_samples += connection_policy::kWideOFDMFullAnchorExtraSamples;
        }
    }
    result.waveform_samples = burst_samples;
    result.keyed_samples =
        connection_policy::postProcessedTxSamples(result.waveform_samples);
    result.waveform_airtime_ms =
        connection_policy::sampleDurationCeilMs(result.waveform_samples);
    result.airtime_ms =
        connection_policy::sampleDurationCeilMs(result.keyed_samples);
    result.ack_timeout_ms =
        connection_policy::unifiedBurstAckTimeoutFromPhysicalGeometryMs(
            result.airtime_ms,
            connection_policy::sampleDurationCeilMs(remaining_data_samples),
            max_frame_ms,
            wideOFDMControlModulationForData(data_modulation_),
            transmitted_frames.size() > 1 && !force_full_group_start
                ? connection_policy::kWideOFDMFullAnchorExtraMs
                : 0u);
    return result;
}

uint32_t Connection::noteDataBurstKeydown(
    const std::vector<Bytes>& transmitted_frames,
    bool force_full_group_start) {
    if (negotiated_mode_ != WaveformMode::OFDM_CHIRP || transmitted_frames.empty()) {
        return 0;
    }
    if (tx_latent_startup_probe_active_ &&
        coherentRungIndexFor(data_modulation_, data_code_rate_) == kRungIdxQpskR23) {
        if (tx_latent_startup_probe_airborne_) {
            // Defense in depth: the staged RTO path below should intercept before a
            // second target egress. Never silently weaken the one-shot contract.
            LOG_MODEM(ERROR,
                      "Connection: invariant violation — second LATENT startup-probe "
                      "egress reached physical accounting");
        } else {
            tx_latent_startup_probe_airborne_ = true;
            LOG_MODEM(INFO,
                      "Connection: LATENT startup probe physical group committed");
        }
    }
    const uint32_t airtime_ms =
        physicalDataRoundTiming(transmitted_frames, force_full_group_start).airtime_ms;
    // PLAY-HEAD CARRY: the audio device serializes — a burst submitted while
    // the previous one is still (modeled as) airing QUEUES BEHIND it and starts
    // at the previous modeled end, not now. Without the carry, back-to-back
    // flushes (e.g. RTO resend + escape re-encode ms apart) under-model the second
    // burst's end and the ARQ slot RTO — armed from SUBMIT time — can fire while
    // its own burst is still ON AIR (a whole doomed duplicate burst).
    const auto now = std::chrono::steady_clock::now();
    const auto start = (last_data_burst_end_valid_ && last_data_burst_end_ > now)
                           ? last_data_burst_end_
                           : now;
    const uint32_t queue_delay_ms = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(start - now).count());
    last_data_burst_end_ = start + std::chrono::milliseconds(airtime_ms);
    last_data_burst_end_valid_ = true;
    if (queue_delay_ms > 0) {
        LOG_MODEM(INFO,
                  "Connection: TX queue-behind %u ms — transmitted-frame deadline "
                  "will follow the air schedule (burst airtime %u ms)",
                  queue_delay_ms, airtime_ms);
    }
    return queue_delay_ms;
}

uint32_t Connection::elapsedSinceLastDataBurstEndMs() const {
    if (!last_data_burst_end_valid_) {
        return 0;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now <= last_data_burst_end_) {
        return 0;  // still (modeled as) keyed down — no listening time elapsed yet
    }
    const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             now - last_data_burst_end_).count();
    return static_cast<uint32_t>(std::min<long long>(ms, 0xFFFFFFFFll));
}

// §RETX_PACING_DESIGN_2026_07_03 §1.1/§1.2: one call per ROUND boundary.
//   progress_frames > 0  → the channel just proved it delivers: reset the zero-round
//                          streak and EARLY-RELEASE any armed hold (never wait out a hold
//                          when a late/duplicate SACK finally decodes) — §2.3
//                          g42-protective property.
//   progress_frames == 0 → a fully-failed round (fresh ack with no base advance and no
//                          new SACK bit, or a slot-RTO batch — a timeout IS the absence
//                          of an ack): count it; knob-gated, arm the channel-derived
//                          deferral on BOTH resend triggers (§1.3).
//   progress_frames < 0  → no fresh ack was processed (duplicate/stale/future — the ARQ
//                          ack-signature dedup): NOT a round, touch nothing.
// Partial-SACK rounds land here with progress > 0 and therefore resend immediately
// (status quo) — only zero-progress rounds ever defer (§3).
void Connection::noteArqRoundOutcome(int progress_frames, const char* origin) {
    if (progress_frames >= 0) {
        // The peer is heard on any ACK round, progress or not; a timeout round heard nothing.
        if (std::strcmp(origin, "rto") == 0) {
            ++rto_rounds_since_peer_ack_;
        } else {
            rto_rounds_since_peer_ack_ = 0;
            // The down-crossing's evidence is silence: an empty ACK is the peer answering (its
            // descriptor decoded), which is the receiver's to judge (two empty groups at the floor
            // command MC-DPSK), not a dead link.
            follow_silent_rounds_ = 0;
        }
    }
    if (progress_frames > 0 && rung_switch_burst_sent_) {
        // The peer decoded frames of a burst sent on the new rung: it has adopted it.
        rung_switch_unconfirmed_ = false;
        rung_switch_burst_sent_ = false;
    }
    if (progress_frames > 0) {
        noteFollowOfdmDelivery(progress_frames);  // what OFDM delivers, for the down-crossing
        follow_silent_rounds_ = 0;
        if (retx_pace_hold_ms_ > 0) {
            LOG_MODEM(INFO,
                      "Connection: TROUGH-PACING early release (%d frames progressed, %s)",
                      progress_frames, origin);
        }
        zero_progress_rounds_ = 0;
        retx_pace_hold_ms_ = 0;
        consecutive_escape_drops_ = 0;  // channel proved alive — end the silent escape episode
        // GROUP-SIZE LEVER: a CLEAN round = full retire, nothing left in flight
        // (an ack with holes leaves retransmits in flight). Two in a row unlock
        // the escalated 11.5 s ceiling (burstAirtimeBudgetFrames); anything
        // less resets to the 8.6 s base.
        if (arq_.getTxInFlightBytes() == 0) {
            ++burst_clean_group_streak_;
            if (burst_clean_group_streak_ == 2) {
                LOG_MODEM(INFO,
                          "Connection: GROUP-SIZE streak proven (2 clean rounds) — "
                          "11.5 s ceiling eligibility now depends on the active-rung gate");
            }
        } else {
            burst_clean_group_streak_ = 0;  // holey round: keep short key-downs
        }
        return;
    }
    if (progress_frames < 0) {
        return;  // duplicate/stale ack — never a phantom round (§1.1 dedup)
    }
    if (std::strcmp(origin, "rto") == 0) {
        ++follow_silent_rounds_;  // a round that drew no ACK at all
    }
    burst_clean_group_streak_ = 0;  // zero-progress round: back to the base ceiling
    if (!retxPacingScopeActive()) {
        // Out of scope (MC-DPSK / OFDM_NARROW / no file in flight): never accumulate
        // rounds or holds here — their timers must never see this machinery (§6.2).
        zero_progress_rounds_ = 0;
        retx_pace_hold_ms_ = 0;
        return;
    }

    // RX-AUTHORITY single driver: under receiver authority, a RECEIVED
    // ack is the receiver's living verdict — a zero-progress dup-ack during crater
    // recovery is the receiver SPEAKING ("resend those"), not evidence it can't
    // reach us. Counting it toward the collapse escape would let the sender
    // unilaterally demote mid-recovery while the receiver's verdict commands UP;
    // the two drivers fight and the ladder saws.
    // The escape's charter is ack-SILENCE self-rescue: only RTO rounds (no ack
    // decoded at all) count - the receiver commands the rung on every ACK it sends.
    if (std::strcmp(origin, "rto") != 0) {
        return;
    }

    ++zero_progress_rounds_;
    LOG_MODEM(INFO, "Connection: zero-progress ARQ round %d (%s)",
              zero_progress_rounds_, origin);
    if (mode_change_pending_) {
        return;  // a rate change is already re-anchoring the era; don't stack a hold on it
    }
    const uint32_t elapsed_ms = elapsedSinceLastDataBurstEndMs();
    const float doppler_hz = coherence_valid_ ? coherence_doppler_hz_ : 0.0f;
    const uint32_t hold_ms = connection_policy::retxTroughDeferMs(
        doppler_hz, fading_index_, coherence_score_, coherence_valid_,
        zero_progress_rounds_, elapsed_ms);
    if (hold_ms == 0) {
        return;  // e.g. the ~18 s RTO path already out-waited Tc (§1.2) — add nothing
    }
    retx_pace_hold_ms_ = hold_ms;                 // trigger #1: turn refill (runDeferredArqRefill)
    arq_.deferPendingRetransmits(hold_ms);        // trigger #2: per-slot RTO (one state, both)
    const float tc_s = static_cast<float>(connection_policy::coherenceTimeMsForDoppler(
        connection_policy::retxTroughDopplerHz(doppler_hz, fading_index_,
                                               coherence_score_, coherence_valid_))) /
        1000.0f;
    LOG_MODEM(WARN,
              "Connection: TROUGH-PACING defer %ums (round %d, Tc=%.2fs, elapsed=%ums, %s)",
              hold_ms, zero_progress_rounds_, tc_s, elapsed_ms, origin);
    // Label the pause for the operator (2 AM waterfall rule, §4): a visible "Adapt:" text,
    // not a silent hang. Also the A/B grep hook.
    char buf[96];
    std::snprintf(buf, sizeof(buf), "pace-hold %ums (zero-progress round %d)",
                  hold_ms, zero_progress_rounds_);
    last_adaptive_action_ = buf;
}

void Connection::setRxLevelVerdict(int verdict, uint32_t seq) {
    if (seq == rx_level_verdict_seq_seen_) {
        return;  // stale re-feed — no fresh per-burst measurement since last time
    }
    rx_level_verdict_seq_seen_ = seq;
    rx_level_verdict_pending_for_group_ = true;
    using connection_policy::RxLevelVerdict;
    switch (static_cast<RxLevelVerdict>(verdict)) {
        case RxLevelVerdict::CLIPPED:
            rx_level_clipped_ = true;
            rx_level_low_streak_ = 0;
            break;
        case RxLevelVerdict::LOW:
            rx_level_clipped_ = false;
            ++rx_level_low_streak_;
            break;
        default:
            rx_level_clipped_ = false;
            rx_level_low_streak_ = 0;
            break;
    }
}

size_t Connection::currentDataPayloadCapacity() const {
    if (isOFDMMode(negotiated_mode_)) {
        return v2::ofdmSessionPayloadCapacity(data_code_rate_, data_frame_cw_count_);
    }
    if (usesBoundedVariableMCDPSKFrames()) {
        return mcdpsk_frame::payloadCapacity(data_frame_cw_count_, data_code_rate_);
    }
    return SIZE_MAX;
}

LadderRungId Connection::currentLadderRungId() const {
    if (negotiated_mode_ == WaveformMode::OFDM_CHIRP) {
        return LadderRungId::OFDM_CHIRP;
    }
    if (negotiated_mode_ == WaveformMode::OFDM_NARROW) {
        return LadderRungId::OFDM_NARROW;
    }
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        return connection_policy::rungForMCDPSKConfig(
            data_modulation_, config_.mc_dpsk_num_carriers,
            config_.mc_dpsk_samples_per_symbol, data_frame_cw_count_).id;
    }
    return LadderRungId::UNKNOWN;
}

void Connection::notifyDataModeChanged(float snr_db, float peer_fading_index,
                                       bool snr_is_wire) {
    if (!on_data_mode_changed_) {
        return;
    }
    const bool mc_dpsk = negotiated_mode_ == WaveformMode::MC_DPSK;
    on_data_mode_changed_(data_modulation_, data_code_rate_, data_frame_cw_count_,
                          snr_db, peer_fading_index,
                          mc_dpsk ? config_.mc_dpsk_num_carriers : 0,
                          mc_dpsk ? config_.mc_dpsk_samples_per_symbol : 0,
                          snr_is_wire);
}

// ─────────────────────── [LADDER] per-transfer telemetry ────────────────────────
// Sender-side observability for the fade-riding ladder: accumulates wall time per
// (modulation, rate) rung between startFileTransferNow and transfer completion, and
// counts mid-stream moves (applyDataMode mod/rate changes). Logged ONCE at completion:
//   [LADDER] qpsk_r34=54% qam16_r23=38% moves=9 (52s, ok)
// Pure telemetry — no control effect; wall clock is fine (the faithful gate and the
// rig both run wall==sample time).

// "QPSK"+"R3/4" -> "qpsk_r34" (lowercase, slash dropped) — grep-stable rung labels.
static std::string ladderRungLabel(Modulation mod, CodeRate rate) {
    std::string label = modulationToString(mod);
    label += '_';
    label += codeRateToString(rate);
    std::string out;
    out.reserve(label.size());
    for (char c : label) {
        if (c == '/') continue;
        out += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return out;
}

void Connection::ladderTelemetryStart() {
    ladder_telemetry_active_ = true;
    ladder_moves_ = 0;
    ladder_rung_stats_.clear();
    ladder_transfer_start_ = ladder_rung_start_ = std::chrono::steady_clock::now();
    ladder_cur_mod_ = data_modulation_;
    ladder_cur_rate_ = data_code_rate_;
}

void Connection::ladderTelemetryNoteRung(Modulation mod, CodeRate rate, bool count_move) {
    if (!ladder_telemetry_active_) return;
    const auto now = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(now - ladder_rung_start_).count();
    bool found = false;
    for (auto& s : ladder_rung_stats_) {
        if (s.mod == ladder_cur_mod_ && s.rate == ladder_cur_rate_) {
            s.seconds += seconds;
            found = true;
            break;
        }
    }
    if (!found) {
        ladder_rung_stats_.push_back({ladder_cur_mod_, ladder_cur_rate_, seconds});
    }
    ladder_rung_start_ = now;
    ladder_cur_mod_ = mod;
    ladder_cur_rate_ = rate;
    if (count_move) ++ladder_moves_;
}

void Connection::ladderTelemetryFinish(bool success) {
    if (!ladder_telemetry_active_) return;
    ladderTelemetryNoteRung(data_modulation_, data_code_rate_, /*count_move=*/false);
    ladder_telemetry_active_ = false;
    double total_s = 0.0;
    for (const auto& s : ladder_rung_stats_) total_s += s.seconds;
    if (total_s <= 0.0) return;
    std::string line;
    char buf[64];
    for (const auto& s : ladder_rung_stats_) {
        std::snprintf(buf, sizeof(buf), "%s%s=%.0f%%", line.empty() ? "" : " ",
                      ladderRungLabel(s.mod, s.rate).c_str(), 100.0 * s.seconds / total_s);
        line += buf;
    }
    LOG_MODEM(INFO, "Connection: [LADDER] %s moves=%d (%.0fs, %s)",
              line.c_str(), ladder_moves_, total_s, success ? "ok" : "fail");
}

void Connection::applyDataMode(Modulation mod, CodeRate rate, int cw_count,
                               LadderRungId rung_id) {
    // Any data-mode application is an acquisition-era boundary for the experimental
    // partial-SACK shortcut.  Fail closed even when a caller eventually resolves to
    // the same tuple; a stale exact-group ACK must never bridge a control transaction.
    bool family_changed_outside_crossing = false;
    if (rung_id != LadderRungId::UNKNOWN) {
        const auto rung = connection_policy::ladderRungForId(rung_id);
        if (rung.id != LadderRungId::UNKNOWN) {
            const auto wideband = [](WaveformMode m) {
                return m == WaveformMode::MC_DPSK || m == WaveformMode::OFDM_CHIRP;
            };
            family_changed_outside_crossing =
                !in_waveform_crossing_ && waveformFollowActive() &&
                wideband(rung.waveform) && wideband(negotiated_mode_) &&
                rung.waveform != negotiated_mode_;
            negotiated_mode_ = rung.waveform;
            if (rung.waveform == WaveformMode::MC_DPSK) {
                config_.mc_dpsk_num_carriers = rung.num_carriers;
                config_.mc_dpsk_samples_per_symbol = rung.samples_per_symbol;
                mod = rung.modulation;
                rate = rung.code_rate;
                if (cw_count == 0) {
                    cw_count = rung.cw_count;
                }
            }
        }
    }

    // Resolve final CW count: explicit value if specified (e.g. from
    // MODE_CHANGE wire byte), else auto-pick from rate.
    const int new_cw = (cw_count > 0)
        ? v2::sanitizeFixedFrameCodewords(cw_count)
        : connection_policy::recommendCWCount(mod, rate, negotiated_mode_);
    const bool rate_changed = rate != data_code_rate_;
    const bool cw_changed = new_cw != data_frame_cw_count_;
    // A MODULATION change (e.g. the QPSK-R3/4 -> QAM16-R2/3 climb) changes the constellation
    // geometry (bits/symbol -> frame airtime; per-CW BYTE capacity is rate/CW-derived,
    // getFixedFramePayloadCapacity, and does NOT change with modulation) — so like a rate/CW
    // change it must trigger the re-encode + HARQ flush. Computed BEFORE data_modulation_ is overwritten
    // below. NOTE: this drives the soft_combine_harq_.clear() below (stale old-constellation LLRs
    // would corrupt HARQ) and, only when the ARQ really abandons its in-flight frames, the file
    // layer's requeuePendingChunks(). The ARQ-window rewind lives in setCodeRate() /
    // setFixedFrameCodewords() (via configureArqForCurrentDataMode), which early-return on an
    // unchanged rate/CW: a modulation-only transition keeps the in-flight frames (their byte
    // capacity is LDPC K x cw_count, not modulation-derived) and retransmits them at the new
    // constellation. That transition IS on the default path - 32QAM R2/3 <-> 16QAM R2/3, both
    // 16 codewords (the earlier note that it only occurred under ULTRA_QAM16_R34 was false since
    // the 32QAM R2/3 rung shipped) - and rewinding the file layer for it lost a chunk
    // (BUG-FILE-REQUEUE-WITHOUT-ARQ-ABORT).
    const Modulation old_mod_for_streak = data_modulation_;
    const CodeRate old_rate_for_streak = data_code_rate_;
    const bool mod_changed = mod != data_modulation_;
    const bool geometry_changed = rate_changed || cw_changed || mod_changed;

    // A fragmented message/binary object is cut once using the geometry active
    // at admission. Ordinary adaptive moves are held by
    // hasGeometryBoundDataOperation(), but mandatory receiver-commanded or
    // stuck-frame demotions must still be able to escape a window that will not
    // drain. The old slots are always abandoned with a forced move-epoch bump, so
    // the peer discards any partial old prefix instead of stitching or accepting
    // truncated bytes; what differs is what happens to the LOGICAL OBJECT.
    //
    // Nothing in the physics requires the message to die here. A geometry change
    // invalidates the object's FRAGMENTATION (fragment size is a function of the
    // negotiated capacity), not the object — its information content is unchanged,
    // and the payload is still in hand. So re-cut it at the new capacity and
    // re-submit it. That is only safe because the receiver suppresses a duplicate
    // by object id: the sender cannot tell "peer never got it" from "peer got it,
    // ACK still in flight", and no sender-side heuristic resolves that (both were
    // tried and measured — see BUG-MESSAGE-LOST-ON-FORCED-DEMOTE).
    //
    // A binary/TNC payload carries the same identity (PayloadType::BINARY_OBJECT) and is
    // re-gridded the same way, never dropped: no layer above retries it
    // (BUG-BINARY-LOST-ON-GEOMETRY-CHANGE).
    std::vector<OutboundMessageTxRecord> geometry_failed_message_records;
    std::vector<OutboundMessageTxRecord> geometry_regridded_message_records;
    bool geometry_failed_nonfile_operation = false;
    if (geometry_changed &&
        file_transfer_.getState() != FileTransferState::SENDING) {
        const bool fragment_batch_active = !pending_tx_fragments_.empty();
        const bool arq_payload_active = arq_.getTxInFlightBytes() > 0;
        const bool submitted_message_active =
            std::any_of(outbound_message_tx_records_.begin(),
                        outbound_message_tx_records_.end(),
                        [](const OutboundMessageTxRecord& record) {
                            return record.first_seq_valid &&
                                   !record.terminal_reported;
                        });
        geometry_failed_nonfile_operation =
            fragment_batch_active || arq_payload_active ||
            submitted_message_active;
        if (geometry_failed_nonfile_operation) {
            // The epoch/rebase contract tells the peer to drop the stale prefix, so
            // a connected session can re-send the object on the new grid.
            const bool regrid_contract_available =
                state_ == ConnectionState::CONNECTED;
            // What the peer already holds of each object: ARQ completes slots in order, so the
            // first acked_fragment_count_ fragments of the batch are delivered at the receiver,
            // which keeps that prefix across the move-epoch change (BUG-OBJECT-REGRID-RESTARTS).
            std::map<uint64_t, size_t> acked_bytes_by_token;
            for (size_t i = 0; i < std::min(acked_fragment_count_, pending_tx_fragments_.size()) &&
                               i < pending_tx_fragment_message_tokens_.size();
                 ++i) {
                acked_bytes_by_token[pending_tx_fragment_message_tokens_[i]] +=
                    pending_tx_fragments_[i].size();
            }
            for (auto it = outbound_message_tx_records_.begin();
                 it != outbound_message_tx_records_.end();) {
                const bool token_in_fragment_batch =
                    std::find(pending_tx_fragment_message_tokens_.begin(),
                              pending_tx_fragment_message_tokens_.end(),
                              it->token) !=
                    pending_tx_fragment_message_tokens_.end();
                const bool active_record =
                    !it->terminal_reported &&
                    (it->first_seq_valid || token_in_fragment_batch);
                if (!active_record) {
                    ++it;
                    continue;
                }
                // The queue depth check counts the re-grids decided SO FAR in this
                // loop as well: a batch can hold several active objects, and
                // checking only the live deque would let them overshoot the cap
                // together.
                const bool can_regrid =
                    regrid_contract_available &&
                    it->object_id != 0 &&
                    (receiver_commanded_geometry_change_ ||
                     it->geometry_regrid_attempts < kMaxMessageGeometryRegridAttempts) &&
                    queued_payloads_.size() +
                            geometry_regridded_message_records.size() <
                        kMaxQueuedPayloads;
                if (can_regrid) {
                    if (!receiver_commanded_geometry_change_) ++it->geometry_regrid_attempts;
                    const auto acked = acked_bytes_by_token.find(it->token);
                    if (acked != acked_bytes_by_token.end() && acked->second > 0) {
                        // In wire-byte coordinates: a resume attempt's payload starts with its
                        // header, then the object from attempt_offset on.
                        const size_t p = acked->second;
                        const size_t confirmed =
                            it->attempt_offset == 0
                                ? p
                                : it->attempt_offset +
                                      (p > kObjectResumeHeaderBytes ? p - kObjectResumeHeaderBytes
                                                                    : 0);
                        it->confirmed_wire_bytes = std::max<uint32_t>(
                            it->confirmed_wire_bytes, static_cast<uint32_t>(std::min<size_t>(
                                                          confirmed, kObjectResumeMaxOffset)));
                    }
                    // Drop only the WIRE identity of the old attempt. token,
                    // object_id, text, submitted_at and submitted_reported survive,
                    // so the operator still sees exactly one SUBMITTED and, later,
                    // exactly one terminal result for this object.
                    it->first_seq = 0;
                    it->last_seq = 0;
                    it->first_seq_valid = false;
                    it->expected_fragments = 0;
                    it->assigned_fragments = 0;
                    geometry_regridded_message_records.push_back(*it);
                    ++it;
                    continue;
                }
                it->terminal_reported = true;
                geometry_failed_message_records.push_back(*it);
                it = outbound_message_tx_records_.erase(it);
            }

            LOG_MODEM(WARN,
                      "Connection: Regridding %zu / abandoning %zu active message object(s) before geometry change %s %s -> %s %s",
                      geometry_regridded_message_records.size(),
                      geometry_failed_message_records.size(),
                      modulationToString(data_modulation_),
                      codeRateToString(data_code_rate_),
                      modulationToString(mod), codeRateToString(rate));
            deferred_fragment_refill_ = false;
            burst_mode_active_ = false;
            burst_tx_buffer_.clear();
            arq_.abortPendingTx(/*force_move_epoch_bump=*/true);
            pending_tx_fragments_.clear();
            pending_tx_fragment_flags_.clear();
            pending_tx_fragment_message_tokens_.clear();
            next_fragment_idx_ = 0;
            acked_fragment_count_ = 0;
            arq_submit_message_token_ = 0;
        }
    }
    // Pending chunks must be re-encoded if rate OR CW OR modulation changed: the ARQ payload
    // capacity depends on all three, and chunks queued under the old geometry will
    // overflow / mis-align under the new one.
    // The file layer re-queues its pending chunks only if the ARQ actually abandons the frames
    // that carry them (below, after the ARQ is reconfigured). A change that leaves the frame
    // payload capacity alone - modulation only, 32QAM R2/3 <-> 16QAM R2/3 at 16 codewords - keeps
    // the ARQ's in-flight frames, which it retransmits at the new constellation; a file layer
    // rewound anyway re-sends their bytes as new frames, its sent/acked ledger falls behind the
    // ARQ's, the next real abort re-queues nothing, and a chunk is lost while the sender reports
    // the file complete.
    const bool requeue_file_candidate =
        geometry_changed &&
        file_transfer_.getState() == FileTransferState::SENDING &&
        file_transfer_.hasPendingChunks();
    const bool refill_file =
        geometry_changed &&
        file_transfer_.getState() == FileTransferState::SENDING;
    const uint32_t arq_aborts_before = arq_.txAbortGeneration();

    // [LADDER] telemetry: close the current rung segment on a real mid-transfer move.
    if ((rate_changed || mod_changed) && ladder_telemetry_active_) {
        ladderTelemetryNoteRung(mod, rate, /*count_move=*/true);
    }

    data_modulation_ = mod;
    data_code_rate_ = rate;
    data_frame_cw_count_ = new_cw;
    config_.fixed_frame_codewords = new_cw;
    data_ladder_rung_id_ = (rung_id != LadderRungId::UNKNOWN)
        ? rung_id
        : currentLadderRungId();
    configureArqForCurrentDataMode();
    if (requeue_file_candidate && arq_.txAbortGeneration() != arq_aborts_before) {
        file_transfer_.requeuePendingChunks();
    }
    // MC-DPSK rate change: a negotiated data mode is a fresh start for the receiver's controller
    // (the peer begins at this constellation) and for the sender's command ordering.
    if (negotiated_mode_ == WaveformMode::MC_DPSK) {
        // The first probe's run is priced for the step the session actually starts at (its rung
        // and the one above), not the bottom pair: the 16-FSK -> 16-FSK-F pair (a full-length
        // 16-FSK control ACK in the timeout) would price a session starting at 16-FSK-F at 3
        // clean bursts where its own 16-FSK-F -> DQPSK step costs 2.
        const int start_rung = std::max(0, connection_policy::mcDpskRungIndexFor(data_modulation_));
        mcdpsk_rate_ctl_.reset(
            start_rung,
            connection_policy::mcDpskFirstProbeAfterCleanBursts(
                start_rung, config_.mc_dpsk_num_carriers, config_.mc_dpsk_samples_per_symbol,
                data_frame_cw_count_));
        rx_mcdpsk_frames_since_command_ = 0;
        mcdpsk_last_command_group_seq_ = -1;
        mcdpsk_probe_cap_active_ = false;
    }
    // §RETX-PACING: a mode/rate change starts a NEW era — the zero-round evidence and any
    // armed hold belong to the rung we just left (§7 checklist: reset on applyDataMode).
    zero_progress_rounds_ = 0;
    retx_pace_hold_ms_ = 0;
    // GROUP-SIZE: the clean streak is CHANNEL evidence (fade cadence), not rung
    // evidence — an UP-move was itself earned by clean rounds, so it carries the
    // streak (resetting on climbs made escalation unreachable on short
    // transfers: the ladder's own ramp consumed the window). DOWN/lateral moves
    // mean the channel got worse — reset; a crater at the new rung resets via
    // the round accounting regardless.
    {
        const uint8_t old_idx = coherentRungIndexFor(old_mod_for_streak, old_rate_for_streak);
        const uint8_t new_idx = coherentRungIndexFor(mod, rate);
        if (new_idx <= old_idx || old_idx == kRungIdxNone) {
            burst_clean_group_streak_ = 0;
        }
    }
    // RX-RATE-CMD Phase 2: an APPLIED mod/rate change is exactly the adoption the
    // receiver's standing rung command was waiting for (descriptor adopt and legacy
    // MODE_CHANGE both funnel through here) — clear the once-per-committed-move latch
    // so the next ACK stops carrying the consumed command. An idempotent re-apply
    // (nothing changed) is NOT an adoption and keeps the latch.
    if (rate_changed || mod_changed) {
        // RX-AUTHORITY: any real mode move (an obey, an ack-silence escape, a
        // legacy exchange) starts a new era for the obey-dedup — without this, a
        // safety escape that moved us OFF a previously-obeyed target would block
        // re-obeying that same target when the receiver re-commands it.
        tx_authority_last_obeyed_ = 0;
    }
    if (geometry_changed) {
        soft_combine_harq_.clear();  // mod change => old-constellation LLRs would corrupt HARQ
        // The burst ack_timeout follows the new mode: unifiedBurstAckTimeoutMs derives it
        // from the live modulation/rate, so a MODE_CHANGE onto a slower rate does not keep
        // a timeout too short for the burst+ack round-trip (premature resends every group).
    }

    if (refill_file) {
        deferred_file_refill_ = true;
    }

    // Re-admit the re-gridded objects only now: the new geometry is installed, so
    // whoever dispatches them next re-fragments at the CURRENT capacity. They go to
    // the FRONT, in admission order, because they were accepted before anything
    // already waiting — pushing them to the back would reorder the operator's
    // messages. Dispatch is deliberately left to the caller's post-commit refill and
    // the CONNECTED tick; sending from inside applyDataMode would re-enter ARQ from
    // a geometry-change call stack.
    if (!geometry_regridded_message_records.empty() &&
        state_ == ConnectionState::CONNECTED) {
        for (auto it = geometry_regridded_message_records.rbegin();
             it != geometry_regridded_message_records.rend(); ++it) {
            Bytes wire = outboundMessageAttemptWireBytes(it->token, currentDataPayloadCapacity());
            if (wire.empty()) {
                // Unreachable: the record was deliberately kept above. Loud rather
                // than silent — a stranded record would never reach a terminal
                // status, and the operator would watch it hang forever.
                LOG_MODEM(ERROR,
                          "Connection: Re-gridded message token %llu has no wire bytes; failing it",
                          static_cast<unsigned long long>(it->token));
                failOutboundMessageRecord(it->token);
                continue;
            }
            queued_payloads_.push_front(QueuedPayload{
                std::move(wire), it->binary, it->token, it->enqueue_order});
        }
        LOG_MODEM(INFO,
                  "Connection: Re-queued %zu message object(s) for re-fragmentation at %s %s cw=%d (attempt limit %u; peer suppresses the duplicate by object id)",
                  geometry_regridded_message_records.size(),
                  modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_), data_frame_cw_count_,
                  static_cast<unsigned>(kMaxMessageGeometryRegridAttempts));
    }

    // Publish only after the old ARQ identities are gone and the new geometry is
    // fully installed. Reentrant application code can now submit its retry; while
    // a MODE_CHANGE commit is still pending it will be queued and released by the
    // caller's normal post-commit refill.
    emitFailedMessageRecords(geometry_failed_message_records);
    // The legacy boolean callback carries no object identity, so it can only be
    // honest about a batch. Fire it when something really died: a terminal message
    // failure, or an abandoned operation with no identity to re-grid (binary/TNC).
    // Firing it for a re-gridded object would contradict the attributed status
    // stream, which still says SUBMITTED.
    const bool reportable_terminal_failure =
        !geometry_failed_message_records.empty() ||
        (geometry_failed_nonfile_operation &&
         geometry_regridded_message_records.empty());
    if (reportable_terminal_failure && on_message_sent_) {
        on_message_sent_(false);
    }
    if (family_changed_outside_crossing) {
        // A data-mode change moved this session across waveforms without the crossing path, so
        // the modem would stay on the old waveform. Route it through the modem's crossing (and
        // say so: the caller is the bug).
        LOG_MODEM(ERROR,
                  "Connection: WAVEFORM FOLLOW: a data-mode change moved the session to %s %s %s "
                  "outside a crossing; switching the modem with it",
                  waveformModeToString(negotiated_mode_), modulationToString(data_modulation_),
                  codeRateToString(data_code_rate_));
        if (on_waveform_crossing_) {
            const bool mc_target = negotiated_mode_ == WaveformMode::MC_DPSK;
            on_waveform_crossing_(negotiated_mode_, data_modulation_, data_code_rate_,
                                  data_frame_cw_count_,
                                  mc_target ? config_.mc_dpsk_num_carriers : 0,
                                  mc_target ? config_.mc_dpsk_samples_per_symbol : 0);
        }
    }
}

void Connection::commitPendingModeChange(const char* outcome) {
    if (!mode_change_pending_) {
        return;
    }

    LOG_MODEM(INFO, "Connection: MODE_CHANGE %s, applying %s %s",
              outcome,
              modulationToString(pending_modulation_),
              codeRateToString(pending_code_rate_));
    {
        // Applied now, decided by the receiver earlier: a message re-gridded across it keeps its
        // regrid allowance (otherwise a third commanded rung change in a row abandons the message
        // and a TNC host closes the session on the send failure).
        const bool saved = receiver_commanded_geometry_change_;
        receiver_commanded_geometry_change_ =
            saved || pending_mode_change_receiver_commanded_;
        applyDataMode(pending_modulation_, pending_code_rate_,
                      pending_cw_count_, pending_ladder_rung_id_);
        receiver_commanded_geometry_change_ = saved;
    }
    pending_mode_change_receiver_commanded_ = false;
    mode_change_pending_ = false;
    mode_change_timeout_ms_ = 0;
    mode_change_retry_count_ = 0;
    pending_ladder_rung_id_ = LadderRungId::UNKNOWN;
    // A normal rate/CW regrid has already invalidated old serialized identities. This
    // matters for the same-rate/same-CW modulation edge, where live bytes remain valid
    // and only the physical constellation changes.
    arq_.resumeDeferredTimeoutRetransmits(/*timeout_ms=*/1);

    // pending_snr_db_ is what WE embedded in our MODE_CHANGE request — a LOCAL value.
    notifyDataModeChanged(pending_snr_db_, pending_fading_index_, /*snr_is_wire=*/false);
    runDeferredArqRefill();
}

// ═══════════════ DESC-SWITCH — descriptor-committed rate/mod move ═══════════════
// docs/MODE_SWITCH_PIGGYBACK_DESIGN_2026_07_03.md §5.1. The DECISION machinery (RateController EMA + ssthresh +
// QAM16 climb/demote + clean-boundary gate + escape drops) is UNTOUCHED — only the COMMIT
// changes: instead of the MODE_CHANGE stop-and-wait round-trip (2.4-4 s clean, 18.5 s per
// retry × 2-9 receptions in troughs, TX frozen throughout), the sender applies the mode
// locally and the next burst's BURST_HEADER descriptor — control-profile QPSK R1/4,
// already trusted by the RX demod for exactly this reconfiguration — IS the announcement.
//
// Phase-1 scope gate: CLEAN-BOUNDARY wideband-OFDM ladder moves. This function itself
// carries NO in-flight guard — the boundary property comes from its callers. Phase 2
// (RX-RATE-CMD, maybeApplyRxRateCommand) adds the ONE sanctioned mid-window caller: a
// receiver-commanded demote; the resulting commitLocalModeSwitch regrid is era-safe (the ARQ abort bumps the move-epoch).
// Excluded BY DESIGN (all keep the legacy MODE_CHANGE exchange):
//   - connect-time INITIAL_SETUP and USER_REQUEST moves,
//   - MC-DPSK rung moves (carriers/sps need ladder_rung_id on the wire) and OFDM_NARROW,
//   - sender-initiated stuck/collapse escapes (silence does not prove descriptor receipt).
bool Connection::tryDescriptorModeSwitch(Modulation mod, CodeRate rate,
                                         float measured_snr, uint8_t reason) {
    if (state_ != ConnectionState::CONNECTED) return false;
    // The OFDM ladders: wideband, and narrowband (every narrowband burst carries a chirp anchor
    // and the descriptor, so a descriptor-committed rung is as safe there).
    if (!ofdmRateLadderActive()) return false;
    if (mode_change_pending_) return false;  // a legacy exchange is already in flight

    // CW pick: IDENTICAL to requestModeChange (operator --cw-count override preserved,
    // else the Doppler-coherence-refined channel recommendation) so the descriptor
    // announces the same frame geometry the old exchange would have negotiated.
    const int cw = (config_.forced_cw_count != 0)
        ? v2::sanitizeFixedFrameCodewords(config_.forced_cw_count)
        : connection_policy::recommendCWCountForChannel(
              mod, rate, negotiated_mode_,
              connection_policy::coherenceAdjustedFadingIndex(
                  fading_index_, coherence_score_, coherence_valid_),
              // measured_snr is the caller's WIRE value (every call site passes
              // wireSnrDb()) and may be the stale sentinel. The geometry decision uses
              // the last real measurement; commitLocalModeSwitch below still receives
              // measured_snr, so what goes on the wire is unchanged.
              decisionSnrDb());

    // Descriptor-bearing-burst guard: encodeBurstLight emits NO BURST_HEADER for a
    // single-frame burst (streaming_encoder.cpp:476-489) — the announcement could not
    // ride, and the lone post-switch frame would be undecodable at the peer's old
    // geometry (an RTO grind at the file tail, NOT the §6 row-1 one-lost-group case).
    // Commit via descriptor only when the remaining file payload guarantees a >=2-frame
    // (descriptor-bearing) group at the NEW geometry; the file tail and the non-file
    // (message) path fall back to the legacy exchange, which handles them correctly
    // today. This is also where the mid-transfer dead-air lives, so the fallback costs
    // nothing the design targets.
    if (file_transfer_.getState() != FileTransferState::SENDING) return false;
    const auto progress = file_transfer_.getProgress();
    // What the new geometry carries: the bytes not yet chunked (transferred_bytes is the chunking
    // offset, not the acknowledged one) plus the in-flight ones the commit's move-epoch regrid
    // re-queues. Counting only the unchunked bytes would refuse every switch at the file tail - all
    // chunks out, none acknowledged - and the receiver's demote would fall back to a MODE_CHANGE that
    // retries into the trough it answered (BUG-TAIL-DEMOTE-VIA-MODE-CHANGE).
    const size_t unchunked_bytes = progress.total_bytes > progress.transferred_bytes
        ? progress.total_bytes - progress.transferred_bytes
        : 0;
    const size_t requeued_bytes = arq_.getTxInFlightBytes();
    const size_t remaining_bytes = unchunked_bytes + requeued_bytes;
    if (remaining_bytes == 0) return false;
    const size_t frame_payload = v2::ofdmSessionPayloadCapacity(rate, cw);
    const size_t chunk_bytes =
        (frame_payload > FileTransferController::FILE_DATA_OVERHEAD)
            ? frame_payload - FileTransferController::FILE_DATA_OVERHEAD
            : 0;
    if (chunk_bytes == 0 || remaining_bytes <= chunk_bytes) return false;

    commitLocalModeSwitch(mod, rate, cw, measured_snr, reason);
    return true;
}

// The COMMIT half (§5.1 steps 1-3): applyDataMode NOW — no mode_change_pending_, no
// retry timer, no TX freeze; the next burst's descriptor (stamped with the new
// mod/rate/cw/z by transmitBurst → setDataMode) announces the move. Boundary cases:
//   - CLEAN boundary (all Phase-1 callers): the send window is drained, so
//     requeuePendingChunks() and arq_.setCodeRate's abort/rewind are no-ops — an
//     EMPTY-window regrid is collision-free by construction and needs NO epoch bump
//     (the existing machinery still stamps
//     EPOCH_REBASE on the first frame at the window base and echoes the epoch on the
//     tone-ACK — belt-and-braces, zero extra work here).
//   - MID-WINDOW (Phase 2's receiver-commanded demote, the ONLY such caller): frames ARE in flight — applyDataMode
//     requeues the pending chunks and the arq_.setCodeRate abort/rewind fires,
//     bumping the TX move-epoch (setCodeRate rate-abort; same-rate mod/CW regrids bump via the abortPendingTx payload-drop site) so the regrid is
//     a recognized new era, and the log line below shows the bumped value.
void Connection::commitLocalModeSwitch(Modulation mod, CodeRate rate, int cw_count,
                                       float measured_snr, uint8_t reason) {
    (void)reason;  // decision telemetry only — nothing rides a control frame on this path
    // FIXED-GRID BAND: capture the pilot geometry BEFORE the switch.
    const int old_spacing = ultra::ofdm_link_adaptation::recommendedPilotSpacing(
        data_modulation_, data_code_rate_);
    applyDataMode(mod, rate, cw_count, currentLadderRungId());
    const int new_spacing =
        ultra::ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);

    // Arm the switch one-shot for the next descriptor-bearing burst. It anchors that burst
    // on a full chirp+LTS only where rateSwitchCarriesAnchor says so (a 500 Hz switch to a
    // rung below its cold-acquisition floor): a wideband descriptor is found by its frame
    // structure, the same control-profile template on every rung. (The chirp-mode sender
    // anchored every commit, F163: a missed light switch descriptor cost ~25 s.)
    desc_switch_full_anchor_pending_ = true;
    rung_switch_unconfirmed_ = true;
    rung_switch_burst_sent_ = false;
    if (new_spacing != old_spacing) {
        LOG_MODEM(INFO,
                  "Connection: DESC-SWITCH grid change (pilot sp %d -> %d) — full "
                  "anchor armed",
                  old_spacing, new_spacing);
    } else {
        LOG_MODEM(INFO,
                  "Connection: DESC-SWITCH within fixed grid (sp %d) — warm state "
                  "carries; full anchor armed for the switch descriptor (F163)",
                  new_spacing);
    }

    ++stats_.descriptor_mode_switches;
    // A/B grep line (§7.2 metric): the epoch is the ARQ TX move-epoch; a
    // clean-boundary commit never bumps it.
    LOG_MODEM(INFO, "Connection: DESC-SWITCH commit %s %s (epoch %u)",
              modulationToString(mod), codeRateToString(rate),
              static_cast<unsigned>(arq_.txMoveEpoch()));

    // GUI/modem follow-through — the encoder picks up the new mode before the next
    // transmitBurst. Same notify commitPendingModeChange fires; LOCAL reading.
    notifyDataModeChanged(measured_snr, wireFadingIndex(), /*snr_is_wire=*/false);
    // applyDataMode deferred the file refill (rate/CW/mod changed while SENDING);
    // release it now — the next burst goes out at the new rung with NO idle round-trip
    // (the whole point: the mode_change_pending_ TX freeze is gone).
    runDeferredArqRefill();
}

// RX side (§5.1 step 4b): the decoder consumed a mode-hop BURST_HEADER descriptor
// (wired decoder → ModemEngine → frontend binding → ProtocolEngine::onDescriptorModeChange,
// mirroring onBurstGroupReceived — same thread/locking class, §6 row 11). Run the
// RX-relevant subset of a mode change: applyDataMode sets data_modulation_/
// data_code_rate_/data_frame_cw_count_ and configureArqForCurrentDataMode refreshes
// window/timers/chunk capacity — ofdmWindowSize is mod/rate-dependent, so without this a
// receiver holding the old window would below-window-drop the tail of a wider post-hop
// burst. NO MODE_CHANGE ACK machinery fires: confirmation is the switched group's
// tone-burst ACK (implicit and free).
void Connection::onDescriptorModeChange(Modulation mod, CodeRate rate, int cw_per_frame) {
    if (disconnect_teardown_active_) return;
    if (state_ != ConnectionState::CONNECTED) return;
    if (!ofdmRateLadderActive()) return;  // the OFDM ladders' scope
    if (mod == data_modulation_ && rate == data_code_rate_ &&
        (cw_per_frame <= 0 || cw_per_frame == data_frame_cw_count_)) {
        return;  // already adopted (re-announced descriptor on a resend) — idempotent
    }
    if (arq_.getTxInFlightBytes() > 0) {
        // Receiver-ISS asymmetry (§6 row 12): WE have our own DATA in flight
        // (half-duplex interactive role overlap). Adopting the peer's TX geometry now
        // would abort OUR send window; per-direction rungs are independent and the
        // peer's next descriptor re-announces. Skip.
        LOG_MODEM(WARN,
                  "Connection: DESC-SWITCH adopt skipped (%s %s) — local DATA in flight",
                  modulationToString(mod), codeRateToString(rate));
        return;
    }
    // §8 checklist 4: clean-boundary invariant — at a boundary switch the RX slots are
    // provably empty (the sender's drained window ⟹ we delivered in-order), so
    // arq_.setCodeRate's RX discard below is a no-op. Non-empty slots + move-epoch OFF
    // mean the sender committed mid-window without era safety — log loudly; the discard
    // still runs (existing setCodeRate semantics) and the sender's ARQ resends cover
    // the loss. This is the EXPECTED Phase-2 escape-adopt shape
    // (RX-RATE-CMD mid-window commit: the descriptor arrives ahead of the EPOCH_REBASE
    // frames whose adoption performs the discard) — INFO, not a violation.
    if (arq_.bufferedRxFrameCount() > 0) {
        LOG_MODEM(INFO,
                  "Connection: DESC-SWITCH mid-window adopt with %zu buffered RX "
                  "frames — era safety via move-epoch (Phase-2 escape path)",
                  arq_.bufferedRxFrameCount());
    }
    // A/B grep line (§7.2 metric).
    LOG_MODEM(INFO, "Connection: DESC-SWITCH adopt %s %s",
              modulationToString(mod), codeRateToString(rate));
    applyDataMode(mod, rate, cw_per_frame, LadderRungId::UNKNOWN);
    ++stats_.descriptor_mode_switches;
    // GUI/modem follow-through: LOCAL snr reading (no SNR rides a descriptor); peer
    // fading unknown on this path → -1.0 = the existing "n/a" render.
    notifyDataModeChanged(measured_snr_db_, /*peer_fading_index=*/-1.0f,
                          /*snr_is_wire=*/false);
    runDeferredArqRefill();
}

void Connection::resetOfdmLadderState() {
    // The OFDM ladder's per-session state: what a fresh connection starts from, and what an
    // MC-DPSK -> OFDM crossing starts from (waveform follow) - none of it is evidence about a
    // channel the ladder has not yet carried data on.
    // §RETX-PACING: trough-pacing round state.
    zero_progress_rounds_ = 0;
    retx_pace_hold_ms_ = 0;
    last_data_burst_end_valid_ = false;
    // RX-RATE-CMD Phase 2 state (the seq dedup space restarts with the ARQ; a stale standing
    // command must never leak across sessions or eras).
    rebase_voice_event_seq_ = 0;
    rx_rebase_voice_seq_seen_ = -1;
    rx_authority_cmd_ = 0;
    tx_authority_last_obeyed_ = 0;
    rx_auth_clean_streak_ = 0;
    burst_obs_snr_db_ = -1.0f;
    burst_obs_fading_ = -1.0f;
    burst_obs_coh_valid_ = false;
}

void Connection::resetAdaptiveDecisionState() {
    // All outcome estimators and burst-policy evidence are scoped to one QSO. A persistent
    // GUI/TNC process must not seed the next peer/channel from the preceding transfer, nor
    // inherit the every-Nth probe phase, an already-escalated eight-frame burst streak,
    // a saturated collapse-escape episode, or the preceding QSO's rung-dwell clock.
    latent_ctl_.reset();
    evm_selector_.reset();
    burst_obs_frame_evm_db_.clear();
    burst_obs_frame_eff_evm_db_.clear();
    latent_startup_probe_allowed_ = true;
    latent_startup_probe_waiting_ = false;
    latent_startup_probe_spent_ = false;
    latent_startup_probe_clean_groups_ = 0;
    latent_startup_probe_pending_base_groups_ = 0;
    latent_startup_probe_rollback_pending_ = false;
    latent_startup_probe_failed_ = false;
    tx_latent_startup_probe_active_ = false;
    tx_latent_startup_probe_airborne_ = false;
    tx_latent_startup_probe_timeout_rollback_pending_ = false;
    tx_latent_startup_probe_base_rung_ = kRungIdxNone;
    tx_authority_ack_identity_valid_ = false;
    tx_authority_ack_group_seq_ = 0;
    tx_authority_ack_frame_mask_ = 0;
    tx_authority_ack_move_epoch_ = 0;
    tx_authority_ack_lowest_cmd_ = kRungIdxNone;
    goodput_last_verdict_ = {};
    goodput_last_verdict_valid_ = false;
    burst_clean_group_streak_ = 0;
    consecutive_escape_drops_ = 0;
}

} // namespace protocol
} // namespace ultra
