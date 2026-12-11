#include "ofdm_rate_authority.hpp"

#include "connection_policy.hpp"
#include "file_transfer.hpp"
#include "frame_v2.hpp"
#include "ofdm/carrier_motion.hpp"
#include "waveform_selection.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace ultra {
namespace protocol {

LatentRateCandidateGeometry latentRateCandidateGeometry(bool narrow, Modulation mod, CodeRate rate,
                                                        bool force_full_group_start) {
    LatentRateCandidateGeometry out;
    out.force_full_group_start = force_full_group_start;
    if (narrow) {
        // A narrowband burst, priced from the same timing its ARQ timeout is built on: every burst
        // carries the chirp anchor and the descriptor, then the window's 4-codeword frames; the
        // round adds the tone ACK, the receiver's SACK hold and the turnaround (the wideband median
        // non-data time plus the hold). A rung switch costs no extra anchor: every burst has one.
        out.force_full_group_start = false;
        out.cw_count = connection_policy::receiverRateCommandCandidateCWCount(
            mod, rate, WaveformMode::OFDM_NARROW);
        const size_t arq_payload = v2::ofdmSessionPayloadCapacity(rate, out.cw_count);
        if (arq_payload <= FileTransferController::FILE_DATA_OVERHEAD) {
            return out;
        }
        const auto timing = connection_policy::narrowOFDMFrameTiming(mod, rate, out.cw_count);
        out.frames_per_cycle = connection_policy::narrowOFDMBurstFrames(out.cw_count);
        out.burst_airtime_ms = connection_policy::kNarrowOFDMFullAnchorExtraMs + timing.ack_ms +
                               timing.data_ms * static_cast<uint32_t>(out.frames_per_cycle);
        constexpr uint32_t kMedianNonDataCycleMs = 1790;
        out.value = {
            static_cast<float>(arq_payload - FileTransferController::FILE_DATA_OVERHEAD),
            static_cast<int>(out.frames_per_cycle),
            static_cast<float>(out.burst_airtime_ms + kMedianNonDataCycleMs +
                               connection_policy::kToneBurstReceiverSackHoldMs) /
                1000.0f,
        };
        return out;
    }
    out.cw_count = connection_policy::receiverRateCommandCandidateCWCount(
        mod, rate, WaveformMode::OFDM_CHIRP);

    const size_t arq_payload = v2::ofdmSessionPayloadCapacity(
        rate, out.cw_count);
    if (arq_payload <= FileTransferController::FILE_DATA_OVERHEAD) {
        return out;
    }
    const size_t candidate_window = connection_policy::ofdmWindowSize(mod, rate);
    // The sender's clean-ACK streak is private state.  In particular, a receiver
    // may decode the same clean group repeatedly while every ACK is lost, so its
    // local clean-group count is not a lower bound on the sender's count.  Price
    // the guaranteed base ceiling; the sender remains free to exploit its own
    // delivery-proven escalation when it has actually heard enough clean ACKs.
    const uint32_t candidate_ceiling = connection_policy::burstAirtimeCeilingMs(
        mod, rate, /*sender_clean_group_streak=*/0);
    out.frames_per_cycle = connection_policy::wideOFDMBurstFrameBudget(
        mod, rate, out.cw_count, candidate_window, candidate_ceiling,
        force_full_group_start
            ? connection_policy::kWideOFDMFullAnchorExtraMs
            : 0u);
    out.burst_airtime_ms = connection_policy::wideOFDMBurstAirtimeMs(
        mod, rate, out.frames_per_cycle, out.cw_count);
    if (force_full_group_start && out.frames_per_cycle > 1) {
        out.burst_airtime_ms += connection_policy::kWideOFDMFullAnchorExtraMs;
    }

    constexpr uint32_t kMedianNonDataCycleMs = 1790;
    out.value = {
        static_cast<float>(arq_payload - FileTransferController::FILE_DATA_OVERHEAD),
        static_cast<int>(out.frames_per_cycle),
        static_cast<float>(out.burst_airtime_ms + kMedianNonDataCycleMs) / 1000.0f,
    };
    return out;
}

bool rateSwitchCarriesAnchor(bool narrow, uint8_t target_rung) {
    if (!narrow) return false;
    // The 500 Hz light group start is lost cold at AWGN 0 dB and acquired at 3 dB (500 Hz IF
    // filter): the floor of cold acquisition on the 2048/21 grid, on the same in-band scale as the
    // narrowband latent table.
    constexpr float kNarrowColdAcquisitionFloorDb = 3.0f;
    return target_rung != kRungIdxNone && latentNarrowThetaForRung(target_rung) < kNarrowColdAcquisitionFloorDb;
}

void OfdmRateAuthority::failClosedStartupProbe(uint8_t cur, OfdmRateShared& sh, const char* origin) {
    if (!sh.probe_waiting) return;

    sh.probe_waiting = false;
    sh.probe_spent = true;
    sh.probe_clean_groups = 0;
    sh.probe_pending_base_groups = 0;
    sh.probe_rollback_pending = true;
    sh.probe_failed = true;

    sh.cmd =
        (cur != kRungIdxNone && cur < kRungIdxQpskR12)
            ? cur
            : kRungIdxQpskR12;
    LOG_MODEM(WARN,
              "Connection: LATENT startup probe fail-closed (%s) — command idx %u; "
              "hold through one trusted clean base group",
              origin ? origin : "unknown physical outcome", sh.cmd);
}

float OfdmRateAuthority::evmPredictedGoodput(const LatentRateController::RungGeometryTable& geometry,
                                             uint8_t rung) const {
    if (rung >= kRungIdxCount || !geometry[rung].valid()) return 0.0f;
    const float p =
        std::min(evm_.successProb(rung), LatentRateController::kCapProb);
    return geometry[rung].useful_bytes_per_frame *
           static_cast<float>(geometry[rung].frames_per_cycle) * p / geometry[rung].cycle_s;
}

void OfdmRateAuthority::decide(const OfdmRateObservation& obs, const OfdmRateSession& s,
                               OfdmRateShared& sh) {
    const uint8_t cur = s.cur;

    // QSO-scoped clean-delivery evidence, shared by burst-ceiling prediction and the latent
    // selector.
    if (obs.all_ok) ++clean_streak_;
    else clean_streak_ = 0;

    // ── LATENT-STATE PATH (the rung selector)
    //
    // Consumes NO SNR ESTIMATE. It fits a latent operating point from OUTCOMES (frames
    // SACKed per group) against a link model measured directly as FER-vs-SNR
    // (docs/FADING_ANCHOR_MEASUREMENT_2026_07_26.md §1), so every group updates the
    // predicted success of ALL rungs at once and the evidence survives a rung change.
    //
    // THE POINT OF THE SHAPE: with P_r = f(x - theta_r) and x fitted from outcomes, adding a
    // constant to every theta_r is absorbed by x. COMMON-MODE CALIBRATION ERROR CANCELS
    // EXACTLY, so this path needs no SNR calibration shim: no SNR is read, so no estimator
    // offset can influence the decision.
    //
    // No dwell, no ratchet, no penalty array, no crater trigger: stability belongs in the
    // estimator and not in the actuator.
    const auto now_tp = obs.now;
    float group_s = 10.0f;
    if (goodput_last_verdict_valid_) {
        const auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               now_tp - goodput_last_verdict_).count();
        if (dt_ms > 1000 && dt_ms < 60000) group_s = static_cast<float>(dt_ms) / 1000.0f;
    }
    goodput_last_verdict_ = now_tp;
    goodput_last_verdict_valid_ = true;

    if (!latent_.havePrior()) {
        // Seed from the connect-time pick expressed as a LADDER POSITION, not as an SNR:
        // use the theta of the automatic pick BEFORE the conservative first-group
        // cap.  The cap is an acquisition-safety probe, not evidence that the link
        // lives at R1/2.  Forced modes replace this bootstrap at the handshake sites.
        // This keeps even the prior free of the calibration chain while avoiding an
        // artificial multi-group slow-start after a clean probe.
        const uint8_t seed_rung =
            sh.bootstrap_rung != kRungIdxNone
                ? sh.bootstrap_rung
                : cur;
        // A 500 Hz session fits its posterior against the narrowband link model: the
        // wideband table's rung spacing and slope are measured where a fade takes part of
        // 59 carriers, and a 500 Hz channel fades flat.
        const bool narrow_link = s.narrow;
        latent_.setLinkGeometry(narrow_link ? LatentLinkGeometry::Narrowband
                                                : LatentLinkGeometry::Wideband);
        evm_.setFlatFadingLink(narrow_link);
        latent_.seedPrior(latent_.seedXFor(seed_rung), 3.0f);
        sh.bootstrap_rung = kRungIdxNone;
    }

    // Consume the descriptor's REAL group geometry. Production dynamically switches
    // between five- and eight-frame turns (and emits shorter file tails); reducing 6/8
    // to round(0.75*5)=4/5 changes both the posterior and the predicted cycle economics.
    // Anchored-no-descriptor backstops have no obs.group_size and retain the conservative
    // five-frame fallback.
    const int M = obs.group_size > 0 ? static_cast<int>(obs.group_size) : 5;
    const int k = obs.group_size > 0
                      ? std::clamp(static_cast<int>(obs.delivered_frames), 0, M)
                      : (obs.all_ok ? M : 0);
    constexpr int kStartupMinTrustedGroupFrames = 4;
    const bool geometry_known = obs.geometry_proven && obs.group_size > 0;
    const bool trusted_group =
        geometry_known && obs.group_size >= kStartupMinTrustedGroupFrames;
    const bool exact_clean_group = trusted_group && obs.all_ok && k == M;
    const bool fail_unknown_probe = sh.probe_waiting && !trusted_group;
    if (fail_unknown_probe) {
        // Do this BEFORE any posterior update or ACK emission.  A descriptorless
        // callback may carry a plausible stale k/M; it is neither success nor failure
        // evidence for the one-shot probe and must not leave the standing UP command.
        failClosedStartupProbe(cur, sh, "group geometry not wire-proven");
    }
    // Never fabricate a denominator from stale fallback geometry.  Proven short
    // physical tails remain valid general posterior evidence, but cannot qualify
    // the startup probe's two full-group gate.
    if (geometry_known) {
        latent_.observe(cur, k, M);
        // This group's frames join the effective-SNR window (and calibrate its margin against what
        // they delivered). Consumed once per group.
        evm_.observeGroup(cur, obs.frame_evm_db, k, M, obs.frame_carriers);
    }
    // This group's worst within-frame variation joins the steadiness record (any unmeasured frame
    // makes the group's entry -1: it proves nothing).
    if (geometry_known) {
        // Each frame's within-frame channel motion: sqrt of its normalized lag-1 autocovariance of
        // the pilot magnitudes (white impairments contribute nothing; NaN: unmeasured).
        float worst = obs.frame_tcv.empty() ? -1.0f : 0.0f;
        for (const float ac : obs.frame_tcv) {
            const float motion = std::isfinite(ac) ? ofdm::CarrierMotionAccumulator::motion(ac) : -1.0f;
            if (motion < 0.0f) { worst = -1.0f; break; }
            worst = std::max(worst, motion);
        }
        recent_group_max_tcv_[recent_group_tcv_count_ % recent_group_max_tcv_.size()] = worst;
        ++recent_group_tcv_count_;
        if (s.narrow) {
            LOG_MODEM(INFO, "Connection: group within-frame variation %.3f (bound %.3f)", worst,
                      connection_policy::steadyMaxTemporalCv());
        }
    }
    // Forget at the rate the ionosphere actually moves. THE ONE FREE PARAMETER; see the
    // header. Too small freezes the controller and looks perfect on OTASim (stationary
    // Watterson, no ITV) while failing on the rig.
    constexpr float kRelaxDb = 0.35f;
    if (geometry_known) {
        latent_.relax(kRelaxDb);
    }

    // Code-faithful bulk-transfer geometry: compressing airtime by 1/eta AND multiplying
    // value by eta would reward dense rungs twice, and modulation-aware CW normalisation
    // (QPSK=8, 8PSK=12, 16QAM=16) makes the active rungs nearly equal-duration frames.
    // Build useful file bytes and burst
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
        const bool force_full_group_start = r != cur && rateSwitchCarriesAnchor(s.narrow, r);
        const auto physical = latentRateCandidateGeometry(s.narrow, 
            candidate.mod, candidate.rate, force_full_group_start);
        candidate_cw[r] = physical.cw_count;
        candidate_full_anchor[r] = physical.force_full_group_start;
        geometry[r] = physical.value;
    }
    const uint8_t latent_ceiling = latentConfiguredRungCeiling();
    const auto best = latent_.best(geometry, latent_ceiling);
    // EFFECTIVE-SNR DECISION (evm_rate_selector.hpp, CLIMB): when the window holds enough
    // measured frames, every rung's counterfactual success on them, priced on the same
    // geometry, may lift the latent pick, hold a climb that does not pay, veto a dead rung or
    // demote a hold that does not pay. The latent posterior keeps learning and remains the
    // fallback.
    bool evm_decided = false;
    LatentRateController::Pick evm_pick;
    if (evm_.ready()) {
        // CLIMB: lift the latent pick only to a rung the recent frames say decodes as
        // reliably as the controller ever credits any rung.
        const uint8_t latent_rung = best.rung != kRungIdxNone ? best.rung : cur;
        // One group is one fade realization: until the window holds two, climb at most
        // to the next enabled rung (EvmRateSelector::kMinGroupsForMultiRungClimb).
        uint8_t climb_ceiling = latent_ceiling;
        if (!evm_.multiRungClimbReady()) {
            const uint8_t next_up = snapRungIndexUpToEnabled(std::max(cur, latent_rung));
            if (next_up != kRungIdxNone &&
                (climb_ceiling == kRungIdxNone || next_up < climb_ceiling)) {
                climb_ceiling = next_up;
            }
        }
        const uint8_t up = evm_.bestReliable(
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
        } else if (latent_rung != kRungIdxNone && evm_.demotionReady() &&
                   evm_.successProb(latent_rung) <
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
            const uint8_t down = evm_.bestReliable(
                geometry, below, LatentRateController::kDeadProb);
            evm_pick.rung = down != kRungIdxNone ? down : kRungIdxQpskR14;
            evm_pick.goodput = geometry[evm_pick.rung].valid()
                ? geometry[evm_pick.rung].useful_bytes_per_frame *
                      static_cast<float>(geometry[evm_pick.rung].frames_per_cycle) *
                      std::min(evm_.successProb(evm_pick.rung),
                               LatentRateController::kCapProb) /
                      geometry[evm_pick.rung].cycle_s
                : 0.0f;
            evm_decided = evm_pick.rung < latent_rung;
            if (!evm_decided) evm_pick = {};
        } else if (latent_rung != kRungIdxNone && latent_rung > kRungIdxQpskR14 &&
                   latent_rung < kRungIdxCount && geometry[latent_rung].valid() &&
                   evm_.demotionReady()) {
            // HOLD MUST PAY (BUG-LATENT-CRATER-ONE-RUNG), the climb-must-pay
            // rule's mirror. A 0/M crater moves the posterior about one rung (its
            // likelihood is flat far below theta), so after a sudden drop it would hold
            // a rung the window's frames measure as bad but not dead, until the sender's
            // escape much later.
            // The same metric that holds an upward move delivering less moves down when a
            // lower rung is predicted to deliver more (long-run rate, dead rungs excluded),
            // so the two rules cannot flap against each other.
            const uint8_t lower = evm_.demoteIfLowerPays(geometry, latent_rung);
            if (lower != kRungIdxNone) {
                evm_pick.rung = lower;
                evm_pick.goodput = evmPredictedGoodput(geometry, lower);
                evm_decided = true;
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
    // little, so after ONE clean R1/4 group its argmax would command QPSK R2/3 at AWGN 0 and -3 dB,
    // where the group's own frames rate R2/3 at 58 % and 8 %: the switch's full-anchor group is lost,
    // no frame decodes again, nothing steps down and the link dies (500 Hz IF filter, 2 KB). Until
    // the EVM window decides, an upward command goes no higher than the rung those frames already
    // rate as reliable as the controller credits any rung (the EVM climb's own rule, one rung at a
    // time until two groups); with no frames, the incumbent holds. Wideband keeps its startup path.
    if (s.narrow && !evm_decided && cur != kRungIdxNone &&
        cur < kRungIdxCount && lat_cmd > cur) {
        uint8_t ceiling = lat_cmd;
        if (!evm_.multiRungClimbReady()) {
            const uint8_t next_up = snapRungIndexUpToEnabled(cur);  // first enabled rung above
            if (next_up != kRungIdxNone && next_up < ceiling) ceiling = next_up;
        }
        uint8_t allowed = cur;
        if (evm_.frames() > 0) {
            const uint8_t up =
                evm_.bestReliable(geometry, ceiling, LatentRateController::kCapProb);
            if (up != kRungIdxNone && up > cur) allowed = up;
        }
        if (allowed < lat_cmd) {
            LOG_MODEM(INFO,
                      "Connection: 500 Hz climb idx %u -> %u held at %u: the window's %zu frames "
                      "rate it %.2f (reliable >= %.2f)",
                      static_cast<unsigned>(cur), static_cast<unsigned>(lat_cmd),
                      static_cast<unsigned>(allowed), evm_.frames(),
                      evm_.frames() > 0 ? evm_.successProb(lat_cmd) : -1.0f,
                      LatentRateController::kCapProb);
            lat_cmd = allowed;
        }
    }
    if (s.narrow && !sh.probe_waiting &&
        !sh.probe_rollback_pending) {
        // The one-shot startup probe exists because a clean R1/2 cannot reveal its margin to an
        // outcome-only estimator; a 500 Hz climb reads that margin from the frames (above).
        sh.probe_spent = true;
    }
    if (sh.probe_failed && lat_cmd > kRungIdxQpskR12) {
        // A failed/unknown one-shot establishes a QSO-scoped safety ceiling.  The
        // posterior may recover after clean base groups, but it may not silently
        // recreate the exploration that was promised to happen only once.
        lat_cmd = kRungIdxQpskR12;
    }

    if (evm_decided && !sh.probe_waiting &&
        !sh.probe_rollback_pending) {
        // The one-shot probe exists only because a clean R1/2 cannot reveal its margin to
        // an outcome-only estimator. The effective-SNR window sees that margin directly.
        sh.probe_spent = true;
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
        latent_.successProbFor(best.x_used, startup_target);
    const char* startup_note = "";

    const bool automatic_rate_allowed =
        s.probe_allowed && s.rate_adaptation_active &&
        latentStartupProbeAllowedByOperator();
    if (!automatic_rate_allowed) {
        // Config-forced CONNECT profiles and live force/lock knobs freeze the WHOLE
        // latent actuator.  Merely suppressing the special probe still let the normal
        // argmax escape an operator's fixed-rung measurement on a later verdict.
        lat_cmd = cur;
        sh.probe_spent = true;
        sh.probe_waiting = false;
        sh.probe_clean_groups = 0;
        sh.probe_pending_base_groups = 0;
        sh.probe_rollback_pending = false;
        sh.probe_failed = false;
        startup_note = " operator-rate-pin";
    } else if (sh.probe_rollback_pending) {
        // Re-carry the rollback until the sender's descriptor proves it adopted a
        // base-or-lower rung, then keep that rung for one trusted clean group.  This
        // prevents the posterior update from the failed probe undoing the rollback on
        // the very next ACK.
        const uint8_t rollback =
            (cur != kRungIdxNone && cur < startup_base) ? cur : startup_base;
        lat_cmd = rollback;
        if (cur <= startup_base && exact_clean_group) {
            sh.probe_rollback_pending = false;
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
        lat_cmd = (sh.cmd != kRungIdxNone &&
                   snapRungIndexDownToEnabled(sh.cmd) == sh.cmd)
                      ? sh.cmd
                      : cur;
        sh.probe_clean_groups = 0;
        startup_note = " geometry-unproven-hold";
    } else if (sh.probe_waiting) {
        if (cur == startup_target) {
            // This is the one physical probe group.  A clean result is direct
            // evidence that R2/3 works, so retain it for the next group while the
            // posterior catches up.  Anything else reverts immediately to R1/2.
            if (exact_clean_group) {
                sh.probe_waiting = false;
                sh.probe_spent = true;
                sh.probe_pending_base_groups = 0;
                lat_cmd = startup_target;
                startup_note = " startup-probe-pass";
            } else {
                failClosedStartupProbe(cur, sh, 
                    trusted_group ? "probe group imperfect" : "probe result unknown");
                lat_cmd = startup_base;
                startup_note = " startup-probe-rollback";
            }
        } else if (cur == startup_base && exact_clean_group) {
            // The absolute command may need ACK diversity before the sender adopts it.
            // Clean intervening base-rung groups are not extra probes: keep requesting
            // the same target until its descriptor arrives.
            ++sh.probe_pending_base_groups;
            if (sh.probe_pending_base_groups <=
                    kStartupMaxPendingBaseGroups) {
                lat_cmd = startup_target;
                startup_note = " startup-probe-pending";
            } else {
                failClosedStartupProbe(cur, sh, "target descriptor not adopted");
                lat_cmd = startup_base;
                startup_note = " startup-probe-expired";
            }
        } else {
            // Adoption did not occur and the intervening evidence is imperfect or has
            // no trusted geometry.  Cancel without ever risking the higher rung.
            failClosedStartupProbe(cur, sh, 
                trusted_group ? "unexpected rung before adoption"
                              : "pre-adoption result unknown");
            lat_cmd = (cur != kRungIdxNone && cur < startup_base)
                ? cur
                : startup_base;
            startup_note = " startup-probe-rollback";
        }
    } else if (!sh.probe_spent) {
        if (cur != startup_base ||
            latent_.observations() > kStartupArmObservationLimit) {
            // This is a startup-only escape from R1/2 identifiability, not a general
            // periodic probe.  Once the normal selector moves, or four verdicts pass,
            // it is permanently out of the decision path for this QSO.
            sh.probe_spent = true;
            sh.probe_clean_groups = 0;
        } else {
            sh.probe_clean_groups = exact_clean_group
                ? sh.probe_clean_groups + 1
                : 0;
            if (sh.probe_clean_groups >=
                    kStartupCleanGroupsRequired) {
                // Never override a natural upward argmax, and never probe a target the
                // model itself declares dead.  The clean-pair is the exploration
                // evidence; these gates prevent blind forcing.
                if (lat_cmd != startup_base) {
                    sh.probe_spent = true;
                } else if (target_enabled &&
                           target_p_at_decision >=
                               LatentRateController::kDeadProb) {
                    sh.probe_waiting = true;
                    sh.probe_pending_base_groups = 0;
                    lat_cmd = startup_target;
                    startup_note = " startup-probe-start";
                } else {
                    sh.probe_spent = true;
                }
            }
        }
    }
    // Narrowband: the latent and EVM thresholds were measured on the wideband
    // geometry; on 2048/21 every rung above kNarrowCoherentLadder's top (8PSK R2/3) fails its
    // measure_ack_fer run, and an uncapped AWGN 20 dB session commands 64QAM R3/4 and loses its groups.
    static_assert(kRungIdxQam8R23 == 5, "narrowRungCap's default names 8PSK R2/3 by index");
    // Climb-only on a flat-fading link: down only off a dead rung (connection_policy::
    // flatFadingRungCommand). Applied BEFORE the cap, so a closing ceiling still brings a dense rung
    // down when the channel stops holding still.
    if (evm_.flatFadingLink() && cur < kRungIdxCount) {
        const bool incumbent_dead = evm_.ready() && evm_.demotionReady() &&
                                    evm_.successProb(cur) <
                                        LatentRateController::kDeadProb;
        const uint8_t held = connection_policy::flatFadingRungCommand(cur, lat_cmd, incumbent_dead);
        if (held != lat_cmd) {
            LOG_MODEM(INFO,
                      "Connection: flat-fading link holds idx %u (command %u, incumbent P %.2f "
                      "not dead)",
                      static_cast<unsigned>(cur), static_cast<unsigned>(lat_cmd),
                      evm_.ready() ? evm_.successProb(cur) : -1.0f);
            lat_cmd = held;
        }
    }
    if (s.narrow && lat_cmd != kRungIdxNone) {
        // The ceiling opens above 8PSK R2/3 only on a channel that holds still: the incumbent
        // constellation's frames steady over three groups and the last two groups clean.
        bool within_frame_steady = recent_group_tcv_count_ >= recent_group_max_tcv_.size();
        for (const float v : recent_group_max_tcv_) {
            within_frame_steady = within_frame_steady && connection_policy::withinFrameSteady(v);
        }
        const bool steady =
            clean_streak_ >= 2 && within_frame_steady &&
            evm_.steadyChannel(
                connection_policy::steadyEvmSpreadBoundDb(s.data_mod, s.data_frame_cw),
                /*min_groups=*/3);
        sh.steady = steady;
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
    sh.cmd = lat_cmd;
    char evm_buf[160];
    std::snprintf(evm_buf, sizeof(evm_buf),
                  " EVM-RATE%s n=%zu m=%+.1f P[Q12 %.2f Q23 %.2f Q34 %.2f 8P23 %.2f "
                  "16Q23 %.2f]",
                  evm_decided ? "" : (evm_.ready() ? "(latent)" : "(not ready)"),
                  evm_.frames(),
                  evm_.marginDb(),
                  evm_.successProb(kRungIdxQpskR12),
                  evm_.successProb(kRungIdxQpskR23),
                  evm_.successProb(kRungIdxQpskR34),
                  evm_.successProb(kRungIdxQam8R23),
                  evm_.successProb(kRungIdxQam16R23));
    const std::string evm_note = evm_buf;
    LOG_MODEM(INFO,
              "Connection: LATENT-RATE idx %u -> %u  x_p25=%.1f mean=%.1f sd=%.1f "
              "obs=%d  k=%d/%d  group=%.1fs  candidate_CW=%d "
              "candidate_N=%d candidate_FULL=%d  "
              "predicted=%.0fB/s%s%s  "
              "(NO SNR CONSUMED)",
              cur, lat_cmd, best.x_used, latent_.posteriorMean(),
              latent_.spreadDb(), latent_.observations(), k, M, group_s,
              candidate_cw[lat_cmd],
              geometry[lat_cmd].frames_per_cycle,
              candidate_full_anchor[lat_cmd] ? 1 : 0,
              evm_decided ? evm_pick.goodput : best.goodput,
              startup_note, evm_note.c_str());
}

}  // namespace protocol
}  // namespace ultra
