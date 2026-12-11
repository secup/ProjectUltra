#pragma once
// OfdmRateAuthority: the receiver's OFDM rung decision, one group at a time (L7 slice 7, step D2;
// docs/L7_SHADOW_MODE_DESIGN.md, docs/L7_RATE_CONTROL_DESIGN.md §2). Extracted on 2026-12-10 from
// Connection::updateRxAuthorityCommand with its behaviour unchanged (CTest L7Decisions_* and the
// engine-trace fixtures replay record for record): the latent controller, the EVM selector's climb /
// veto / demote, the startup probe, the 500 Hz climb and ceiling, the flat-fading hold.
//
// What it decides on, and nothing else:
//   OfdmRateObservation  the group as the receiver saw it: outcome (k of M, the mask's all_ok,
//                        geometry proven), the frames' decoding SNR in today's form (EVM dB and
//                        per-carrier readings), their within-frame motion, the time.
//   OfdmRateSession      the session facts the decision reads (current rung, bandwidth, operator pins).
// The candidate rungs' priced geometry is a function of the bandwidth and the rung
// (latentRateCandidateGeometry, below): no Connection is needed to decide.
//   OfdmRateShared       the state Connection's other code also reads or resets (the command, the
//                        steady flag, the latent seed rung, the startup probe). It moves into the
//                        authority once those readers move (the ACK composer, slice 8).
// It reads no channel SNR: this path is outcome- and EVM-driven ("NO SNR CONSUMED"). A channel-SNR
// field joins the observation beside the EVMs when the one-scale SNR rework lands.

#include "evm_rate_selector.hpp"
#include "latent_rate_controller.hpp"
#include "ultra/types.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra {
namespace protocol {

// Exact counterfactual wire tuple used by the outcome-fitted rate selector: the
// candidate rung's CW count, frame budget and airtime alongside the scored value.
struct LatentRateCandidateGeometry {
    LatentRateController::RungGeometry value;
    int cw_count = 0;
    size_t frames_per_cycle = 0;
    uint32_t burst_airtime_ms = 0;
    bool force_full_group_start = false;
};

struct OfdmRateObservation {
    bool all_ok = false;
    uint8_t delivered_frames = 0;
    uint8_t group_size = 0;       // 0: unknown (an anchored burst with no group)
    bool geometry_proven = false;
    // Decoding SNR, today's form: each frame's decision-directed EVM SNR and per-carrier readings.
    const std::vector<float>& frame_evm_db;
    const std::vector<FrameCarrierReadings>& frame_carriers;
    // Each frame's normalized lag-1 autocovariance of its pilot magnitudes (NaN: unmeasured).
    const std::vector<float>& frame_tcv;
    std::chrono::steady_clock::time_point now;
};

struct OfdmRateSession {
    uint8_t cur = 0;               // the session's rung index now
    bool narrow = false;           // a 500 Hz session
    Modulation data_mod = Modulation::AUTO;
    int data_frame_cw = 0;
    bool rate_adaptation_active = false;
    bool probe_allowed = false;    // the startup probe is allowed this connection
};

// A candidate rung's priced geometry (CW, frames per cycle, airtime) on this bandwidth: what the
// latent controller and the EVM selector score each rung on. A function of the bandwidth and the rung
// only (Connection::latentRateCandidateGeometryFor delegates here).
LatentRateCandidateGeometry latentRateCandidateGeometry(bool narrow, Modulation mod, CodeRate rate,
                                                        bool force_full_group_start);
// Whether a switch to target_rung carries a full anchor: only a 500 Hz switch to a rung below the
// cold-acquisition floor (Connection::rateSwitchCarriesAnchor delegates here).
bool rateSwitchCarriesAnchor(bool narrow, uint8_t target_rung);

struct OfdmRateShared {
    uint8_t& cmd;
    bool& steady;
    uint8_t& bootstrap_rung;
    bool& probe_waiting;
    bool& probe_spent;
    int& probe_clean_groups;
    int& probe_pending_base_groups;
    bool& probe_rollback_pending;
    bool& probe_failed;
};

class OfdmRateAuthority {
public:
    // One group: sets sh.cmd (and the shared startup-probe / steady state).
    void decide(const OfdmRateObservation& obs, const OfdmRateSession& s, OfdmRateShared& sh);

    // The one-shot startup probe's fail-closed: command the base rung (or the current one below it)
    // and hold through one trusted clean base group.
    static void failClosedStartupProbe(uint8_t cur, OfdmRateShared& sh, const char* origin);

    // Delivered useful bytes/s the EVM window predicts for rung r.
    float evmPredictedGoodput(const LatentRateController::RungGeometryTable& geometry,
                              uint8_t rung) const;

    LatentRateController& latent() { return latent_; }
    const LatentRateController& latent() const { return latent_; }
    EvmRateSelector& evmSelector() { return evm_; }
    const EvmRateSelector& evmSelector() const { return evm_; }
    int& cleanStreak() { return clean_streak_; }
    void resetRecentGroupTcv() {
        recent_group_max_tcv_ = {{-1.0f, -1.0f, -1.0f}};
        recent_group_tcv_count_ = 0;
    }
    bool verdictClockValid() const { return goodput_last_verdict_valid_; }
    void resetVerdictClock() {
        goodput_last_verdict_ = {};
        goodput_last_verdict_valid_ = false;
    }

private:
    LatentRateController latent_;
    EvmRateSelector evm_;
    int clean_streak_ = 0;
    std::array<float, 3> recent_group_max_tcv_{{-1.0f, -1.0f, -1.0f}};
    size_t recent_group_tcv_count_ = 0;
    std::chrono::steady_clock::time_point goodput_last_verdict_{};
    bool goodput_last_verdict_valid_ = false;
};

}  // namespace protocol
}  // namespace ultra
