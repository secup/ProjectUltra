#pragma once

// connection_policy_connect_snr.hpp - connect-SNR pool, reading scales, selection SNR basis.

#include "frame_v2.hpp"
#include "waveform_selection.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {
namespace connection_policy {

// ═══════ OFDM LEGACY ANCHOR SCALE (RETIRE after anchor re-measure) ═══════
// The OFDM in-band SNR estimator reads the honest in-band S:N (the geometric
// conversion is per_carrier + 10log10(2*Ncar/N); the LS |h|^2 estimation-noise
// inflation is removed at the source, channel_equalizer_lts.cpp). Three consumers
// are still tuned against the older, inflated scale: the coherent-ladder rung
// anchors, the EESM gamma anchoring, and the tone-ACK staircase edges. Until those
// are re-measured on the honest scale they consume reading + this offset. Grep for
// this constant to find every compatibility site; delete them together.
//
// 8.70 dB is the measured gap between the old-scale and honest-scale per-ACK
// ofdm_broadband medians on the rig bench (MPG@20): the structural conversion error
// (2.758 dB) plus guard-bin noise under-read on band-limited noise and the fading/LS
// optimism. With only +2.758 the rate authority sat 1-2 rungs low. It is a
// BENCH-MEASURED value (the guard-bin component depends on the noise shape); on
// OTASim's white noise it over-boosts the authority, accepted until the anchor
// re-measure (docs/SNR_CALIBRATION_HANDOFF_2026_07_08.md §3) replaces it.
inline constexpr float kOfdmLegacyAnchorScaleOffsetDb = 8.70f;

// An MC-DPSK reading's offset from the channel SNR on the production TX path: the DPSK frame (8-carrier
// sum, h = 6 control clip / h = 0 data clip) averages this far under the transmitter's peak relative to a
// full-peak tone (GUI gate, --tx-model hardware: the DBPSK CONNECT read -5.3/-5.4 dB at a 0 dB
// channel and 14.2 at 20 dB; the gate's level log put its payload 5.45 dB under the noise reference).
// 16-FSK readings are reported on the same scale (kMfskOverDbpskReadingDb). Whatever is measured on the
// channel scale (a crossover, the tone ACK's edges) maps to readings through it.
inline constexpr float kMcDpskReadingBelowChannelDb = 5.4f;

// ═══════════ Connect-SNR pool (BUG-CONNECT-SNR-VARIANCE) ═══════════
// A single reading is a SINGLE fade realization (rig MPG@20: per-connect readings
// 3.9-17.9 dB, sigma 3.15; a lone trough reading can mis-pick a ~20x slower rung, and a
// last-write-wins value can be stale by the time it goes on the wire). The entry pick and
// the MODE_CHANGE wire byte therefore read a pool of the last few QUALIFYING readings,
// aggregated as a decorrelation-clustered dB-domain MEAN:
//   - dB-mean, NOT linear mean (Jensen: E_linear >= E_dB — a linear mean systematically
//     exceeds the population the +5 kConnectSnrFadeBasisDb below was calibrated against,
//     i.e. it would double-count optimism), and NOT max (order statistics: E[max of N]
//     grows ~sigma*sqrt(2 ln N) above the mean — an N-dependent bias the fixed basis
//     cannot absorb; the one legitimate lower-bound argument already lives in the
//     Moderate saturation bound in connectSelectionSnrDb).
//   - Readings closer than Tc apart are ONE fade sample (Clarke/Jakes: the channel has
//     not decorrelated) — they merge into one cluster (dB-average) before the mean;
//     N_eff = cluster count. Tc derives from the same no-magic-constants chain as the
//     retx trough pacing: retxTroughDopplerHz -> coherenceTimeMsForDoppler (measured
//     Doppler when the coherence verdict is valid, else the ITU-R design Doppler of the
//     coherence-adjusted fading class). AWGN class => Tc = UINT32_MAX => everything
//     clusters to one sample, whose dB-mean is exactly the right stationary estimate.
// POPULATION CONTRACT (enforced HERE so it is unit-testable and cannot be bypassed):
//   - MCDPSK_IN_BAND readings enter ONLY when data_aided (the whole-frame fade-AVERAGED
//     estimate). The training snapshot is a single ~170 ms fade state with a documented
//     fade-crest over-read on Moderate — a DIFFERENT calibration basis; it must never
//     launder into the aggregate (or through it into the saturation bound).
//   - OFDM_BROADBAND readings enter tagged, and serve ONLY the wire-freshness fix
//     (handshake_only=false aggregations); the ENTRY pick filters them out.
//   - Everything else (IDLE_IN_BAND, SYNC_QUALITY, ...) is rejected.
// AGING: age_ms is advanced from Connection::tick(elapsed_ms) — modem-time, never
// Date/wall-clock (CPU-paced sims and the rig then share one clock basis).
struct ConnectSnrReading {
    float snr_db = 0.0f;
    // Fading index observed WITH this SNR reading (setChannelQuality feeds both from
    // the same decoded frame); NAN = absent (setMeasuredSNR-only feeds carry no fading).
    // Same single-realization scatter problem as the SNR (rig MPG@20 dial-Good,
    // docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md: single-frame fading 0.24-0.74,
    // sigma 0.129, straddling the Good/Moderate boundary — one reading above it
    // classifies a true-Good channel Moderate).
    float fading_index = NAN;
    // The frame's physical channel SNR (training-span power vs its burst-time noise, dB) when its
    // waveform measured one; NAN = absent. Lets a pick bound itself by the physical evidence of
    // the same frames it reads (Connection::sessionLadderPick), not by a ring over a whole spell.
    float physical_db = NAN;
    uint64_t age_ms = 0;     // advanced from Connection::tick elapsed_ms (modem-time)
    bool data_aided = false;
    SNRSource source = SNRSource::NONE;
};

class ConnectSnrPool {
public:
    static constexpr size_t kCapacity = 8;

    void clear() { count_ = 0; }
    size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }

    // Adds a reading iff it satisfies the population contract (see block comment).
    // Returns whether the reading entered the pool. Oldest reading drops at capacity.
    // fading_index: the fading observed with this reading (NAN/absent for
    // setMeasuredSNR-only feeds); it NEVER gates admission — the SNR population
    // contract decides, and the fading aggregate simply skips absent values.
    bool addReading(float snr_db, SNRSource source, bool data_aided,
                    float fading_index = NAN, float physical_db = NAN) {
        if (!std::isfinite(snr_db)) {
            return false;
        }
        const bool handshake_reading =
            (source == SNRSource::MCDPSK_IN_BAND) && data_aided;
        const bool wire_reading = (source == SNRSource::OFDM_BROADBAND);
        if (!handshake_reading && !wire_reading) {
            return false;
        }
        if (count_ == kCapacity) {
            for (size_t i = 1; i < kCapacity; ++i) {
                readings_[i - 1] = readings_[i];
            }
            --count_;
        }
        readings_[count_++] =
            ConnectSnrReading{snr_db, fading_index, physical_db, 0, data_aided, source};
        return true;
    }

    // Linear-power mean (the decoder ring's dial convention) of the physical SNRs carried by the
    // qualifying readings younger than max_age_ms; n_out = how many carried one (0: NAN).
    float physicalMeanDb(bool handshake_only, uint64_t max_age_ms, uint32_t& n_out) const {
        double lin = 0.0;
        n_out = 0;
        for (size_t i = 0; i < count_; ++i) {
            const ConnectSnrReading& r = readings_[i];
            if (handshake_only && !((r.source == SNRSource::MCDPSK_IN_BAND) && r.data_aided)) {
                continue;
            }
            if (r.age_ms > max_age_ms || !std::isfinite(r.physical_db)) {
                continue;
            }
            lin += std::pow(10.0, r.physical_db / 10.0);
            ++n_out;
        }
        return n_out > 0 ? static_cast<float>(10.0 * std::log10(lin / n_out)) : NAN;
    }

    // Ages every reading (call from Connection::tick with its elapsed_ms).
    void tick(uint64_t elapsed_ms) {
        for (size_t i = 0; i < count_; ++i) {
            const uint64_t age = readings_[i].age_ms;
            readings_[i].age_ms =
                (age > UINT64_MAX - elapsed_ms) ? UINT64_MAX : age + elapsed_ms;
        }
    }

    // Clustered dB-mean over qualifying readings; NAN when none qualify.
    //   tc_ms          readings < tc_ms apart merge into one cluster (one fade sample)
    //   handshake_only restrict to the entry-pick population (data-aided MCDPSK_IN_BAND)
    //   max_age_ms     freshness gate (UINT64_MAX = no gate; entry pick uses no gate —
    //                  the pool is cleared at connection boundaries so its horizon IS
    //                  the handshake scope; the wire embed gates at 3*Tc)
    float clusteredDbMeanDb(uint64_t tc_ms, bool handshake_only,
                            uint64_t max_age_ms) const {
        int clusters = 0;
        float fading = NAN;
        return aggregate(tc_ms, handshake_only, max_age_ms, clusters, fading);
    }

    // Clustered fading aggregate over the SAME qualifying readings / Tc clusters as
    // the SNR mean: per-cluster MEAN of the finite fading values, then the MEAN of
    // cluster means; NAN when no qualifying reading carries a fading value. MEAN,
    // not median: fading_index is a bounded [0,2] dispersion statistic — no heavy
    // tail for a median to guard against (unlike an unbounded linear-power SNR),
    // at N_eff=2 the median IS the mean, and at the N_eff=2-3 the handshake yields,
    // the mean uses all samples (lowest-variance unbiased estimate) while a median
    // discards all but the middle one. Readings without fading (setMeasuredSNR-only
    // feeds) still delimit clusters (decorrelation is a property of the CHANNEL
    // timeline, not of which fields a feed recorded) but contribute nothing here.
    float clusteredFadingIndex(uint64_t tc_ms, bool handshake_only,
                               uint64_t max_age_ms) const {
        int clusters = 0;
        float fading = NAN;
        (void)aggregate(tc_ms, handshake_only, max_age_ms, clusters, fading);
        return fading;
    }

    // Number of decorrelated clusters among qualifying readings (N_eff).
    int effectiveCount(uint64_t tc_ms, bool handshake_only,
                       uint64_t max_age_ms) const {
        int clusters = 0;
        float fading = NAN;
        (void)aggregate(tc_ms, handshake_only, max_age_ms, clusters, fading);
        return clusters;
    }

    uint64_t freshestAgeMs() const {
        return count_ > 0 ? readings_[count_ - 1].age_ms : UINT64_MAX;
    }

private:
    // One pass computes both aggregates over the SAME cluster partition: the SNR
    // clustered dB-mean (returned) and the clustered fading mean (fading_out; NAN
    // when no qualifying reading in any cluster carries a finite fading value).
    float aggregate(uint64_t tc_ms, bool handshake_only, uint64_t max_age_ms,
                    int& clusters_out, float& fading_out) const {
        double cluster_sum = 0.0;
        int cluster_n = 0;
        double cluster_fading_sum = 0.0;
        int cluster_fading_n = 0;
        double cluster_mean_sum = 0.0;
        int clusters = 0;
        double fading_cluster_mean_sum = 0.0;
        int fading_clusters = 0;
        uint64_t prev_age = 0;
        bool have_prev = false;
        const auto close_cluster = [&]() {
            if (cluster_n > 0) {
                cluster_mean_sum += cluster_sum / cluster_n;
                ++clusters;
            }
            if (cluster_fading_n > 0) {
                fading_cluster_mean_sum += cluster_fading_sum / cluster_fading_n;
                ++fading_clusters;
            }
        };
        for (size_t i = 0; i < count_; ++i) {  // stored oldest -> newest
            const ConnectSnrReading& r = readings_[i];
            if (handshake_only &&
                !((r.source == SNRSource::MCDPSK_IN_BAND) && r.data_aided)) {
                continue;
            }
            if (r.age_ms > max_age_ms) {
                continue;
            }
            // Ages are monotonically non-increasing oldest->newest, so the gap to the
            // previous qualifying reading is prev_age - r.age_ms.
            if (have_prev && (prev_age - r.age_ms) < tc_ms) {
                cluster_sum += r.snr_db;
                ++cluster_n;
            } else {
                close_cluster();
                cluster_sum = r.snr_db;
                cluster_n = 1;
                cluster_fading_sum = 0.0;
                cluster_fading_n = 0;
            }
            if (std::isfinite(r.fading_index)) {
                cluster_fading_sum += r.fading_index;
                ++cluster_fading_n;
            }
            prev_age = r.age_ms;
            have_prev = true;
        }
        close_cluster();
        clusters_out = clusters;
        fading_out = (fading_clusters > 0)
            ? static_cast<float>(fading_cluster_mean_sum / fading_clusters)
            : NAN;
        if (clusters == 0) {
            return NAN;
        }
        return static_cast<float>(cluster_mean_sum / clusters);
    }

    ConnectSnrReading readings_[kCapacity] = {};
    size_t count_ = 0;
};

// Wire stale sentinel: wire byte 0 = the SNR byte's floor (v2::kSnrByteFloorDb), which the receiver
// renders as "peer SNR n/a". Physically collision-free: no frame decodes at a true -20 dB effective SNR
// (the 16-FSK handshake's floor is ~-12 dB), so byte 0 is unreachable as a measurement. A sentinel
// above that floor would screen real readings as stale.
inline constexpr float kConnectSnrStaleSentinelDb = v2::kSnrByteFloorDb;

// ...but "unreachable as a measurement" justifies the ENCODING, not the CONSUMPTION.
// The sentinel is a finite float, so every numeric consumer accepts it silently:
// isfinite() passes, comparisons work, and it reads as a catastrophically bad channel
// (unscreened, it drove consecutive MODE_CHANGE demotions on a healthy link).
// Any DECISION input must be screened through this; only the wire may carry it.
inline bool isStaleSnrSentinel(float snr_db) {
    // Same 0.5 dB tolerance the GUI already uses for its "n/a" render (app.cpp),
    // so display and decision agree on what counts as "no measurement".
    return !std::isfinite(snr_db) ||
           snr_db <= kConnectSnrStaleSentinelDb + 0.5f;
}

// Pure decision selector (knob- and env-free so it is unit-testable, same pattern as
// the defer predicate below). The WIRE may carry "unknown"; a DECISION may not.
//
// Cost asymmetry sets the direction: mistaking a genuine -10 dB channel for "unknown"
// costs nothing — no rung is usable there and every floor is >= 5 dB — while mistaking
// "unknown" for -10 dB collapses a healthy link to the most conservative geometry.
// So at the encodable floor we err toward "no measurement" and keep the last real one.
inline float decisionSnrFromWire(float wire_db, float last_real_db) {
    return isStaleSnrSentinel(wire_db) ? last_real_db : wire_db;
}
// A fade-state estimate decorrelates in Tc (Clarke/Jakes A(Tc)=0.5); nothing newer
// than 3*Tc means the pool no longer describes the CURRENT link -> send the sentinel
// instead of a frozen number.
inline constexpr uint32_t kConnectWireSnrFreshTcMultiple = 3;

// The entry pick and the CONNECT_ACK wire byte use the connect-SNR pool's clustered dB-mean
// instead of the last-write-wins scalar. MODE_CHANGE embeds use the pool mean over readings
// younger than kConnectWireSnrFreshTcMultiple*Tc, else the stale sentinel (wire byte 0 = the
// receiver's "n/a" rendering) — so the sentinel is reachable: see decisionSnrFromWire() above
// for why it must never reach a decision.

// Connect-time SNR basis correction.
// The OFDM entry floors and coherent-ladder anchors are DIAL-calibrated (forced-rung
// sim sweeps at --snr-db = the AWGN-equivalent dial), but the connect-time reading
// compared against them (the ratiometric MC-DPSK SNR) is FADE-EFFECTIVE and
// INSTANT: on a fading channel it averages below the dial (Jensen penalty over
// a window << Tc) and swings with the fade phase run-to-run.
// Comparing effective-instant readings against dial thresholds double-penalizes — a
// single fade dip at CONNECT can drop a dial-20 channel to a reading below the Moderate
// entry floor and into MC-DPSK on a channel that carries ~1.5 kbps at QPSK R2/3. Align the
// bases: on any FADING channel the SELECTION comparison adds back the measured penalty. The
// reported/wire SNR stays raw (honest measurement); MC-DPSK-internal rung floors were
// themselves calibrated against this same ratiometric reading on the rig (already
// effective-basis). Cost asymmetry backs the sign: wrongly entering OFDM at
// true-effective ~10 still delivers ~450 bps (Good@10 R1/2), while wrongly falling to
// MC-DPSK costs 15-40x.
// Entry-time CLASSIFICATION shrinkage (docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md): a
// single CONNECT frame's fading index at TRUE Watterson Good measures sigma = 0.129 (N=48
// rig entries at a known dial), so a raw reading near the Good/Moderate boundary
// (kFadingGoodMax, the ML midpoint 0.76) is within 1 sigma of it. The boundary absorbs most
// of that band; this shrink is a small extra margin at ENTRY, where N_eff is small
// (BUG-MPG20-OVER-DEMOTE-R14). The misclassification costs are ASYMMETRIC:
// false-Moderate = minutes of low-rung crawl (climbs need clean-group streaks);
// false-Good = one bad group (~16 s) before the prompt demote. So shrink the
// CLASSIFICATION input toward Good by the standard error of the estimate:
// sigma/sqrt(N_eff). Pooled estimates shrink less (they've earned confidence);
// callers apply this ONLY to class-keyed decisions at ENTRY — numeric consumers keep
// the raw value.
inline constexpr float kConnectFadingSigmaGood = 0.129f;
inline float entryClassificationFadingIndex(float pooled_fading, int n_eff) {
    const float shrink =
        kConnectFadingSigmaGood / std::sqrt(static_cast<float>(std::max(n_eff, 1)));
    return std::max(0.0f, pooled_fading - shrink);
}

// The flat fading basis (dB). The connect reading is the DATA-AIDED fade-AVERAGED estimate,
// whose offset vs the dial-calibrated floors includes the fading EVM inflation an AWGN-only
// calibration misses: across 7 rig+sim Good connects, data_aided reads 9.8-13.7 at
// dial/effective ~16-20 → ~5 dB. True-low-SNR safety holds at +5 (MPM@8 effective 1-5
// → 6-10, still below the floors → MC-DPSK). AWGN is untouched (fading gate). The calibrated
// affine map below replaces it for data-aided readings; training readings keep it.
inline constexpr float kConnectSnrFadeBasisDb = 5.0f;
// ═══════════ Calibrated AFFINE entry-SNR basis ═══════════
// docs/CONNECT_ENTRY_CALIBRATION_2026_07_03.md §7. The flat +5 basis is the
// wrong MODEL at the tails: 48 rig entries at a KNOWN dial (MPG@20 Watterson Good) read
// 6.2-19.4 dB data-aided (mean 12.38, sigma 3.14), offset to dial mean -7.62 dB and
// reading-dependent (below-median readings -10.2, above-median -5.1) — a constant either
// under-corrects troughs (dial-20 connects with 9-11 readings entered QPSK R1/2 on a
// channel that carries R2/3) or over-corrects crests.
// THE FIT (least squares, dial on reading, all 48 targets = 20.0): EXACT and DEGENERATE —
//   a = 0, b = 20, in-sample residual sigma = 0 (equivalently offset-on-reading slope
//   -1, intercept 20: offset := 20 - reading is an exact affine function of the reading).
// What that degeneracy MEANS physically: within the calibrated population the reading
// carries NO dial information — the 6.2-19.4 spread is fade-phase sampling noise around
// ONE dial. The doc §2 "SNR-dependent offset" is, at a single dial, pure regression to
// the mean; a one-dial design cannot identify the dial-vs-reading slope (that needs a
// multi-dial sweep — see the extrapolation caveat below).
// DEPLOYED CONSTANTS:
//   - intercept: b shrunk by ONE standard error of the calibrated mean,
//     20 - sigma/sqrt(N) = 20 - 3.14/sqrt(48) = 19.55 dB (same one-sided-cost shrink as
//     entryClassificationFadingIndex above, and it keeps mid readings from landing
//     exactly ON the zero-margin Good QPSK R3/4 anchor at 20.0);
//   - correction = clamp(19.55 - reading, +2, +11) dB. The clamp IS the extrapolation
//     guard: outside the calibrated reading range the affine map degrades to a flat
//     basis (slope-1 in dial_equiv) at the nearer clamp edge, so an uncalibrated-low
//     reading (true low dial — e.g. genuine dial-10 readings ~2-6) gets at most +11,
//     and a crest reading gets at least the +2 the Jensen argument supports.
// CALIBRATION SCOPE (both are risks a multi-dial re-measure should settle):
//   - single channel condition (dial-20 Watterson Good, rig bench) — the map is
//     EXTRAPOLATED at any other dial: below ~reading 8.5 it asserts "a trough at the
//     calibration dial" where the truth could be a genuinely weak channel;
//   - DATA-AIDED estimator only ('local_measured' ledger lines). The selection path
//     applies it ONLY to data-aided readings (connectSelectionSnrDb below): the
//     training snapshot fade-crest OVER-reads (7.8 measured at true Moderate@8) and
//     +11 on an over-read crest would put a true-8dB channel deep into OFDM territory
//     — training readings keep the flat basis.
// Fit: LS slope a = 0 (exact, degenerate), intercept b = 20 (the dial), sample sigma 3.14 dB
// over N = 48 readings. Deployed intercept: b - sigma/sqrt(N) = 20 - 3.14/sqrt(48) = 19.547 -> 19.55.
inline constexpr float kConnectAffineDialEquivDb = 19.55f;
inline constexpr float kConnectAffineCorrMinDb = 2.0f;
inline constexpr float kConnectAffineCorrMaxDb = 11.0f;

inline float connectAffineCorrectionDb(float reading_db) {
    // Slope-0 fit => correction = (deployed intercept) - reading, clamped [+2, +11].
    const float corr = kConnectAffineDialEquivDb - reading_db;
    return std::min(kConnectAffineCorrMaxDb, std::max(kConnectAffineCorrMinDb, corr));
}

// Margin of the physical entry cap (handoff §6): the payload-referenced definition's ~0.5 dB
// offset from dial + ~1.5 dB single/few-frame measurement spread.
inline constexpr float kPhysicalEntryCapMarginDb = 2.0f;
// The data-aided MC-DPSK reading's AWGN tolerance (MCDPSKSnrCalibration gate: within 1 dB, 0-25 dB).
inline constexpr float kDataAidedAwgnToleranceDb = 1.0f;

// EVIDENCE RULE for the fading basis (BUG-CONNECT-BOOST-NO-EVIDENCE). The data-aided
// reading is a LOWER bound on the channel SNR: measurement error only adds to the EVM. Raising it
// to a dial-equivalent is a bet (the flat basis and the affine map were both calibrated on
// strong links, the affine one on 48 connects all at 20 dB), so it stands only where an
// independent physical measurement bounds it: min(boost, physical mean + margin). With no physical
// measurement, the reading and the bounds derived from the reading itself are all the evidence
// there is. Every physical producer records only frames whose signal power exceeds the noise, so
// on a channel below 0 dB the ring is empty; an uncapped boost there would select a rung
// (e.g. DQPSK from a -3.9 dB reading on ITU Good -3 dB) that never decodes.
inline float boundByPhysicalEvidenceDb(float boosted_db, float reading_bound_db,
                                       float physical_mean_db, uint32_t physical_n) {
    if (physical_n == 0) {
        return reading_bound_db;
    }
    return std::min(boosted_db, physical_mean_db + kPhysicalEntryCapMarginDb);
}

// ONE source of truth for reading -> dial-equivalent SNR: the entry SELECTION
// (connectSelectionSnrDb below) and BOTH GUI dial-equivalent displays (status bar +
// sidebar "dB eff" sites, app.cpp) call this, so the dial number the operator sees is
// the number the entry pick compares against the dial-calibrated floors/anchors.
// affine_enabled is passed explicitly (pure/unit-testable); production displays pass true,
// the selection composes it with data-aidedness.
inline float dialEquivalentSnrDb(float reading_db, float fading_index,
                                 bool affine_enabled) {
    if (fading_index < kFadingAwgnMax) {
        return reading_db;  // AWGN: reading and dial thresholds share the basis already
    }
    if (affine_enabled) {
        return reading_db + connectAffineCorrectionDb(reading_db);
    }
    return reading_db + kConnectSnrFadeBasisDb;
}

// Pure 4-arg form (affine basis passed explicitly for tests); the production wrappers
// below enable it. The affine basis composes with data-aidedness here: it is calibrated
// on the data-aided estimator ONLY (see the block comment above), so a training-routed
// reading keeps the flat basis.
inline float connectSelectionSnrDb(float measured_snr_db, float fading_index,
                                   bool snr_is_data_aided,
                                   bool affine_basis_enabled,
                                   float physical_mean_db = 0.0f,
                                   uint32_t physical_n = 0,
                                   float physical_spread_db = -1.0f) {
    if (fading_index >= kFadingAwgnMax) {
        float sel = dialEquivalentSnrDb(measured_snr_db, fading_index,
                                        affine_basis_enabled && snr_is_data_aided);
        // SATURATION BOUND (Moderate-class fading): the data-aided
        // differential-EVM estimator saturates at the Doppler-EVM floor (~7-9 dB
        // at 0.5 Hz Doppler — the fade itself injects differential error), so on
        // fast fading NO additive basis can recover the true SNR: MPM@20 reads
        // 7.7 while MPM@8 reads 1-5 (measured). But EVM only ADDS error, so the
        // reading is a LOWER BOUND on true SNR: a reading AT/ABOVE the
        // saturation zone (>= 6.5) on Moderate-class fading implies the true
        // channel is >= ~10+ dB (a genuinely weak channel pulls the reading
        // BELOW saturation) -> OFDM entry is justified; the ladder's
        // conservative R1/4 Moderate entry + demote machinery makes a marginal
        // call recoverable. Below the zone the reading is trustworthy and the
        // MC-DPSK fallback logic applies unchanged (MPM@8 safety preserved).
        // The lower-bound argument holds ONLY for the data-aided estimator: the
        // training snapshot fade-crest OVER-reads (measured up to 7.8 at true
        // Moderate@8), so a training-routed reading must never trip this.
        // The 6.5 zone test stays keyed to the RAW reading under the affine basis
        // too (the saturation physics is about what the ESTIMATOR emitted, not the
        // corrected value); only the sel it maxes against changes.
        // reading_bound: what the reading ALONE proves (itself, or this saturation bound).
        float reading_bound = measured_snr_db;
        if (snr_is_data_aided &&
            fading_index >= kFadingGoodMax && measured_snr_db >= 6.5f) {
            reading_bound = std::max(reading_bound, kOFDMEntryFloorModerateDb + 0.5f);
            sel = std::max(sel, reading_bound);
        }
        // ═══ PHYSICAL ENTRY CAP (docs/SNR_CALIBRATION_HANDOFF_2026_07_08.md §6) ═══
        // The dial-equivalent estimate can never exceed what the channel
        // PHYSICALLY measured: the per-frame physical readings (power ratio of
        // the training span vs the frame's burst-time noise, linear-mean over
        // the handshake — the dial convention by construction, and EVM-
        // unsaturated so it composes with the Moderate bound above: at MPM@20
        // physical reads ~20 and never clamps it). The affine boost bets a
        // snapshot was a trough; when the physically measured channel says
        // otherwise, the physics wins. CAP ONLY — entries can only get MORE
        // conservative (worst case: MC-DPSK entry, recoverable by the ladder).
        // Margin +2.0 dB = the payload-referenced definition's ~0.5 dB offset
        // from dial + ~1.5 dB single/few-frame measurement spread. AWGN is
        // outside this branch entirely (reading==dial basis there).
        // Without a physical measurement the basis has nothing to bound it and is not
        // applied (boundByPhysicalEvidenceDb above).
        return boundByPhysicalEvidenceDb(sel, reading_bound, physical_mean_db, physical_n);
    }
    // AWGN class: reading and thresholds share the basis - unless the reading is DISTORTION-
    // limited. Every phase-based reading only ADDS error, so it is a lower bound; the physical
    // power ratio (training span over the burst-time noise, dial convention) measures the channel.
    // Without distortion they agree within their error budgets (data-aided within 1 dB on AWGN,
    // MCDPSKSnrCalibration; physical kPhysicalEntryCapMarginDb). A larger deficit is the waveform's
    // own distortion, which the OFDM data (cyclic prefix, per-carrier equalization) does not
    // suffer: behind a 500 Hz IF filter the 500 Hz handshake read 4.6 / 9.3 / 14.1 dB data-aided at
    // dial 10 / 15 / 20 against a physical 12.8 / 17.7 / 21.2 (GUI 2026-12-03,
    // BUG-NARROW-CONNECT-PICK-SCATTER) and picked QPSK R1/4 at dial 10. The channel is then the
    // physical reading - when the physical readings THEMSELVES say the channel holds still: two or
    // more of them, spread within their measurement budget. A fading channel read as AWGN has crest
    // and trough snapshots (a follow's returned frame: data-aided at the AWGN floor, physical
    // samples -4.5 .. 17.6 dB), and one crest must not lift the selection.
    if (physical_n >= 2 && physical_spread_db >= 0.0f &&
        physical_spread_db <= kPhysicalEntryCapMarginDb &&
        physical_mean_db - measured_snr_db > kPhysicalEntryCapMarginDb + kDataAidedAwgnToleranceDb) {
        return physical_mean_db;
    }
    return measured_snr_db;  // AWGN: reading and thresholds share the basis already
}
inline float connectSelectionSnrDb(float measured_snr_db, float fading_index,
                                   bool snr_is_data_aided,
                                   float physical_mean_db, uint32_t physical_n,
                                   float physical_spread_db = -1.0f) {
    return connectSelectionSnrDb(measured_snr_db, fading_index, snr_is_data_aided,
                                 /*affine_basis_enabled=*/true,
                                 physical_mean_db, physical_n, physical_spread_db);
}

inline float connectSelectionSnrDb(float measured_snr_db, float fading_index,
                                   bool snr_is_data_aided) {
    return connectSelectionSnrDb(measured_snr_db, fading_index, snr_is_data_aided,
                                 /*affine_basis_enabled=*/true);
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
