#pragma once

// connection_policy_connect_snr.hpp - connect-SNR pool, the wire's stale sentinel, the entry
// classification of the pooled fading index.

#include "frame_v2.hpp"
#include "connection_policy_channel.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {
namespace connection_policy {

// ═══════════ Connect-SNR pool (BUG-CONNECT-SNR-VARIANCE) ═══════════
// A single reading is a SINGLE fade realization (rig MPG@20: per-connect readings
// 3.9-17.9 dB, sigma 3.15). The pool holds the last few QUALIFYING readings and aggregates
// them per decorrelation cluster. Since 2026-12-11 no pick reads its SNR mean (the connect
// pick, negotiateMode and the follow read the channel SNR, ChannelSnrPool, INV-SNR-SCALE-001):
// its live outputs are the FADING aggregate and N_eff (the entry's class input,
// entryClassificationFadingIndex; the follow's spell class) and the entry pick's logged reading.
// The SNR aggregate is a dB-domain MEAN:
//   - dB-mean, NOT linear mean (Jensen: E_linear >= E_dB), and NOT max (order statistics:
//     E[max of N] grows ~sigma*sqrt(2 ln N) above the mean - an N-dependent bias).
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
//     launder into the aggregate.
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
    uint64_t age_ms = 0;     // advanced from Connection::tick elapsed_ms (modem-time)
    bool data_aided = false;
    SNRSource source = SNRSource::NONE;
};

// Capacity is in decoded frames: the binding feeds ONE reading per frame (setChannelQuality for a
// frame that measures the channel, else setMeasuredSNR). Until 2026-12-10 a channel-quality frame
// entered twice (both calls, the first without its fading) into 8 slots: 4 frames.
// 4 single readings keep that horizon and every aggregate (BUG-CONNECT-POOL-DOUBLE-INSERT); the
// template parameter exists so a test can build the old form beside it.
template <size_t Capacity>
class BasicConnectSnrPool {
public:
    static constexpr size_t kCapacity = Capacity;

    void clear() { count_ = 0; }
    size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }

    // Adds a reading iff it satisfies the population contract (see block comment).
    // Returns whether the reading entered the pool. Oldest reading drops at capacity.
    // fading_index: the fading observed with this reading (NAN/absent for
    // setMeasuredSNR-only feeds); it NEVER gates admission — the SNR population
    // contract decides, and the fading aggregate simply skips absent values.
    bool addReading(float snr_db, SNRSource source, bool data_aided,
                    float fading_index = NAN) {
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
        readings_[count_++] = ConnectSnrReading{snr_db, fading_index, 0, data_aided, source};
        return true;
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
    //   max_age_ms     freshness gate (UINT64_MAX = no gate; the entry uses no gate —
    //                  the pool is cleared at connection boundaries so its horizon IS
    //                  the handshake scope)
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
using ConnectSnrPool = BasicConnectSnrPool<4>;

// Wire stale sentinel: wire byte 0 = the SNR byte's floor (v2::kSnrByteFloorDb), which the receiver
// renders as "peer SNR n/a". Physically collision-free: no frame decodes at a true -20 dB effective SNR
// (the 16-FSK handshake's floor is ~-12 dB), so byte 0 is unreachable as a measurement. A sentinel
// above that floor would screen real readings as stale.
inline constexpr float kConnectSnrStaleSentinelDb = v2::kSnrByteFloorDb;

// ...but "unreachable as a measurement" justifies the ENCODING, not the CONSUMPTION.
// The sentinel is a finite float, so every numeric consumer accepts it silently:
// isfinite() passes, comparisons work, and it reads as a catastrophically bad channel
// (unscreened, it drives consecutive MODE_CHANGE demotions on a healthy link).
// Any DECISION input must be screened through this; only the wire may carry it.
inline bool isStaleSnrSentinel(float snr_db) {
    // Same 0.5 dB tolerance the GUI already uses for its "n/a" render (app.cpp),
    // so display and decision agree on what counts as "no measurement".
    return !std::isfinite(snr_db) ||
           snr_db <= kConnectSnrStaleSentinelDb + 0.5f;
}

// A fade-state estimate decorrelates in Tc (Clarke/Jakes A(Tc)=0.5); nothing newer
// than 3*Tc means a value no longer describes the CURRENT link: the MODE_CHANGE fading byte
// (Connection::wireFadingIndex) sends "unknown" instead of a frozen number.
inline constexpr uint32_t kConnectWireSnrFreshTcMultiple = 3;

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
// The shrunk reading then classes AWGN or fading only (fadingIndexClassInput): the index carries no
// Good/Moderate information.
// The DECLARED design point for an entry pick with no fading reading (NaN): the link is UNMEASURED,
// and it is classed fading - the representative Good channel - never AWGN. Why: the Good ladder
// column and the fading R2/3 cap are the conservative side of every class-keyed entry decision (a
// fading link judged AWGN enters up to 3-5 dB too high, an AWGN link judged Good one rung low), and
// AWGN and Good share the 0.1 Hz design Doppler, so the codeword count and the pacing do not move.
// A design point, not a measurement: the CONNECT_ACK's byte says "unknown" (BUG-IDLE-RECEIVER-CONNECT-NO-FADING).
inline constexpr float kUnmeasuredEntryFadingClassInput = kRepresentativeGoodFadingIndex;
inline float entryClassificationFadingIndex(float pooled_fading, int n_eff) {
    if (!std::isfinite(pooled_fading)) return kUnmeasuredEntryFadingClassInput;
    const float shrink =
        kConnectFadingSigmaGood / std::sqrt(static_cast<float>(std::max(n_eff, 1)));
    return fadingIndexClassInput(std::max(0.0f, pooled_fading - shrink));
}

}  // namespace connection_policy
}  // namespace protocol
}  // namespace ultra
