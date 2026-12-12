#pragma once

// The receiver's hypothesis ledger (ARCHITECTURE_PLAN Layer 5 slice 6a, INV-RX-HYPOTHESIS-001).
//
// A frame that fails at the receiver's first reading is tried again under other hypotheses: another
// CFO, another rung, another timing, another reading of the same audio, a combination with earlier
// copies. Each costs decode-thread time, and none had a measure of what it buys: one of them, the
// nearby-sync retry, ran ~500 times over the scratch GUI logs of 2026-12 and recovered nothing.
// The ledger counts, per hypothesis family:
//   attempts  - the hypothesis was tried (its gate passed and it spent work);
//   accepted  - its own acceptance test passed (a CRC for most; see kAcceptsWithoutCrc);
//   decoded   - the frame it produced passed its CRC: the only win that counts;
//   micros    - decode-thread wall time spent in the attempt (the CPU it cost), and the worst one.
// It decides nothing. It is the measurement a CPU budget across hypotheses (slice 6b) is set from,
// and what decides which families earn their place. Written on the decoder's own thread; read from
// any thread (relaxed atomics: a reader sees each counter whole, not a consistent row).

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace ultra {
namespace gui {

enum class Hypothesis : uint8_t {
    ControlFirstPeek = 0,   // connected OFDM: the lock read as a 1-codeword R1/4 control frame first
    DescriptorKnownBits,    // INV-DESC-KNOWN-001: a failed descriptor with its protocol-fixed bits pinned
    ControlCfoStep,         // the control peek again at the frame's LTS CFO step (INV-CFO-007)
    MarkerTiming,           // a group-start marker frame re-sliced at its LTS timing offset
    RungTrialCommanded,     // INV-DESC-RUNG-PRIOR-001: a descriptorless frame at the commanded rung
    RungTrialFallback,      // ... and again at the rung in use when the commanded one failed
    HarqChase,              // a turbo frame chase-combined with an earlier copy of the same frame
    HeaderCodewordCount,    // a turbo frame again at the codeword count its header names
    LoneLowerRate,          // INV-LONE-RATE-001: a lone frame at the lower rates of its grid
    ControlSalvage,         // a failed frame's first 648 bits as an R1/4 control codeword
    MonitorRungLadder,      // monitor: a lone frame at the other rungs
    SmallControlFrame,      // a failed frame's first control length re-demodulated as a control frame
    NearbySync,             // a failed frame re-demodulated a few samples either side of its lock
    FrameCfoStep,           // INV-CFO-007: a failed frame at its LTS step or its pilots' CPE slope
    BurstMemberCfoStep,     // a failed burst member at its LTS CFO step
    BurstRedecode,          // a burst member decoded again at its group's end (geometry known)
    McOtherRung,            // MC-DPSK first frame: CW0 read at another rung (held CFO, then the step)
    McCompactAltCodewords,  // compact first frame at a codeword count other than the session's
    McCompactOtherRung,     // compact first frame at another rung, held CFO
    McCompactCfoStep,       // compact first frame at the chirp's CFO step, every rung
    McUntracked,            // MC-DPSK frame decoded from the phase tracker's untracked soft bits
    McHandshakeMfsk,        // a handshake span read as one 16-FSK codeword
    McHandshakeJoint,       // INV-HANDSHAKE-COMBINE-001: held 16-FSK handshake copies combined
    McDataCombine,          // INV-MCDPSK-DATA-COMBINE-001: earlier copies of a compact frame combined
    McContinuationStep,     // an MC-DPSK continuation frame at the burst's CFO step
    HalfOpenConnect,        // an OFDM-locked span read as an MC-DPSK CONNECT (half-open fallback)
    Count
};

inline constexpr size_t kHypothesisCount = static_cast<size_t>(Hypothesis::Count);

inline const char* hypothesisName(Hypothesis h) {
    switch (h) {
        case Hypothesis::ControlFirstPeek: return "control_first_peek";
        case Hypothesis::DescriptorKnownBits: return "descriptor_known_bits";
        case Hypothesis::ControlCfoStep: return "control_cfo_step";
        case Hypothesis::MarkerTiming: return "marker_timing";
        case Hypothesis::RungTrialCommanded: return "rung_trial_commanded";
        case Hypothesis::RungTrialFallback: return "rung_trial_fallback";
        case Hypothesis::HarqChase: return "harq_chase";
        case Hypothesis::HeaderCodewordCount: return "header_cw_count";
        case Hypothesis::LoneLowerRate: return "lone_lower_rate";
        case Hypothesis::ControlSalvage: return "control_salvage";
        case Hypothesis::MonitorRungLadder: return "monitor_rung_ladder";
        case Hypothesis::SmallControlFrame: return "small_control_frame";
        case Hypothesis::NearbySync: return "nearby_sync";
        case Hypothesis::FrameCfoStep: return "frame_cfo_step";
        case Hypothesis::BurstMemberCfoStep: return "burst_member_cfo_step";
        case Hypothesis::BurstRedecode: return "burst_redecode";
        case Hypothesis::McOtherRung: return "mc_other_rung";
        case Hypothesis::McCompactAltCodewords: return "mc_compact_alt_cw";
        case Hypothesis::McCompactOtherRung: return "mc_compact_other_rung";
        case Hypothesis::McCompactCfoStep: return "mc_compact_cfo_step";
        case Hypothesis::McUntracked: return "mc_untracked";
        case Hypothesis::McHandshakeMfsk: return "mc_handshake_mfsk";
        case Hypothesis::McHandshakeJoint: return "mc_handshake_joint";
        case Hypothesis::McDataCombine: return "mc_data_combine";
        case Hypothesis::McContinuationStep: return "mc_continuation_step";
        case Hypothesis::HalfOpenConnect: return "half_open_connect";
        case Hypothesis::Count: break;
    }
    return "?";
}

// Families whose own acceptance is not a frame CRC: their `accepted` says only that the attempt
// was kept; `decoded` is credited when the frame then passes its CRC.
inline constexpr bool kAcceptsWithoutCrc(Hypothesis h) {
    return h == Hypothesis::MarkerTiming || h == Hypothesis::NearbySync ||
           h == Hypothesis::McOtherRung;
}

struct HypothesisTally {
    uint64_t attempts = 0;
    uint64_t accepted = 0;
    uint64_t decoded = 0;
    uint64_t micros = 0;
    uint64_t max_micros = 0;

    HypothesisTally& operator+=(const HypothesisTally& o) {
        attempts += o.attempts;
        accepted += o.accepted;
        decoded += o.decoded;
        micros += o.micros;
        if (o.max_micros > max_micros) max_micros = o.max_micros;
        return *this;
    }
};

using HypothesisTotals = std::array<HypothesisTally, kHypothesisCount>;

class HypothesisLedger {
public:
    void record(Hypothesis h, bool accepted, bool decoded, uint64_t micros) {
        Row& r = rows_[static_cast<size_t>(h)];
        r.attempts.fetch_add(1, std::memory_order_relaxed);
        if (accepted || decoded) r.accepted.fetch_add(1, std::memory_order_relaxed);
        if (decoded) r.decoded.fetch_add(1, std::memory_order_relaxed);
        r.micros.fetch_add(micros, std::memory_order_relaxed);
        if (micros > r.max_micros.load(std::memory_order_relaxed)) {
            r.max_micros.store(micros, std::memory_order_relaxed);
        }
    }
    // A family that accepts without a CRC: its frame passed the CRC afterwards.
    void creditDecoded(Hypothesis h) {
        rows_[static_cast<size_t>(h)].decoded.fetch_add(1, std::memory_order_relaxed);
    }
    HypothesisTotals totals() const {
        HypothesisTotals t{};
        for (size_t i = 0; i < kHypothesisCount; ++i) {
            const Row& r = rows_[i];
            t[i].attempts = r.attempts.load(std::memory_order_relaxed);
            t[i].accepted = r.accepted.load(std::memory_order_relaxed);
            t[i].decoded = r.decoded.load(std::memory_order_relaxed);
            t[i].micros = r.micros.load(std::memory_order_relaxed);
            t[i].max_micros = r.max_micros.load(std::memory_order_relaxed);
        }
        return t;
    }

private:
    struct Row {
        std::atomic<uint64_t> attempts{0};
        std::atomic<uint64_t> accepted{0};
        std::atomic<uint64_t> decoded{0};
        std::atomic<uint64_t> micros{0};
        std::atomic<uint64_t> max_micros{0};
    };
    std::array<Row, kHypothesisCount> rows_{};
};

// One attempt, recorded when it goes out of scope: its time from construction, and whether it was
// accepted / decoded. `cancel()` drops an attempt that turned out to spend nothing (its gate failed
// after the scope opened).
class HypothesisAttempt {
public:
    HypothesisAttempt(HypothesisLedger& ledger, Hypothesis h)
        : ledger_(ledger), h_(h), start_(std::chrono::steady_clock::now()) {}
    HypothesisAttempt(const HypothesisAttempt&) = delete;
    HypothesisAttempt& operator=(const HypothesisAttempt&) = delete;
    ~HypothesisAttempt() {
        if (cancelled_) return;
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - start_)
                            .count();
        ledger_.record(h_, accepted_, decoded_, us > 0 ? static_cast<uint64_t>(us) : 0);
    }
    void accept() { accepted_ = true; }
    void decoded() {
        accepted_ = true;
        decoded_ = true;
    }
    // Accepted iff `crc_ok` - the common case: the attempt's acceptance is its frame's CRC.
    void decodedIf(bool crc_ok) {
        if (crc_ok) decoded();
    }
    void cancel() { cancelled_ = true; }

private:
    HypothesisLedger& ledger_;
    Hypothesis h_;
    std::chrono::steady_clock::time_point start_;
    bool accepted_ = false;
    bool decoded_ = false;
    bool cancelled_ = false;
};

}  // namespace gui
}  // namespace ultra
