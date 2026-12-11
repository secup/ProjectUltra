// tone_burst_ack_monitor.hpp — sliding-window detector for the tone-burst ACK
// (PHY_ADAPTATION_DESIGN §15).
//
// Wraps the ToneBurstDetector with the streaming-audio machinery of the
// production path:
//   - feedAudio() interface matching StreamingDecoder's pattern
//   - a bounded linear buffer (the oldest samples dropped past
//     buffer_capacity_samples); production sizes it to one full burst at the
//     longest staircase duration + guard (StreamingDecoder)
//   - runs detection at a configurable cadence (every N samples) to keep
//     CPU bounded
//   - emits a callback when a tone-burst ACK is decoded
//
// StreamingDecoder owns one and routes its feedAudio() into it.

#pragma once

#include "tone_burst_constants.hpp"
#include "tone_burst_detector.hpp"
#include "tone_burst_payload.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

// Callback invoked when a complete tone-burst ACK is decoded.
//   payload         — the decoded payload (group_seq, mask, rate_hint, type)
//   detected_offset — sample offset (within the monitor's internal stream
//                     counter) of the first Costas symbol
//   correlation_peak — Costas matched-filter score at the detection
struct ToneBurstAckDetection {
    ToneBurstAckPayload payload;
    uint64_t detected_stream_offset = 0;
    float correlation_peak = 0.0f;
    // The peak over what noise alone gives at these tones (>= kCostasNoiseRatioFloor to decode).
    float noise_ratio = 0.0f;
    // Strongest/second-strongest tone ratio of the weakest payload symbol.
    // Kept as telemetry only: no production cliff has been calibrated for it.
    float min_symbol_confidence = 0.0f;
    int hamming_corrected_blocks = 0;
    uint32_t symbol_ms_used = 0;
    // Carrier-offset hypothesis (Hz) the ACK decoded at — a direct measurement of the
    // reverse-link dial offset — and the prior it was searched around.
    float frequency_offset_hz = 0.0f;
    float frequency_prior_hz = 0.0f;
};
using ToneBurstAckCallback = std::function<void(const ToneBurstAckDetection&)>;

class ToneBurstAckMonitor {
public:
    struct Config {
        // Symbol durations to scan for. The detector tries each in order
        // and stops at the first CRC-passing decode. Default = the §15.5
        // staircase rung set (kStaircaseSymbolMs, 12 / 25 / 50 / 100 / 200 ms).
        std::vector<uint32_t> symbol_durations_ms{kStaircaseSymbolMs.begin(),
                                                  kStaircaseSymbolMs.end()};
        // When armed_only=true, detection only runs while
        // the monitor is "armed" (via arm()). Outside the armed window,
        // runDetectionPass() returns immediately with zero work. This makes
        // the audio-thread CPU cost bounded by the active ACK window
        // (typically ~3 s out of every ~10 s in the burst transport),
        // eliminating the always-on polling jitter that the test-default
        // configuration accepts.
        //
        // armed_only=false (default) polls all the time — what the unit
        // tests use, which don't have a protocol layer to arm the monitor.
        bool armed_only = false;
        // Run detection every `detect_interval_samples` samples (cadence-
        // limiter). Default: every 240 samples = 5 ms at 48 kHz. Detection
        // window is ~850 ms (kTotalSymbols × kBaselineSymbolMs), so we
        // overlap windows densely without re-scanning at sample granularity.
        size_t detect_interval_samples = 240;
        // Cadence to use WHILE armed. Defaults to the
        // same value as detect_interval_samples so callers that only set
        // armed_only get sensible behavior. Production overrides this to
        // a tight value (~100 ms = 4800 samples) so detection latency is
        // dominated by the burst airtime (~850 ms) not the cadence wait.
        size_t detect_interval_samples_armed = 240;
        // Coarse sweep step inside the detector for each cadence-triggered
        // pass. 8 samples is the default; smaller = finer + slower.
        uint32_t sweep_step_samples = 8;
        // TAIL-WINDOW sweep: when true, each detection pass sweeps only the newest
        // needed+cadence+spp window instead of the whole buffer, so per-pass CPU
        // does not scale with buffer capacity (a whole-buffer sweep at the long
        // rungs' capacity puts an ARM host ~19 s behind live and leaves the sender
        // ACK-deaf). Default OFF = whole-buffer sweep (always-on polling tests
        // pin it); the PRODUCTION armed path enables it.
        bool tail_window_sweep = false;
        // Maximum samples the internal buffer holds. Needs to be at least
        // kTotalSymbols × max_symbol_ms × kSampleRate / 1000 + slack.
        // The default 180,000 (3.75 s) holds the 100 ms rung (163,200) + guard but NOT the
        // 200 ms rung of the default symbol_durations_ms (326,400): a monitor left at the
        // default WARNs once and never decodes 200 ms. StreamingDecoder sizes it from the
        // slowest scanned rung (336,000).
        size_t buffer_capacity_samples = 180000;
        // Suppress duplicate detections within this many samples of the
        // previous successful decode. Prevents re-firing on the same burst
        // when the next cadence tick lands inside it.
        size_t suppress_window_samples = static_cast<size_t>(kSampleRate) * 1000u / 1000u;  // 1 s

        // GAPLESS armed sweep (BUG-POSTTX-ACK-MISS). The tail-window
        // sweep's invariant ("a pass only needs bursts whose TAIL arrived since
        // the previous pass") breaks when ONE feedAudio() append exceeds a
        // bin's tail window (~25k samples / 520 ms for the 12 ms bin): all the
        // cadence passes triggered inside that call scan the SAME end-anchored
        // window, so a tone deeper in the chunk is never scanned — a post-TX
        // capture-resume backlog does exactly this (the first ACK after our own
        // key-down arrives strong, is captured, and is missed; ~19 s RTO each).
        // When true (production always sets it), each
        // armed pass extends the bin's window
        // to also cover everything since the scan high-water mark plus one
        // full burst of context — gapless by induction (hw jumps to the buffer
        // end each pass; a tone straddling the end is re-covered on the next
        // pass because its start sits above hw − needed). Steady-state cost ≈
        // 2×needed per small bin (the slowest rung's bin already sweeps ~the full
        // buffer); a backlog chunk pays a one-off proportional sweep,
        // bounded by buffer_capacity_samples.
        bool gapless_armed_sweep = false;
    };

    // Ideal-clean-channel Costas peak magnitude at the given symbol duration, at the TRANSMIT
    // amplitude: a level reference for logs and tests only. Detection is relative to the noise
    // measured at the tones (kCostasNoiseRatioFloor), never to this.
    //   sum over kCostasSymbols of (samples_per_symbol/2) × kToneAmplitude
    // (Goertzel magnitude for a matched tone of amplitude A over N
    // samples is N·A/2), times 1/sqrt(2) for the diversity ACK.
    static float idealCostasPeak(uint32_t symbol_ms,
                                  bool diversity = toneDiversityFor(ToneAckBand::Wideband));

    // Band plan of the ACKs this monitor listens for (ToneBurstDetector::setBand).
    void setBand(ToneAckBand band) { detector_.setBand(band); }
    // The CRC domain a burst must verify in (ToneBurstDetector::setCrcDomain).
    void setCrcDomain(uint16_t domain) { detector_.setCrcDomain(domain); }
    bool diversity() const { return detector_.diversity(); }

    ToneBurstAckMonitor();
    explicit ToneBurstAckMonitor(Config cfg);

    // Audio thread: append samples to the internal buffer. Cheap (an append
    // to the linear buffer). Triggers detection passes at the configured
    // cadence; on a successful decode invokes the callback synchronously.
    void feedAudio(const float* samples, size_t count);
    void feedAudio(const std::vector<float>& samples) {
        feedAudio(samples.data(), samples.size());
    }

    // Carrier-offset prior for the detector (see ToneBurstDetector::setFrequencyPrior): the
    // receiver's tracked reverse-link CFO and the half-width of its uncertainty. Cheap; the
    // owner refreshes it before each feedAudio.
    void setFrequencyPrior(float offset_hz, float halfwidth_hz) {
        detector_.setFrequencyPrior(offset_hz, halfwidth_hz);
    }

    // Install the callback. May be called once; subsequent calls replace.
    void setCallback(ToneBurstAckCallback cb) { callback_ = std::move(cb); }

    // Install a side-effect-free protocol plausibility gate. The detector applies it
    // to every CRC-valid timing candidate before declaring success, and continues its
    // bounded timing search after a rejection. With no predicate, acceptance is
    // PHY-only (standalone detector/monitor users).
    void setAcceptancePredicate(ToneBurstAckAcceptancePredicate predicate) {
        acceptance_predicate_ = std::move(predicate);
    }

    // Frames the sender has in flight (tx_next - tx_base), read once per detection pass: the
    // candidate floor follows the protocol predicate's selectivity at that span
    // (toneAckNoiseRatioFloorFor, tone_ack_false_alarm.hpp). Without a provider the floor stays
    // kCostasNoiseRatioFloor (standalone detector/monitor users).
    void setInFlightSpanProvider(std::function<size_t()> provider) {
        span_provider_ = std::move(provider);
    }
    float lastNoiseRatioFloor() const { return detector_.noiseRatioFloor(); }

    // Arm the detector for an expected ACK arrival.
    // While armed, detection runs every detect_interval_samples_armed (the
    // tight production cadence). When the armed window elapses without a
    // successful decode, the monitor disarms automatically and goes idle.
    // Calling arm() while already armed extends the window to the larger
    // of (current deadline, new deadline).
    //
    // window_samples is relative to the current stream offset. Pass
    // (window_ms × kSampleRate / 1000) for a duration-based window.
    //
    // Has no effect when Config.armed_only is false (the always-on
    // polling configuration; arm() is a no-op there).
    void arm(size_t window_samples);

    // Start a new physical ACK round with exactly this relative window, replacing any
    // older/larger deadline. Connection uses this after a DATA group is committed: a
    // half-duplex round has only one current ACK expectation, and retaining a prior
    // full-burst deadline would defeat a one-frame tail timeout.
    void rearm(size_t window_samples);

    // True iff a successful decode has not yet fired AND the armed window
    // has not yet elapsed. Always false when Config.armed_only is false.
    bool isArmed() const { return armed_; }

    // Reset internal state — drops the audio buffer + suppression window.
    // Tests use it; production keeps one monitor for the StreamingDecoder's lifetime.
    void reset();

    // For tests + diagnostics.
    uint64_t detectionsEmitted() const { return detections_emitted_; }
    // Armed windows that expired without a decode since the last decode (the missed-ACK count).
    uint32_t consecutiveExpiredWindows() const { return consecutive_expired_windows_; }
    uint64_t suppressedAttempts() const { return suppressed_attempts_; }
    uint64_t semanticCandidatesRejected() const {
        return semantic_candidates_rejected_;
    }

private:
    // Run one detection pass over the current buffer contents. Iterates
    // through symbol_durations_ms in order; stops at the first decode that
    // passes CRC.
    void runDetectionPass();

    // One rung's scan inside a detection pass: the symbol duration tried, its samples per
    // symbol, the burst span at that duration, and the buffer window the detector sweeps.
    struct RungScan {
        uint32_t symbol_ms = 0;
        uint32_t spp = 0;
        size_t needed = 0;
        size_t window = 0;
        size_t tail_base = 0;
    };

    // The steps of runDetectionPass, in the order it takes them.
    // The candidate floor for the frames in flight (with a span provider installed).
    void refreshNoiseRatioFloor();
    // False when the buffer is too short for one burst at this rung; WARNs once when even a
    // full buffer is (the rung can never decode).
    bool bufferHoldsRung(const RungScan& scan);
    // The buffer window (ending at the newest sample) the detector sweeps at this rung: the
    // tail window, extended by the gapless armed sweep.
    size_t scanWindowFor(const RungScan& scan) const;
    // Count the CRC-valid candidates the acceptance predicate rejected; log the strongest once
    // per stream position.
    void noteSemanticRejections(const RungScan& scan, const DetectAndDecodeResult& r);
    // ULTRA_TONE_ACK_TRACE=1: log the rung's detector result when its Costas peak is strong.
    void traceDetectorResult(const RungScan& scan, const DetectAndDecodeResult& r) const;
    // A decoded payload that passed its CRC with a Costas peak above the detector's noise-ratio
    // floor - the one this pass set from the frames in flight (refreshNoiseRatioFloor), never the
    // widest-span constant (BUG-TONE-ACK-LOWERED-FLOOR-INERT).
    bool passesDecodeGates(const DetectAndDecodeResult& r) const;
    // True (counted, logged) when the burst starts before the window's first arm: the rung
    // is skipped.
    bool dropPreArmCandidate(const RungScan& scan, uint64_t detected_stream_offset);
    // True (counted) when the burst repeats, or lies behind, the previous detection: the
    // pass ends.
    bool suppressRepeatedDetection(const RungScan& scan, uint64_t detected_stream_offset);
    // Take the detection: the suppression anchor, the counters, the disarm.
    void recordDetection(uint64_t detected_stream_offset);
    // Hand the detection to the callback.
    void reportDetection(const RungScan& scan, const DetectAndDecodeResult& r,
                         uint64_t detected_stream_offset);
    // Drop the buffer up to the decoded burst's end (less a 50 ms guard).
    void consumeDecodedBurst(const RungScan& scan, const DetectAndDecodeResult& r);

    Config cfg_;
    ToneBurstDetector detector_;
    ToneBurstAckCallback callback_;
    ToneBurstAckAcceptancePredicate acceptance_predicate_;
    std::function<size_t()> span_provider_;

    // Linear buffer (not strictly circular — we drop the oldest samples
    // when over capacity). Simpler than ring buffer; size cap keeps memory
    // bounded.
    std::vector<float> buffer_;
    // Stream-counter offset of buffer_[0] in the overall feedAudio stream.
    uint64_t buffer_start_stream_offset_ = 0;

    // Last triggered cadence position (relative to start of buffer_).
    size_t last_detect_pos_in_buffer_ = 0;
    // Cumulative samples fed since construction.
    uint64_t total_samples_fed_ = 0;
    // Stream offset of the last successful detection (for suppression).
    uint64_t last_detection_stream_offset_ = static_cast<uint64_t>(-1);

    uint64_t detections_emitted_ = 0;
    uint32_t consecutive_expired_windows_ = 0;
    uint64_t suppressed_attempts_ = 0;
    uint64_t semantic_candidates_rejected_ = 0;
    uint64_t last_semantic_rejection_stream_offset_ =
        static_cast<uint64_t>(-1);

    // Armed-window state. When armed_, runDetectionPass()
    // runs at cfg_.detect_interval_samples_armed cadence. When unset,
    // detection is gated by cfg_.armed_only (false = always-on;
    // true = idle until armed again).
    bool armed_ = false;
    // One-shot latch for the capacity-skip WARN (runDetectionPass) —
    // the mismatch is structural per config, so once per monitor lifetime suffices.
    bool capacity_skip_warned_ = false;
    uint64_t arm_deadline_stream_offset_ = 0;

    // BUG-POSTTX-ACK-MISS diagnostics + gapless-sweep state.
    // scan_high_water_stream_: stream offset the armed sweep has fully covered
    // (with per-bin burst context) — the gapless anchor. Reset on arm().
    uint64_t scan_high_water_stream_ = 0;
    // Per-armed-window forensic counters: the largest single feedAudio chunk
    // (the tail-hole trigger) and the number of detection passes run. Logged
    // by the window-expiry INFO line so an undetected window is diagnosable
    // from a standard log.
    size_t max_feed_chunk_while_armed_ = 0;
    uint64_t passes_while_armed_ = 0;
    uint64_t armed_at_stream_ = 0;
};

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra
