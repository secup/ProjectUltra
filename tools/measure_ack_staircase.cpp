// Measure the tone-burst ACK staircase edges ON THE HONEST SNR SCALE.
//
// WHY THIS EXISTS
// ---------------
// src/gui/app.cpp added connection_policy::kOfdmLegacyAnchorScaleOffsetDb (+8.70 dB, deleted
// 2026-12-06) to OFDM-sourced SNR before consulting symbolMsForSNR(). That offset was a COMPATIBILITY SHIM,
// not a physical quantity: the OFDM SNR estimator used to read ~8.7 dB high (a chirp-power
// conversion error, LS |h|^2 inflation, a guard-bin under-read and fading optimism), those
// bugs were fixed at source on 2026-07-07, and the staircase EDGES were left tuned to the
// old, inflated scale. Adding the bias back makes the old edges line up again.
//
// Folding +8.70 into the edge constants would be arithmetically identical and therefore
// NOT A FIX — it would bury the number in four magic thresholds where it is LESS visible
// than the named constant is today. The only honest way to delete it is to MEASURE what the
// edges actually are on the honest scale and replace the table.
//
// This tool measures exactly that.
//
// METHOD
// ------
// For each ACK symbol duration, sweep in-band SNR and measure the decode success rate of a
// real encode -> channel -> detect+decode round trip (the same path production uses,
// including the timing search: real ACK arrival time is always uncertain). The EDGE for a
// duration is the lowest SNR at which it clears the target success rate.
//
// symbolMsForSNR() should then return the SHORTEST duration whose measured edge is <= the
// reading. That table needs no offset, because it is measured in the same units the
// estimator now reports.
//
// The SNR here is the channel model's own snr_db, i.e. the generator's setting — an EXTERNAL
// reference, not anything the modem estimates. That is what makes the result honest and what
// makes it immune to whatever the estimator's calibration happens to be.
//
// Fading and AWGN are measured SEPARATELY because symbolMsForSNR already takes a
// fading_present flag and the two edges genuinely differ (a deep null inside a short symbol
// is unrecoverable; a longer symbol averages over it).
//
// Build:  cmake --build build --target measure_ack_staircase
// Run:    ./build/measure_ack_staircase [trials_per_cell] [fading_only=0|1] [snr_lo] [snr_hi]
//                                       [diversity=0|1] [short_only=0|1]
//         diversity toggles the two-subband ACK (kToneFreqHzDiversity) on BOTH encoder and
//         detector at EQUAL PEAK (the encoder keeps the single-tone peak), i.e. the physical,
//         PEP-limited comparison; rungs: 0 = all, 1 = 12/25 ms, 2 = 100/200 ms, 3 = 50 ms;
//         cfo_hz (arg 7) applies a constant carrier offset (a real SSB dial offset);
//         prior_err_hz (arg 8) / prior_halfwidth_hz (arg 9) give the detector the receiver's
//         CFO prior = cfo + err searched over +-halfwidth (production: tracked CFO, 4.8 Hz)
//         (fading_only=1 skips AWGN; snr_lo/hi narrow the sweep — use ~1000 trials to
//          resolve the 1-2 % loss rates that cost a full RTO each on fading)
//         monitor <trials> <awgn|good|moderate> <snr_lo> <snr_hi> <step> <cfo_hz>
//                 <prior_halfwidth_hz> <span> [rung_ms ...]
//                 the same channel through the PRODUCTION ToneBurstAckMonitor (armed, 20 ms
//                 chunks, every rung scanned, the floor for `span` frames in flight) - what a
//                 sender hears - next to the detector on the burst with 100 ms either side
//                 ("direct") and on the monitor's first full tail window ("mwin"); the direct
//                 sweep above sees more noise context than the monitor ever gives it
//         bench [prior_halfwidth_hz]: CPU of one armed monitor pass per rung

#include "ota_channel_core/models.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "waveform/tone_burst_ack/tone_burst_encoder.hpp"
#include "waveform/tone_burst_ack/tone_burst_detector.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"
#include "waveform/tone_burst_ack/tone_ack_false_alarm.hpp"
#include "protocol/selective_repeat_arq.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <span>
#include <string>
#include <algorithm>
#include <vector>

using namespace ultra;
using namespace ultra::waveform::tone_burst_ack;
using ultra::ota_channel_core::WattersonChannel;

namespace {

constexpr uint32_t kFs = 48000;

// Target success rate defining an edge. An ACK is protected by the sender's ARQ, but a lost
// ACK costs a full retransmission cycle (~9.5 s), so the bar is high. 0.95 mirrors the
// reliability the existing edges were chosen for.
constexpr double kEdgeTargetSuccess = 0.95;

ToneBurstAckPayload samplePayload(int t) {
    ToneBurstAckPayload p{};
    p.group_seq = static_cast<uint8_t>(t & 0x3F);
    p.frame_mask = static_cast<uint16_t>(0xA5A5u ^ static_cast<uint16_t>(t));
    p.type = AckType::Ack;
    return p;
}

bool payloadsEqual(const ToneBurstAckPayload& a, const ToneBurstAckPayload& b) {
    return a.group_seq == b.group_seq && a.frame_mask == b.frame_mask && a.type == b.type;
}

// One (SNR, symbol_ms) cell: fraction of trials whose payload decoded correctly.
double runCell(const WattersonChannel::Config& cfg, uint32_t symbol_ms, int trials,
               uint64_t base_seed, bool diversity, float prior_hz, float halfwidth_hz) {
    ToneBurstEncoder enc;
    ToneBurstDetector det;
    enc.setDiversity(diversity);
    det.setDiversity(diversity);
    det.setFrequencyPrior(prior_hz, halfwidth_hz);
    int ok = 0;
    for (int t = 0; t < trials; ++t) {
        WattersonChannel ch(cfg, base_seed + static_cast<uint64_t>(t));
        // Warm-up so the fading oscillators start "live" rather than at their constant-1
        // initial transient, which would flatter short symbols.
        std::vector<float> warm_in(static_cast<size_t>(kFs) * 50 / 1000, 0.0f);
        std::vector<float> warm_out;
        ch.process(std::span<const float>(warm_in), warm_out);

        enc.resetPhase();
        const auto orig = samplePayload(t);
        const auto burst = enc.encode(orig, symbol_ms);

        const uint32_t pad = (kFs * 100u) / 1000u;
        std::vector<float> in;
        in.reserve(2 * pad + burst.size());
        in.insert(in.end(), pad, 0.0f);
        in.insert(in.end(), burst.begin(), burst.end());
        in.insert(in.end(), pad, 0.0f);

        std::vector<float> noisy;
        ch.process(std::span<const float>(in), noisy);

        // Production monitor search: 32-sample coarse step, noise-relative candidate floor.
        const auto dr = det.detectAndDecode(noisy.data(), noisy.size(), symbol_ms, 32, {});
        if (dr.decode.payload.has_value() && payloadsEqual(*dr.decode.payload, orig)) ++ok;
    }
    return static_cast<double>(ok) / static_cast<double>(trials);
}

struct Sweep {
    const char* label;
    bool fading;
    float doppler_hz;
    float delay_ms;
};

// The production monitor, configured exactly as StreamingDecoder's constructor builds it: armed
// only, the 4800-sample armed cadence, EVERY staircase rung scanned in one pass, 32-sample coarse
// step, tail-window + gapless armed sweep, the buffer sized for the slowest rung.
ToneBurstAckMonitor::Config productionMonitorConfig() {
    ToneBurstAckMonitor::Config c;
    c.armed_only = true;
    c.detect_interval_samples = 0;
    c.detect_interval_samples_armed = 4800;
    c.symbol_durations_ms.assign(kStaircaseSymbolMs.begin(), kStaircaseSymbolMs.end());
    c.sweep_step_samples = 32;
    c.tail_window_sweep = true;
    c.gapless_armed_sweep = true;
    uint32_t max_ms = 0;
    for (uint32_t ms : c.symbol_durations_ms) max_ms = std::max(max_ms, ms);
    c.buffer_capacity_samples = static_cast<size_t>(kTotalSymbols) * ((kFs * max_ms) / 1000u) + 4800 + 4800;
    return c;
}

struct MonitorCell {
    int direct = 0;  // detectAndDecode at the known rung on the burst with 100 ms either side
    int mwin = 0;    // the same on the monitor's first full tail window (cadence phase random)
    int ok = 0;      // the sent payload, reported by the callback
    int wrong = 0;   // a different CRC-passing payload reported (accepted by the predicate)
    // PRODUCTION predicate only (monitor_prod), each wrong payload classified by what the sender
    // would do with it: claims a frame the receiver never decoded (data loss), acknowledges less
    // than was received (a resend), or carries the right ARQ state with a wrong command field.
    int hazard = 0, under = 0, wrong_cmd = 0;
    int trials = 0;
};

// What a receiver's tone ACK says at `span` frames in flight, drawn as production forms it: a random
// set of the span's frames decoded, the cumulative point after its in-order prefix, the bitmap of the
// rest from there, a random rung word, the sender's epoch. `received` returns the decoded set.
ToneBurstAckPayload productionPayload(std::mt19937_64& rng, uint16_t base, size_t span,
                                      uint32_t& received) {
    received = static_cast<uint32_t>(rng()) & ((1u << span) - 1u);
    size_t delta = 0;
    while (delta < span && (received >> delta) & 1u) ++delta;
    ToneBurstAckPayload p{};
    p.type = AckType::Ack;
    p.group_seq = static_cast<uint8_t>((base - 1 + delta) & 0x3F);
    p.frame_mask = static_cast<uint16_t>(received >> delta);
    p.rate_hint = static_cast<uint8_t>(rng() & 0x7);
    p.rung_cmd = static_cast<uint8_t>(rng() & 0x3);
    p.move_epoch = 0;
    p.drive_advisory = 0;
    return p;
}

bool payloadsIdentical(const ToneBurstAckPayload& a, const ToneBurstAckPayload& b) {
    return a.type == b.type && a.group_seq == b.group_seq && a.frame_mask == b.frame_mask &&
           a.rate_hint == b.rate_hint && a.rung_cmd == b.rung_cmd && a.move_epoch == b.move_epoch &&
           a.drive_advisory == b.drive_advisory;
}

// The frames a plausible ACK claims delivered, as bits relative to the sender's base.
uint32_t claimedFrames(const ToneBurstAckPayload& p, uint16_t base) {
    const uint32_t delta = static_cast<uint32_t>((p.group_seq - ((base - 1) & 0x3F)) & 0x3F);
    return ((1u << delta) - 1u) | (static_cast<uint32_t>(p.frame_mask) << delta);
}

// One (SNR, rung) cell through the production monitor: 2 s of channel noise before the arm (the
// buffer a real monitor holds when its sender's burst ends), the arm, a random 0.2-1.5 s lead (the
// ACK's arrival uncertainty), the ACK, a 1 s tail; fed in 20 ms chunks as an audio callback does.
// The in-flight span sets the candidate floor (toneAckNoiseRatioFloorFor), the predicate accepts
// any plausible ACK of this span (type ACK, group_seq within the span of the expected one) so a
// wrong CRC-passing decode is counted, as the sender's Connection would take it.
MonitorCell runMonitorCell(const WattersonChannel::Config& cfg, uint32_t symbol_ms, int trials,
                           uint64_t base_seed, float prior_hz, float halfwidth_hz, size_t span,
                           bool production_predicate = false) {
    MonitorCell cell;
    std::mt19937_64 lead_rng(base_seed ^ 0x5EEDu);
    ToneBurstEncoder enc;
    enc.setDiversity(toneDiversityFor(ToneAckBand::Wideband));
    for (int t = 0; t < trials; ++t) {
        WattersonChannel ch(cfg, base_seed + static_cast<uint64_t>(t));
        std::vector<float> warm_in(static_cast<size_t>(kFs) * 50 / 1000, 0.0f), warm_out;
        ch.process(std::span<const float>(warm_in), warm_out);

        enc.resetPhase();
        // The sender's ARQ with `span` frames in flight: its own plausibility test is the predicate.
        ultra::protocol::ARQConfig arq_cfg;
        arq_cfg.window_size = std::max<size_t>(span, 1);
        ultra::protocol::SelectiveRepeatARQ arq(arq_cfg);
        arq.setCallsigns("AAA1", "BBB2");
        arq.setTransmitCallback([](const ultra::Bytes&) {});
        uint32_t received = 0;
        ToneBurstAckPayload orig = samplePayload(t);
        if (production_predicate) {
            for (size_t i = 0; i < span; ++i) arq.sendDataWithFlags(ultra::Bytes(8, static_cast<uint8_t>(i)), 0);
            orig = productionPayload(lead_rng, arq.getTxBaseSeq(), span, received);
        }
        const auto burst = enc.encode(orig, symbol_ms);
        const size_t prearm = 2u * kFs;
        const size_t lead = kFs / 5 + static_cast<size_t>(lead_rng() % (kFs * 13 / 10));
        const size_t tail = kFs;
        std::vector<float> in(prearm + lead + burst.size() + tail, 0.0f);
        std::copy(burst.begin(), burst.end(), in.begin() + static_cast<long>(prearm + lead));
        std::vector<float> rx;
        ch.process(std::span<const float>(in), rx);

        {
            ToneBurstDetector det;
            det.setDiversity(toneDiversityFor(ToneAckBand::Wideband));
            det.setFrequencyPrior(prior_hz, halfwidth_hz);
            const size_t a = prearm + lead - 4800;
            const auto dr = det.detectAndDecode(rx.data() + a, burst.size() + 9600, symbol_ms, 32, {});
            if (dr.decode.payload.has_value() && payloadsEqual(*dr.decode.payload, orig)) ++cell.direct;
            const size_t spp = (kFs * symbol_ms) / 1000u;
            // The monitor's tail window (burst + armed cadence + one symbol) ending a random part of
            // one cadence after the burst: where the first pass that holds the whole ACK sees it.
            const size_t u = static_cast<size_t>(lead_rng() % 4800);
            const size_t win = burst.size() + 4800 + spp;
            // The burst leaves the fading model latencySamples() (18.7 ms) after it went in: a window
            // placed on the input clipped its last symbols in ~19 % of trials.
            const size_t end = prearm + lead + burst.size() + ch.latencySamples() + u;
            const auto dm = det.detectAndDecode(rx.data() + end - win, win, symbol_ms, 32, {});
            if (dm.decode.payload.has_value() && payloadsEqual(*dm.decode.payload, orig)) ++cell.mwin;
        }
        ToneBurstAckMonitor mon(productionMonitorConfig());
        mon.setBand(ToneAckBand::Wideband);
        mon.setInFlightSpanProvider([span] { return span; });
        mon.setAcceptancePredicate([&](const ToneBurstAckPayload& p) {
            if (production_predicate) {
                return p.type == AckType::Ack &&
                       arq.isToneBurstAckPlausible(p.group_seq, p.frame_mask, p.move_epoch);
            }
            const int d = (static_cast<int>(p.group_seq) - static_cast<int>(orig.group_seq) + 64) % 64;
            return p.type == AckType::Ack && (d <= static_cast<int>(span) || d >= 64 - static_cast<int>(span));
        });
        bool got = false, wrong = false;
        mon.setCallback([&](const ToneBurstAckDetection& d) {
            if (production_predicate ? payloadsIdentical(d.payload, orig) : payloadsEqual(d.payload, orig)) {
                got = true;
                return;
            }
            wrong = true;
            if (production_predicate) {
                const uint32_t claimed = claimedFrames(d.payload, arq.getTxBaseSeq());
                if ((claimed & ~received) != 0) ++cell.hazard;
                else if (claimed != received) ++cell.under;
                else ++cell.wrong_cmd;
            }  // a false ACK the predicate would pass: print it whole
            std::fprintf(stderr,
                         "WRONG ACK trial %d (seed %llu) rung %u ms: sent seq %u mask 0x%04X rate %u, "
                         "got type %d seq %u mask 0x%04X rate %u at %u ms, noise ratio %.2f, min conf "
                         "%.2f\n",
                         t, static_cast<unsigned long long>(base_seed + static_cast<uint64_t>(t)),
                         symbol_ms, orig.group_seq, orig.frame_mask, orig.rate_hint,
                         static_cast<int>(d.payload.type), d.payload.group_seq, d.payload.frame_mask,
                         d.payload.rate_hint, d.symbol_ms_used, d.noise_ratio,
                         d.min_symbol_confidence);
        });
        constexpr size_t kChunk = kFs / 50;
        size_t pos = 0;
        auto feed = [&](size_t until) {
            while (pos < until && !got && !wrong) {
                const size_t n = std::min(kChunk, until - pos);
                mon.setFrequencyPrior(prior_hz, halfwidth_hz);
                mon.feedAudio(rx.data() + pos, n);
                pos += n;
            }
        };
        feed(prearm);
        mon.arm(rx.size() - prearm);
        feed(rx.size());
        cell.ok += got ? 1 : 0;
        cell.wrong += wrong ? 1 : 0;
        ++cell.trials;
    }
    return cell;
}

}  // namespace

// MONITOR mode: per-rung success through the PRODUCTION monitor (see runMonitorCell).
//   measure_ack_staircase monitor <trials> <awgn|good|moderate> <snr_lo> <snr_hi> <step>
//                                 <cfo_hz> <prior_halfwidth_hz> <span> [rung_ms ...]
int runMonitor(int argc, char** argv, bool production_predicate = false) {
    const int trials = argc > 2 ? std::atoi(argv[2]) : 100;
    const std::string chan = argc > 3 ? argv[3] : "awgn";
    const float lo = argc > 4 ? static_cast<float>(std::atof(argv[4])) : -8.0f;
    const float hi = argc > 5 ? static_cast<float>(std::atof(argv[5])) : 6.0f;
    const float step = argc > 6 ? static_cast<float>(std::atof(argv[6])) : 1.0f;
    const float cfo = argc > 7 ? static_cast<float>(std::atof(argv[7])) : 0.0f;
    const float hw = argc > 8 ? static_cast<float>(std::atof(argv[8])) : 0.0f;
    const size_t span = argc > 9 ? static_cast<size_t>(std::atoi(argv[9])) : 16;
    std::vector<uint32_t> rungs;
    for (int i = 10; i < argc; ++i) rungs.push_back(static_cast<uint32_t>(std::atoi(argv[i])));
    if (rungs.empty()) rungs.assign(kStaircaseSymbolMs.begin(), kStaircaseSymbolMs.end());
    const bool fading = chan != "awgn";
    std::printf("PRODUCTION MONITOR  channel=%s trials/cell=%d cfo=%.1f Hz prior half-width=%.1f Hz "
                "span=%zu (floor %.2f)\n", chan.c_str(), trials, cfo, hw, span,
                toneAckNoiseRatioFloorFor(span, hw, true));
    std::printf("%8s", "SNR dB");
    for (uint32_t ms : rungs) std::printf("  %6u ms (wrong)", ms);
    std::printf("\n");
    for (float snr = lo; snr <= hi + 1e-3f; snr += step) {
        WattersonChannel::Config cfg;
        cfg.snr_db = snr;
        cfg.sample_rate = kFs;
        cfg.fading_enabled = fading;
        cfg.multipath_enabled = fading;
        cfg.doppler_spread_hz = chan == "moderate" ? 0.5f : 0.1f;
        cfg.delay_spread_ms = chan == "moderate" ? 1.0f : 0.5f;
        cfg.noise_enabled = true;
        cfg.cfo_enabled = cfo != 0.0f;
        cfg.cfo_hz = cfo;
        std::printf("%8.1f", snr);
        for (size_t i = 0; i < rungs.size(); ++i) {
            const auto c = runMonitorCell(cfg, rungs[i], trials, 0xACE0u + i * 977u, cfo, hw, span,
                                          production_predicate);
            std::printf("  %8.1f%% (%3d) [direct %5.1f%% mwin %5.1f%%]", 100.0 * c.ok / std::max(1, c.trials), c.wrong,
                        100.0 * c.direct / std::max(1, c.trials), 100.0 * c.mwin / std::max(1, c.trials));
            if (production_predicate) {
                std::printf(" {hazard %d under %d cmd %d}", c.hazard, c.under, c.wrong_cmd);
            }
        }
        std::printf("\n");
        std::fflush(stdout);
    }
    return 0;
}

// BENCH mode: CPU of one production monitor detection pass per rung (the production tail
// window: one burst + the 100 ms armed cadence + one symbol; 32-sample coarse sweep), on
// noise-only audio — the steady state of an armed monitor waiting for an ACK.
int runBench(bool diversity, float halfwidth_hz) {
    ToneBurstDetector det;
    det.setDiversity(diversity);
    det.setFrequencyPrior(0.0f, halfwidth_hz);
    std::mt19937 rng(7);
    std::normal_distribution<float> n01(0.0f, 0.1f);
    const uint32_t rungs[] = {12, 25, 50, 100};
    double pass_ms = 0.0;
    for (uint32_t ms : rungs) {
        const uint32_t spp = (kFs * ms) / 1000u;
        const size_t window = static_cast<size_t>(kTotalSymbols) * spp + 4800 + spp;
        std::vector<float> x(window);
        for (float& v : x) v = n01(rng);
        const int reps = (ms >= 50) ? 10 : 40;
        const auto t0 = std::chrono::steady_clock::now();
        for (int r = 0; r < reps; ++r) {
            (void)det.detectAndDecode(x.data(), x.size(), ms, 32, {});
        }
        const double per =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                .count() / reps;
        pass_ms += per;
        std::printf("  %3u ms rung: window=%zu  hypotheses=%d  %.2f ms/pass\n", ms, window,
                    2 * ToneBurstDetector::frequencyHypothesesPerSide(halfwidth_hz, ms) + 1, per);
    }
    std::printf("  one armed pass (all rungs): %.2f ms -> %.1f %% of one core at the 100 ms "
                "armed cadence (diversity=%d, prior half-width %.1f Hz)\n", pass_ms,
                pass_ms / 100.0 * 100.0, diversity ? 1 : 0, halfwidth_hz);
    return 0;
}

// ANALYZE mode: replay one ACK from a recording (ultra_gui -rec / gui_qso_scenario.sh --record,
// float32 mono 48 kHz) — run the production detectAndDecode over a window around `start`,
// then print, per symbol at the detected timing, the four tone magnitudes on each subband
// next to the tone the given payload SHOULD carry. A wrong symbol with a strong expected tone
// on one subband points at the combiner; both subbands weak at that tone = a channel null.
int runAnalyze(int argc, char** argv) {
    if (argc < 6) {
        std::fprintf(stderr, "analyze FILE.f32 START_SAMPLE SYMBOL_MS GROUP_SEQ [MASK] [RATE_HINT] "
                             "[CFO_PRIOR_HZ] [HALFWIDTH_HZ]\n");
        return 2;
    }
    std::FILE* f = std::fopen(argv[2], "rb");
    if (!f) { std::fprintf(stderr, "cannot open %s\n", argv[2]); return 2; }
    const long start = std::atol(argv[3]);
    const uint32_t ms = static_cast<uint32_t>(std::atoi(argv[4]));
    ToneBurstAckPayload p{};
    p.group_seq = static_cast<uint8_t>(std::atoi(argv[5]));
    p.frame_mask = static_cast<uint16_t>(argc > 6 ? std::strtol(argv[6], nullptr, 0) : 0);
    p.rate_hint = static_cast<uint8_t>(argc > 7 ? std::atoi(argv[7]) : 0);
    p.type = AckType::Ack;
    const float prior = argc > 8 ? static_cast<float>(std::atof(argv[8])) : 0.0f;
    const float halfw = argc > 9 ? static_cast<float>(std::atof(argv[9])) : 0.0f;
    const uint32_t spp = (kFs * ms) / 1000u;
    const size_t burst = static_cast<size_t>(kTotalSymbols) * spp;
    const long lead = static_cast<long>(4 * spp);
    std::vector<float> x(burst + 8 * spp);
    std::fseek(f, (start - lead) * static_cast<long>(sizeof(float)), SEEK_SET);
    const size_t got = std::fread(x.data(), sizeof(float), x.size(), f);
    std::fclose(f);
    x.resize(got);
    ToneBurstDetector det;
    det.setFrequencyPrior(prior, halfw);
    const auto r = det.detectAndDecode(x.data(), x.size(), ms, 32, {});
    std::printf("detectAndDecode: sync=%d crc=%d offset=%zu (abs %ld) peak=%.1f noise_ratio=%.2f "
                "hyps=%d cfo=%.2f\n",
                r.sync_acquired ? 1 : 0, r.decode.stats.crc_ok ? 1 : 0, r.detected_offset_samples,
                start - lead + static_cast<long>(r.detected_offset_samples),
                r.costas_correlation_peak, r.costas_noise_ratio, r.frequency_hypotheses,
                r.detected_frequency_offset_hz);
    if (r.decode.payload) {
        std::printf("decoded: group_seq=%u mask=0x%04X rate_hint=%u\n",
                    static_cast<unsigned>(r.decode.payload->group_seq),
                    static_cast<unsigned>(r.decode.payload->frame_mask),
                    static_cast<unsigned>(r.decode.payload->rate_hint));
    }
    std::vector<uint8_t> expect(kCostasPattern.begin(), kCostasPattern.end());
    const auto pay = encodePayloadDibits(p);
    expect.insert(expect.end(), pay.begin(), pay.end());
    const size_t off = r.detected_offset_samples;
    int wrong = 0;
    std::printf("sym exp | A: t0 t1 t2 t3 | B: t0 t1 t2 t3 | dec\n");
    for (size_t s = 0; s < expect.size() && off + (s + 1) * spp <= x.size(); ++s) {
        const float* w = x.data() + off + s * spp;
        const auto a = ToneBurstDetector::toneMagnitudes(w, spp, false, r.detected_frequency_offset_hz);
        // subband B alone: total minus A, in power
        const auto ab = ToneBurstDetector::toneMagnitudes(w, spp, true, r.detected_frequency_offset_hz);
        float conf = 0.0f;
        const uint8_t dec = ToneBurstDetector::demapDibit(ab, conf);
        if (dec != expect[s]) ++wrong;
        std::printf("%3zu  %u  |", s, static_cast<unsigned>(expect[s]));
        for (int k = 0; k < 4; ++k) std::printf(" %5.0f", a[k]);
        std::printf(" |");
        for (int k = 0; k < 4; ++k) {
            const float b2 = std::max(0.0f, ab[k] * ab[k] - a[k] * a[k]);
            std::printf(" %5.0f", std::sqrt(b2));
        }
        std::printf(" |  %u%s\n", static_cast<unsigned>(dec), dec != expect[s] ? "  <-- WRONG" : "");
    }
    std::printf("wrong symbols: %d of %zu\n", wrong, expect.size());
    return 0;
}

// SCAN mode: decode every ACK in a recording (e.g. a station's TX recording) — sliding windows
// of one burst + 2 symbols, step half a burst; prints each new decoded payload and its position.
int runScan(int argc, char** argv) {
    if (argc < 4) { std::fprintf(stderr, "scan FILE.f32 SYMBOL_MS\n"); return 2; }
    std::FILE* f = std::fopen(argv[2], "rb");
    if (!f) { std::fprintf(stderr, "cannot open %s\n", argv[2]); return 2; }
    std::vector<float> x;
    float buf[65536];
    size_t n;
    while ((n = std::fread(buf, sizeof(float), 65536, f)) > 0) x.insert(x.end(), buf, buf + n);
    std::fclose(f);
    const uint32_t ms = static_cast<uint32_t>(std::atoi(argv[3]));
    const uint32_t spp = (kFs * ms) / 1000u;
    const size_t burst = static_cast<size_t>(kTotalSymbols) * spp;
    const size_t win = burst + 4 * spp;
    ToneBurstDetector det;
    long last = -1000000;
    for (size_t a = 0; a + win <= x.size(); a += burst / 2) {
        const auto r = det.detectAndDecode(x.data() + a, win, ms, 32, {});
        if (!r.decode.stats.crc_ok || !r.decode.payload) continue;
        const long pos = static_cast<long>(a + r.detected_offset_samples);
        if (pos - last < static_cast<long>(burst / 2)) continue;
        last = pos;
        std::printf("ACK at %ld: group_seq=%u mask=0x%04X rate_hint=%u adv=%u epoch=%u\n", pos,
                    static_cast<unsigned>(r.decode.payload->group_seq),
                    static_cast<unsigned>(r.decode.payload->frame_mask),
                    static_cast<unsigned>(r.decode.payload->rate_hint),
                    static_cast<unsigned>(r.decode.payload->drive_advisory),
                    static_cast<unsigned>(r.decode.payload->move_epoch));
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "scan") == 0) return runScan(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "analyze") == 0) return runAnalyze(argc, argv);
    if (argc > 1 && std::strcmp(argv[1], "monitor") == 0) return runMonitor(argc, argv);
    // monitor_prod: the same, with production's ACK (a random decoded set of the span, a random rung
    // word) and production's predicate (the sender's SelectiveRepeatARQ::isToneBurstAckPlausible
    // with `span` frames in flight); every field must match, and each wrong ACK is classified.
    if (argc > 1 && std::strcmp(argv[1], "monitor_prod") == 0) return runMonitor(argc, argv, true);
    if (argc > 1 && std::strcmp(argv[1], "bench") == 0) {
        const float w = (argc > 2) ? static_cast<float>(std::atof(argv[2])) : 0.0f;
        std::printf("bench, diversity OFF\n"); runBench(false, w);
        std::printf("bench, diversity ON\n");  return runBench(true, w);
    }
    const int trials = (argc > 1) ? std::atoi(argv[1]) : 24;
    const bool fading_only = (argc > 2) && std::atoi(argv[2]) != 0;
    const float snr_lo = (argc > 3) ? static_cast<float>(std::atof(argv[3])) : -10.0f;
    const float snr_hi = (argc > 4) ? static_cast<float>(std::atof(argv[4])) : 26.0f;
    const bool diversity = (argc > 5) ? std::atoi(argv[5]) != 0 : toneDiversityFor(ToneAckBand::Wideband);
    const int rung_sel = (argc > 6) ? std::atoi(argv[6]) : 0;
    const float cfo_hz = (argc > 7) ? static_cast<float>(std::atof(argv[7])) : 0.0f;
    const float prior_err_hz = (argc > 8) ? static_cast<float>(std::atof(argv[8])) : 0.0f;
    const float prior_w_hz = (argc > 9) ? static_cast<float>(std::atof(argv[9])) : 0.0f;
    const bool use_prior = argc > 8;
    const int first_d = (rung_sel == 2) ? 3 : (rung_sel == 3) ? 2 : 0;
    const int n_durations = (rung_sel == 1) ? 2 : (rung_sel == 3) ? 3 : 5;
    const uint32_t durations[] = {kSymbolMsHighSNR, kSymbolMsMidSNR, kSymbolMsLowSNR,
                                  kSymbolMsMargSNR, kSymbolMsWeakSNR};
    // ITU-R F.1487 "Good" is the class the staircase's fading edge is for.
    const Sweep sweeps[] = {
        {"AWGN  (fading_present=false)", false, 0.0f, 0.0f},
        {"GOOD  (fading_present=true)", true, 0.1f, 0.5f},
        {"MODERATE (fading_present=true)", true, 0.5f, 1.0f},
    };

    std::printf("Tone-burst ACK staircase — MEASURED on the honest in-band SNR scale\n");
    std::printf("trials/cell=%d  target success=%.0f%%  diversity=%s  cfo=%.1f Hz  prior=%s\n",
                trials, kEdgeTargetSuccess * 100, diversity ? "ON (two subbands)" : "OFF", cfo_hz,
                use_prior ? "cfo+err" : "none (0 Hz, no search)");
    if (use_prior) std::printf("prior error %+.1f Hz, search half-width %.1f Hz\n", prior_err_hz, prior_w_hz);
    std::printf("(SNR is the CHANNEL GENERATOR's setting — an external reference, not a\n"
                " modem estimate, so this result cannot inherit an estimator's calibration)\n\n");

    for (const auto& sw : sweeps) {
        if (fading_only && !sw.fading) continue;
        std::printf("=== %s ===\n", sw.label);
        std::printf("%8s", "SNR dB");
        for (int i = first_d; i < n_durations; ++i) std::printf("%9u", durations[i]);
        std::printf("   <- symbol_ms\n");

        // Track, per duration, the lowest SNR meeting the target.
        double edge[5];
        for (int i = 0; i < 5; ++i) edge[i] = 1e9;

        for (float snr = snr_lo; snr <= snr_hi; snr += 2.0f) {
            WattersonChannel::Config cfg;
            cfg.snr_db = snr;
            cfg.sample_rate = kFs;
            cfg.fading_enabled = sw.fading;
            cfg.multipath_enabled = sw.fading;
            cfg.doppler_spread_hz = sw.doppler_hz;
            cfg.delay_spread_ms = sw.delay_ms;
            cfg.noise_enabled = true;
            cfg.cfo_enabled = (cfo_hz != 0.0f);
            cfg.cfo_hz = cfo_hz;

            std::printf("%8.0f", snr);
            for (int i = first_d; i < n_durations; ++i) {
                const double p = runCell(cfg, durations[i], trials, 0xACE0u + i * 977u, diversity,
                                         use_prior ? cfo_hz + prior_err_hz : 0.0f,
                                         use_prior ? prior_w_hz : 0.0f);
                std::printf("%8.1f%%", p * 100.0);
                if (p >= kEdgeTargetSuccess && snr < edge[i]) edge[i] = snr;
            }
            std::printf("\n");
            std::fflush(stdout);
        }

        std::printf("\n  MEASURED EDGES (lowest SNR clearing %.0f%%):\n", kEdgeTargetSuccess * 100);
        for (int i = first_d; i < n_durations; ++i) {
            if (edge[i] > 1e8) std::printf("    %3u ms : never reached in the swept range\n", durations[i]);
            else               std::printf("    %3u ms : %+.0f dB\n", durations[i], edge[i]);
        }
        std::printf("\n  => symbolMsForSNR should return the SHORTEST duration whose edge "
                    "(+%.0f dB margin) <= snr.\n     Current table (%s):", kAckEdgeMarginDb,
                    sw.fading ? "fading" : "AWGN");
        for (float s = -20.0f; s <= 30.0f; s += 0.5f) {
            const uint32_t here = symbolMsForSNR(s, sw.fading);
            if (s == -20.0f || here != symbolMsForSNR(s - 0.5f, sw.fading)) {
                std::printf("  %u ms from %+.1f dB", here, s);
            }
        }
        std::printf("\n\n");
    }
    return 0;
}
