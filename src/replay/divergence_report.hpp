#pragma once

#include "replay/event_timeline.hpp"
#include "gui/modem/hypothesis_ledger.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace ultra::replay {

// One detection of the tone-ACK monitor (waveform::tone_burst_ack::ToneBurstAckDetection), its
// integer fields only: what the detector decided - the decoded word, the rung it decoded at, the
// burst's position - not its float measurements (peak, noise ratio, symbol confidence, carrier
// offset and prior), which a change in how they are computed can move without changing a decision.
struct ToneAckObservation {
    // Replay time of the fed block during which the monitor reported it (JSON only).
    int64_t t_ms = -1;
    // detected_stream_offset: the burst's first Costas sample, counted in samples fed to the
    // detecting decoder's monitor.
    uint64_t stream_offset = 0;
    bool nack = false;
    int group_seq = 0;
    int frame_mask = 0;
    int rate_hint = 0;
    int rung_cmd = 0;
    int drive_advisory = 0;
    int move_epoch = 0;
    int symbol_ms = 0;
    int hamming_corrected_blocks = 0;
};

struct ReplayTimeline {
    std::vector<ModeSpec> mode_events;
    std::vector<FrameObservation> frames;
    // Every tone-ACK detection in detection order (each one is also a TONE_ACK / TONE_NACK
    // entry of `frames`).
    std::vector<ToneAckObservation> tone_acks;
    std::vector<std::string> warnings;
    // The receiver's hypothesis ledger at the end of the replay (INV-RX-HYPOTHESIS-001).
    ultra::gui::HypothesisTotals hypotheses{};
};

enum class MatchKind {
    Exact,
    Divergent,
    LiveOnly,
    ReplayOnly,
};

struct DivergenceRow {
    MatchKind kind = MatchKind::Exact;
    int frame_seq = -1;
    bool has_frame_seq = false;
    FrameObservation live;
    bool has_live = false;
    FrameObservation replay;
    bool has_replay = false;
    std::string reason;
};

struct DivergenceSummary {
    size_t live_frames = 0;
    size_t replay_frames = 0;
    size_t comparable_live_frames = 0;
    size_t comparable_replay_frames = 0;
    size_t exact_matches = 0;
    size_t divergent = 0;
    size_t live_only = 0;
    size_t replay_only = 0;
    size_t unkeyed_live = 0;
    size_t unkeyed_replay = 0;
};

struct DivergenceReport {
    DivergenceSummary summary;
    std::vector<DivergenceRow> rows;
    std::vector<ModeSpec> live_mode_events;
    std::vector<ModeSpec> replay_mode_events;
    // Every replay frame in decode order, keyed or not (decode failures and PINGs carry no
    // sequence, so `rows` leaves them out). The JSON report's "replay_frames" array; the
    // corpus fingerprint (tools/replay_corpus.sh) is built from it.
    std::vector<FrameObservation> replay_frames;
    // The replay's tone-ACK detections in order: the JSON report's "tone_ack_detections" array,
    // fingerprinted after the frames.
    std::vector<ToneAckObservation> tone_ack_detections;
    std::vector<std::string> warnings;
    // The replay receiver's hypothesis ledger: the JSON report's "hypotheses" object (timings vary
    // run to run, so the corpus fingerprint leaves it out).
    ultra::gui::HypothesisTotals hypotheses{};
};

DivergenceReport compareTimelines(const ParsedTimeline& live,
                                  const ReplayTimeline& replay);
std::string renderTextReport(const DivergenceReport& report);
std::string renderJsonReport(const DivergenceReport& report);

} // namespace ultra::replay
