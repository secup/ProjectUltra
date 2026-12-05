#pragma once

#include "protocol/frame_v2.hpp"
#include "ultra/types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ultra::replay {

struct ModeSpec {
    int64_t t_ms = 0;
    protocol::WaveformMode waveform = protocol::WaveformMode::MC_DPSK;
    bool has_waveform = false;
    Modulation modulation = Modulation::DQPSK;
    bool has_modulation = false;
    CodeRate code_rate = CodeRate::R1_4;
    bool has_code_rate = false;
    int cw_count = 1;
    bool has_cw_count = false;
    bool connected = false;
    bool has_connected = false;
    float cfo_hz = 0.0f;
    bool has_cfo_hz = false;
    int burst_group_size = 8;
    bool has_burst_group_size = false;
    std::string source_event;
    std::string note;
};

struct FrameObservation {
    enum class Origin {
        Live,
        Replay,
    };

    Origin origin = Origin::Live;
    int64_t t_ms = -1;
    int frame_seq = -1;
    bool has_frame_seq = false;
    bool decode_failed = false;
    ModeSpec mode;
    std::string frame_type;
    int frame_bytes = -1;
    int payload_len = -1;
    int total_cw = -1;
    int cw_ok = -1;
    int cw_failed = -1;
    std::optional<float> snr_db;
    std::optional<float> fading_index;
    std::optional<float> sync_corr;
    std::optional<float> cfo_hz;
    std::optional<float> llr_abs_mean;
    // FNV-1a 64 of the decoded frame bytes (replay frames only; empty for live
    // journal frames, which carry no payload). tools/replay_corpus.sh fingerprints it.
    std::string payload_hash;
    // A burst-group member: the group's sequence and the member's index (-1 otherwise).
    int burst_group = -1;
    int burst_index = -1;
    std::string source_event;
};

// What the station's protocol layer did to its modem, in time order: the replay runner applies
// these to its ModemEngine the way StationCore / wireModemToProtocol do in ultra_gui and ultra_tnc.
// Parsed from the journal (session.state, waveform.negotiated, ping.tx) and from the "replay"
// events tools/make_replay_bundle.sh adds from the station's GUI log (phy_mask, handshake.confirmed,
// connect_waveform, waveform.crossing, tone_ack.arm), which the journal does not record.
struct StationAction {
    enum class Kind {
        ConnectionState,     // state: protocol::ConnectionState as int
        Waveform,            // the negotiated waveform (setModeNegotiatedCallback)
        DataMode,            // modulation/rate/cw (setDataModeChangedCallback)
        PongSent,            // the responder PONGed: bare-chirp PING reception off
        PhyMask,             // PHY_MASK_V1 negotiated: carrier-LDPC interleaver
        HandshakeConfirmed,  // setHandshakeComplete(true)
        ConnectWaveform,     // CONNECT retries moved to 16-FSK (MFSK) or back (MC_DPSK)
        Crossing,            // waveform follow: crossConnectedWaveform
        ToneAckArm,          // the sender armed its tone-ACK monitor (Connection, after a burst)
        RxRungPrior,         // the rung the station's tone ACK commanded (enabled; else none)
    };
    int64_t t_ms = 0;
    Kind kind = Kind::ConnectionState;
    int state = 0;
    bool enabled = false;
    protocol::WaveformMode waveform = protocol::WaveformMode::MC_DPSK;
    bool has_waveform = false;
    Modulation modulation = Modulation::DQPSK;
    bool has_modulation = false;
    CodeRate code_rate = CodeRate::R1_4;
    bool has_code_rate = false;
    int cw_count = 0;
    uint32_t window_ms = 0;
    std::string source_event;
};

struct ParsedTimeline {
    ModeSpec initial_mode;
    bool initial_mode_assumed = true;
    std::vector<ModeSpec> mode_events;
    std::vector<StationAction> actions;
    std::vector<FrameObservation> live_frames;
    std::vector<std::string> warnings;
};

std::string compactModeLabel(const ModeSpec& mode);
std::string frameOutcomeLabel(const FrameObservation& frame);

std::optional<protocol::WaveformMode> parseWaveformMode(std::string value);
std::optional<Modulation> parseModulation(std::string value);
std::optional<CodeRate> parseCodeRate(std::string value);

ModeSpec mergeMode(const ModeSpec& base, const ModeSpec& patch);
ParsedTimeline parseEventTimeline(const std::string& jsonl,
                                  const ModeSpec& manifest_initial,
                                  bool manifest_initial_available);

// The station's RX rung priors (INV-DESC-RUNG-PRIOR-001: the rung each of its tone ACKs
// commanded), merged into the timeline's actions in time order, from its GUI log (the bundle's
// logs/gui_debug.log, on the same log clock as the station actions): the "RX rung prior:" lines
// of builds since 2026-12-05, else - an older recording - each ACK's command rebuilt from the
// verdict logged with it ("LATENT-RATE idx A -> B", "RX-AUTHORITY FINAL hold idx H") and the
// ACK's low three command bits ("ToneBurstAck encoded: ... rate_hint=R"). An old-format prior
// carries no codeword count (cw_count 0): the replay gives it the rung's frame layout on the
// session waveform. Returns the number of actions added.
size_t appendRxRungPriorActionsFromGuiLog(const std::string& gui_log, ParsedTimeline& timeline);

} // namespace ultra::replay
