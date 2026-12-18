#pragma once

// One file transfer between two whole stations over the simulated air (docs/design/tools.md,
// transfer_sweep): the sender, A or B, has a file queued and calls the other; or one of the short
// call study's contention scenes (scene.hpp), every caller with its own file. The run ends once
// every call's ends have their verdicts and have hung up (or kIdleWithinS after the last
// verdict), when the callers' calls fail, or at the timeout.

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_core.hpp"
#include "phy/robust_family.hpp"
#include "rate/ofdm_controller.hpp"
#include "sim/air.hpp"
#include "sim/level_profile.hpp"
#include "sim/path.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/audit.hpp"
#include "transfer_sweep/scene.hpp"
#include "transfer_sweep/study.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

// One direction of the air: its sender's PEP over its receiver's noise in 3 kHz, and the level
// script added to it over air time. The script runs on the air's clock, t = 0 at the air's first
// sample, just after the call is placed (sim::PairConfig::level): paired runs see the same level
// at the same air time whatever either station sends.
struct PathSetting {
    double snr_db = -10.0;
    sim::LevelProfile level;  // none: snr_db throughout
};

struct SlowFade {
    double sigma_db;
    double tau_s;
};

struct TransferCell {
    std::array<PathSetting, 2> paths;  // A to B, then B to A
    std::size_t sender = 0;  // the station that calls and sends the file; the other takes it
    std::optional<sim::FadingProfile> fading;  // none: AWGN, both ways
    Radios radios;
    std::size_t file_bytes = 1024;
    double timeout_s = 1800.0;
    RungCode first_rung{1};
    // The receiver's OFDM rung commands (engine::StationSettings::ofdm_rate): none, the OFDM
    // controller wishes nothing.
    std::optional<rate::OfdmRatePolicy> ofdm_rate;
    // Whether the receiver commands the sender's rung at all (engine::StationSettings::
    // receiver_commands): off in the hold arm, so neither controller commands and the sender moves
    // only on its own recovery; a script's wishes still go out.
    bool receiver_commands = true;
    // The short calls each station tries (engine::StationSettings::short_attempts): a caller's,
    // then a station that only answers. 0 for both: the full Connect alone.
    std::array<int, 2> short_attempts{};
    // Both stations' OFDM window cap (engine::StationSettings::ofdm_window_cap, the W
    // measurement's seam; whole calls' --ofdm-window): none, the geometry's window.
    std::optional<std::size_t> ofdm_window_cap;
    Contention contention = Contention::None;
    std::optional<SlowFade> slow_fade;  // a whole call's reciprocal level, drawn before the call
    std::vector<engine::ScriptedWish> wishes;  // at the file receiver only
};

// The transfer by its two ends' roles, whichever station plays each (TransferCell::sender).
// Frames of one robust modem: found (an event at a chirp) and of them decoded.
struct FrameCount {
    int found = 0;
    int decoded = 0;
};

// The caller's effective selection when the answerer picks, and the first DATA
// key-down it actually reported. Either can be absent at the timeout.
struct CallStart {
    RungCode picked_rung = kNoRung;
    RungCode first_sent_rung = kNoRung;
};

CallStart callStart(RungCode initial, std::span<const engine::StationEvent> caller);

struct TransferResult {
    CallStart start;
    double elapsed_s = 0.0;  // call start through both verdicts, or the timeout
    // The only success: the receiver took a file equal to the sender's, the sender had it
    // acknowledged (FileSent), and neither end reported TransferFailed, by the timeout.
    bool delivered = false;
    bool sender_sent = false;
    bool receiver_received = false;
    bool sender_failed = false;       // TransferFailed or CallFailed at the sender
    bool sender_call_failed = false;  // CallFailed: the handshake never connected
    bool receiver_failed = false;     // TransferFailed at the receiver: its file never completed
    bool file_matches = false;        // what the receiver took equals what the sender queued
    // On the air, in seconds from the call: the sender's Connected, the receiver's
    // FileReceived, the sender's FileSent.
    double connected_s = 0.0;
    double received_s = 0.0;
    double sent_s = 0.0;
    // Why each end's transfer failed (its first TransferFailed's transfer_end; None: it did not,
    // or the call failed), when, and when it last heard its peer: the sender an answered ACK, the
    // receiver a decoded frame. -1: never.
    engine::TransferEnd sender_end = engine::TransferEnd::None;
    engine::TransferEnd receiver_end = engine::TransferEnd::None;
    double sender_failed_s = -1.0;
    double receiver_failed_s = -1.0;
    double sender_last_decoded_s = -1.0;
    double receiver_last_decoded_s = -1.0;
    double sender_last_answered_s = -1.0;
    // The sender's ACK windows (AckHeard): all, with a word decoded, answered; set too late to
    // search (a fault); its key-downs since its last answered ACK; and the starts of decoded words
    // that answered nothing (a fault of the call's logic, not the channel).
    int sender_ack_windows = 0;
    int sender_ack_decoded = 0;
    int sender_ack_answered = 0;
    int sender_ack_late = 0;
    int sender_keydowns_since_answered = 0;
    std::vector<double> sender_unanswered_s;
    int sender_keydowns = 0;    // the sender's: CONNECTs, bursts, its Disconnect
    int receiver_keydowns = 0;  // the receiver's: CONNECT_ACKs and ACKs
    // The robust frames the receiver found and decoded, one row per robust modem
    // (phy::kRobustModulations' order: DQPSK, spread).
    std::array<FrameCount, phy::kRobustModulations.size()> receiver_frames{};
    // The file receiver's call trace (engine/call_trace.hpp), in order: what climbsOf reads.
    std::vector<engine::CallTrace> receiver_trace;
    // Every call of the cell's scene as the short call study scores it, the scene's order (the
    // fields above are its first call's).
    std::vector<StudyCall> calls;
};

// The file call `call` of the trial on `seed` sends: random bytes, call 0's from the seed as
// before, call 1's from its own stream of the same seed (a trial's call 1 was once seed + 1's,
// the next trial's call 0: Codex on fe211762). Call 1's stream is call 0's of the seed XOR a
// constant with its top bit set (0xd6538bfcf035d0f9), so among seeds below 2^63, every registered
// range, no trial's call 1 sends another trial's call 0 file. Scenes have at most two calls.
std::vector<std::uint8_t> callFile(std::size_t bytes, std::uint64_t seed, std::size_t call);
using FileSource = decltype(callFile);

// The file's bits over the sender's Connected to its FileSent: the sender's whole transfer, every
// resend and turnaround in it (v1's gate reported the same span). 0 unless delivered.
double goodputBps(const TransferResult& result, std::size_t file_bytes);

// Each station's radio and card, A first: half the dial and clock offsets off, A's side (A, C)
// below and B's (B, D) above.
std::vector<sim::StationConfig> configsOf(const TransferCell& cell, std::size_t stations);

// The air a cell's calls run on between `clients` (A's, B's, ...): every station hears every
// other, a station of A's side (sideOf) on paths[0] and of B's on paths[1], all on the cell's
// fading, each pair its own path ("path i->j") from `seed`.
sim::Air airOf(const TransferCell& cell, std::span<sim::CardClient* const> clients,
               std::uint64_t seed);

struct RunAudit {
    Ceilings limits;
    std::ostream* timeline;
    AuditResult result{};
    StreamLayout stream{};
};

// A source supplies exactly cell.file_bytes for each caller. All CLI modes use callFile.
TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed,
                           std::vector<Record>* log = nullptr, RunAudit* audit = nullptr,
                           FileSource& source = callFile);

}  // namespace ultra::sweep
