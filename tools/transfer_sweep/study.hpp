#pragma once

// Each call's outcome as the short call study scores it (docs/study/short_call, questions 3-5):
// what the stations' events and taken files say about one call of a scene, and the CSV line a
// transfer_sweep run appends per call with --outcomes (docs/design/tools.md, transfer_sweep).

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "sync/chirp.hpp"
#include "transfer_sweep/scene.hpp"
#include "transfer_sweep/sent_data.hpp"
#include "wire/station.hpp"

namespace ultra::sweep {

// One station's run, for scoring the calls it was in.
struct StationRun {
    wire::StationHash hash;
    int short_attempts = 0;
    double clock_ppm = 0.0;        // its card's: its events' times on the air (airSeconds)
    double played_s = 0.0;         // its card's audio that was not silence
    SampleTime input_latency = 0;  // air sample j reaches its input stream at j + this
    std::vector<engine::StationEvent> events{};      // in poll order
    std::vector<std::vector<std::uint8_t>> taken{};  // every file it took, in order
    // Its control key-downs as the engine traced them (KeyedSpan, Control), in order: each one's
    // first frame sample on the air (`begin`) and its frames' end (`at`, its ControlSent's).
    std::vector<engine::CallTrace> control_spans{};
};

// Frame 3 or 4 of a short exchange: the reading the receiver named the frame's code from (the
// bit information of the signature it answered), the code named and the code sent (air bits), and
// whether the frame's receiver decoded it. Its chirp was named from that signature's channel SNR
// (session's nameChirp); a decoded frame says which chirp it was heard behind.
struct NamedFrame {
    double reading = 0.0;
    std::size_t named_air_bits = 0;
    std::size_t sent_air_bits = 0;
    bool decoded = false;
    double chirp_reading_db = 0.0;
    std::optional<sync::ChirpLength> heard_chirp;
    // The frame's first sample on the air, on its sender's clock (0 if never keyed): a pair's
    // arms keyed it alike when these match.
    SampleTime keyed_at = 0;
};

struct StudyCall {
    // Question 4's whole predicate: the checks below all held and the caller had its file
    // acknowledged.
    bool delivered = false;
    std::optional<double> time_s;  // the caller's FileSent on the air, when delivered
    bool fallback = false;         // a short attempt failed and the full Connect went out
    bool short_done = false;       // the caller connected through the short exchange
    bool first_burst = false;      // the caller's DATA went out before it connected
    // Both ends' Connected agree on seq, first rung and code, and on a short call: but after a
    // first burst the callee may have connected on it and the caller by the full Connect.
    bool same_setup = false;
    bool caller_identified = false;  // the callee had the caller's proof in time (identifiedInTime)
    std::optional<CallerProof> identified;  // that call's proof on the callee's clock
    bool transfer_ident = false;       // a public caller Ident while the file is still in flight
    bool reached_intended = false;     // only the callee connected to the caller
    bool delivered_once = false;       // the callee took the caller's file exactly once
    bool early_filesent = false;       // the caller's FileSent came before the callee's file
    bool idle_60s = false;             // both ends hung up within 60 s of the caller's FileSent
    std::size_t unintended_bytes = 0;  // the caller's file as taken by any other station
    bool false_filesent = false;       // FileSent for a file the callee never took
    int ident_rekeys = 0;              // the caller's Idents past its first
    int retries = 0;                   // the caller's calls past its first
    double airtime_caller_s = 0.0;
    double airtime_callee_s = 0.0;
    std::optional<NamedFrame> frame3;  // the caller's ShortConnect
    std::optional<NamedFrame> frame4;  // the callee's ShortConnectAck
    // The first data burst, the caller's first key-down carrying DATA, after it connected or as
    // its first burst: the call's first rung, whether a short exchange set it, and whether the
    // callee decoded every DATA frame it carried (absent: the caller never sent one).
    std::optional<RungCode> burst1_rung;
    bool burst1_named = false;
    bool burst1_decoded = false;
};

// The 60 s within which both ends of a delivered call must be idle (question 4).
inline constexpr double kIdleWithinS = 60.0;

StudyCall studyCall(std::span<const StationRun> stations, const SceneCall& call,
                    std::span<const std::uint8_t> file);

inline constexpr const char* kStudyHeader =
    "run,file_bytes,cell,channel,snr_db,dial_hz,clock_ppm,keying,caller_short,callee_short,"
    "contention,seed,call,delivered,time_s,fallback,short_done,same_setup,caller_identified,"
    "reached_intended,delivered_once,early_filesent,idle_60s,unintended_bytes,false_filesent,"
    "ident_rekeys,retries,airtime_caller_s,airtime_callee_s,f3_reading,f3_named,f3_sent,"
    "f3_decoded,f4_reading,f4_named,f4_sent,f4_decoded,burst1_rung,burst1_named,burst1_decoded,"
    "forced_f3_chirp,forced_f4_chirp,f3_chirp_reading,f3_chirp,f3_keyed_at,f4_chirp_reading,"
    "f4_chirp,f4_keyed_at";

// A run's columns before its seed: every input that makes the cell, as given.
struct StudyCell {
    std::size_t file_bytes;
    std::string cell;  // the study's label (--cell)
    std::string channel;
    std::string snr_db;
    std::string dial_hz;
    std::string clock_ppm;
    bool vox;
    int caller_short;
    int callee_short;
    Contention contention;
    std::string frame3_chirp;  // --frame3-chirp: full or short; empty, rate names it
    std::string frame4_chirp;  // --frame4-chirp, likewise
};

// The study's outcome file: one line per call per seed, appended (a header starts a new file; a
// file holding another header is refused, never mixed).
class StudyFile {
   public:
    explicit StudyFile(const std::string& path);
    bool ok() const { return !failed_; }
    void write(const StudyCell& cell, std::uint64_t seed, std::span<const StudyCall> calls);
    void close();

   private:
    std::ofstream file_;
    bool failed_ = false;
    std::string run_;
};

}  // namespace ultra::sweep
