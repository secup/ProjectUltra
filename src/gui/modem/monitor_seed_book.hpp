#pragma once

// MonitorSeedBook: the direction seeds a monitor receiver decodes compact OFDM DATA frames with,
// and the seed candidates it solved (monitor mode only; INV-MONITOR-SEED-001,
// docs/MONITOR_MODE_DESIGN_2026_12_07.md "Step 5: joining mid-QSO").
//
// A compact DATA frame carries no address: its turbo CRC-32C is XORed with the direction's seed,
// sessionCrcSeed(src_hash, dst_hash) (INV-OFDM-FRAME-001). A station knows its session's hashes
// from the CONNECT; a monitor that tuned in mid-QSO does not. Its receivers decode against the
// seeds the monitor knows (hypotheses) and, where none verifies, solve the frame's own seed
// (ofdm_frame::decodeSeedSearch): crc32c(info) XOR the transmitted CRC of the converged codeword,
// checked against the frame's own 16-bit header CRC (XOR the seed's low 16 bits), its length and
// its pad. The decoder hands such a frame here as a CANDIDATE and treats it as failed - it moves
// no receiver state. MonitorStation alone decides what a candidate proves (monitor_station.cpp,
// MonitorStation::noteSeedCandidate).
//
// Thread: a book is shared by the monitor's thread and the decoders of one receiver; MonitorStation
// runs them synchronously on its own thread, the mutex keeps it safe if they ever are not. A
// station never has a book: StreamingDecoder's monitor_seed_book_ stays null and nothing here runs.

#include "protocol/frame_v2.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdint>
#include <atomic>
#include <mutex>
#include <utility>
#include <vector>

namespace ultra {
namespace gui {

class MonitorSeedBook {
public:
    struct Candidate {
        uint32_t seed = 0;
        protocol::ofdm_frame::Header header;
        Bytes info;                    // de-whitened information bytes (header, payload, pad)
        CodeRate rate = CodeRate::R1_4;
        int cw_count = 0;
        Modulation modulation = Modulation::QPSK;
        protocol::WaveformMode waveform = protocol::WaveformMode::OFDM_CHIRP;
        float snr_db = NAN;
        float cfo_hz = NAN;
        int burst_index = -1;          // the member's index in its declared group, -1: lone
        // A compact MC-DPSK DATA frame (mcdpsk_frame::decodeSeedSearch; BUG-MONITOR-MCDPSK-NO-JOIN):
        // `seed` is still the direction's OFDM seed (ofdmSeedOfMcDpskSeed), `header` carries only
        // its flags, seq and length, `info` is rebuilt with mcdpsk_frame::rebuildFrame.
        bool mcdpsk = false;
    };

    // Monitor side.
    void setHypotheses(std::vector<protocol::ofdm_frame::SeedHypothesis> hypotheses, bool solve) {
        std::lock_guard<std::mutex> lock(mutex_);
        hypotheses_ = std::move(hypotheses);
        solve_ = solve;
    }
    std::vector<Candidate> takeCandidates() {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Candidate> out;
        out.swap(candidates_);
        return out;
    }

    // Decoder side.
    std::vector<protocol::ofdm_frame::SeedHypothesis> hypotheses(bool& solve) const {
        std::lock_guard<std::mutex> lock(mutex_);
        solve = solve_;
        return hypotheses_;
    }
    void reportCandidate(Candidate&& candidate) {
        std::lock_guard<std::mutex> lock(mutex_);
        // Bounded: the monitor drains each block; a block holds a few frames at most.
        if (candidates_.size() < kMaxPendingCandidates) candidates_.push_back(std::move(candidate));
    }

    // The MC-DPSK seed solve's CPU bound (MonitorStation::setSeedSolveAllowed): a live monitor
    // whose audio backlog grew past its bound lets a chirp go unsolved rather than fall further
    // behind real time; each skipped first frame is counted. Ambiguous: a chirp whose hypotheses
    // (rung x codeword count) gave candidates of two different seeds - none is reported (one chirp
    // carries one frame).
    void setMcDpskSolveAllowed(bool allowed) { mcdpsk_solve_allowed_.store(allowed); }
    bool mcDpskSolveAllowed() const { return mcdpsk_solve_allowed_.load(); }
    void noteMcDpskSolveSkipped() { mcdpsk_solve_skipped_.fetch_add(1); }
    void noteMcDpskAmbiguous() { mcdpsk_ambiguous_.fetch_add(1); }
    uint64_t mcDpskSolveSkipped() const { return mcdpsk_solve_skipped_.load(); }
    uint64_t mcDpskAmbiguous() const { return mcdpsk_ambiguous_.load(); }

    // Candidates held between two drains (a memory bound; a 20 ms block decodes at most one
    // burst group, 16 members).
    static constexpr size_t kMaxPendingCandidates = 64;

private:
    mutable std::mutex mutex_;
    std::vector<protocol::ofdm_frame::SeedHypothesis> hypotheses_;
    bool solve_ = false;
    std::vector<Candidate> candidates_;
    std::atomic<bool> mcdpsk_solve_allowed_{true};
    std::atomic<uint64_t> mcdpsk_solve_skipped_{0};
    std::atomic<uint64_t> mcdpsk_ambiguous_{0};
};

}  // namespace gui
}  // namespace ultra
