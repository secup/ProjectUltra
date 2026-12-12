#pragma once
// The session's channel class from its frames' own fading evidence (INV-FADING-VERDICT-001,
// docs/INVARIANTS.md): fading_cfar::classify over a sliding window of the measured frames, plus the
// two rules a per-frame test needs once it runs for a whole session.
//
//   Window    the frames of the last kWindowTcs (4) coherence times of the design channel (Tc at
//             0.1 Hz, 4.23 s: 16.9 s): long enough for an AWGN proof to span two independent fades, short enough
//             that a channel that starts fading is not outvoted by the minutes before it.
//   AWGN      needs the window's AWGN verdict over frames that SPAN >= kAwgnSpanTcs (2) Tc, 8.46 s: frames
//             inside one coherence time see the same fade, so a still stretch of a fading channel
//             would prove "AWGN" on its own (the pooled design spread assumes independent frames).
//             FADING needs no span: any frame may show it.
//   Carry     a proven AWGN holds until the WINDOW says FADING. OFDM frames carry no design
//             reading yet (z only), so they can contradict AWGN but never re-prove it; a session
//             that left the frames that proved it keeps the proof. One frame at 3 sigma is not a
//             contradiction once the session has run many: the windowed test is.
//   Else      UNKNOWN, read as fading (fading_cfar::treatAsFading).
// Each window test is a fresh look: on a still channel some window crosses 3 sigma (0.13 % a look,
// ~one independent look per window). That clears the proof, and the next window spanning two Tc
// restores it; the error is the safe one (fading).
//
// The time is the caller's modem clock (ms), recorded and replayed with the evidence. Frames that
// arrive out of order count at the newest time seen (a burst's members arrive together: their span
// reads short, never long).

#include "connection_policy_channel.hpp"
#include "fading_cfar.hpp"
#include "ultra/snr_reading.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra::protocol {

class FadingVerdictPool {
public:
    // The design channel's Doppler spread (ITU-R F.1487 Good, kGoodHFDesignDopplerHz 0.1 Hz: Tc =
    // 0.423 / 0.1 = 4.23 s), the one fading_cfar's design readings are derived for.
    static constexpr float kDesignDopplerHz = connection_policy::kGoodHFDesignDopplerHz;
    static constexpr uint64_t kAwgnSpanTcs = 2;
    static constexpr uint64_t kWindowTcs = 4;
    static constexpr std::size_t kCapacity = 256;  // a window of OFDM frames is ~40-80

    static uint64_t coherenceMs() {
        return connection_policy::coherenceTimeMsForDoppler(kDesignDopplerHz);
    }
    static uint64_t awgnSpanMs() { return kAwgnSpanTcs * coherenceMs(); }
    static uint64_t windowMs() { return kWindowTcs * coherenceMs(); }

    struct State {
        fading_cfar::Verdict verdict = fading_cfar::Verdict::Unknown;
        fading_cfar::Result window;  // the window's own classify() result
        uint64_t awgn_span_ms = 0;   // span of the window's frames that count toward AWGN
        bool carried = false;        // AWGN held by an earlier proof, not this window
        int failed_frames = 0;       // window frames that failed their CRC
    };

    // Pools one frame. Returns false (and changes nothing) when the frame carries no temporal z.
    bool add(const FadingEvidence& ev, uint64_t modem_ms, bool decoded, bool above_knee) {
        if (!ev.measured || !std::isfinite(ev.temporal_z)) return false;
        if (!frames_.empty() && modem_ms < newest_ms_) modem_ms = newest_ms_;
        newest_ms_ = modem_ms;
        Entry e;
        e.ms = modem_ms;
        e.decoded = decoded;
        e.ev.z = ev.temporal_z;
        e.ev.z_design = ev.temporal_z_design;
        e.ev.z_sd = ev.temporal_z_design_sd;
        e.ev.z_skew = ev.temporal_z_design_skew;
        // The effect-size floor (fading_cfar.hpp): rho z_design, rho = 1 / N decision cells.
        e.ev.z_floor = (ev.decision_cells > 0 && std::isfinite(ev.temporal_z_design) && ev.temporal_z_design > 0.0f)
                           ? ev.temporal_z_design / static_cast<float>(ev.decision_cells)
                           : 0.0f;
        e.ev.above_knee = above_knee;
        frames_.push_back(e);
        const uint64_t window = windowMs();
        std::size_t drop = 0;
        while (drop < frames_.size() &&
               (frames_.size() - drop > kCapacity || newest_ms_ - frames_[drop].ms > window)) {
            ++drop;
        }
        frames_.erase(frames_.begin(), frames_.begin() + static_cast<std::ptrdiff_t>(drop));
        evaluate();
        return true;
    }

    const State& state() const { return state_; }
    fading_cfar::Verdict verdict() const { return state_.verdict; }
    bool awgnProven() const { return awgn_proven_; }
    std::size_t size() const { return frames_.size(); }

    void clear() {
        frames_.clear();
        newest_ms_ = 0;
        awgn_proven_ = false;
        state_ = State{};
    }

private:
    struct Entry {
        uint64_t ms = 0;
        bool decoded = false;
        fading_cfar::Evidence ev;
    };

    static bool countsTowardAwgn(const fading_cfar::Evidence& e) {
        return e.above_knee && std::isfinite(e.z_design) && std::isfinite(e.z_sd) && e.z_sd > 0.0f;
    }

    void evaluate() {
        std::vector<fading_cfar::Evidence> ev;
        ev.reserve(frames_.size());
        bool have_awgn_frame = false;
        uint64_t first = 0, last = 0;
        int failed = 0;
        for (const Entry& f : frames_) {
            ev.push_back(f.ev);
            if (!f.decoded) ++failed;
            if (countsTowardAwgn(f.ev)) {
                if (!have_awgn_frame) first = f.ms;
                last = f.ms;
                have_awgn_frame = true;
            }
        }
        State s;
        s.window = fading_cfar::classify(ev.data(), ev.size());
        s.awgn_span_ms = have_awgn_frame ? last - first : 0;
        s.failed_frames = failed;
        if (s.window.verdict == fading_cfar::Verdict::Fading) {
            awgn_proven_ = false;
            s.verdict = fading_cfar::Verdict::Fading;
        } else if (s.window.verdict == fading_cfar::Verdict::Awgn && s.awgn_span_ms >= awgnSpanMs()) {
            awgn_proven_ = true;
            s.verdict = fading_cfar::Verdict::Awgn;
        } else if (awgn_proven_) {
            s.verdict = fading_cfar::Verdict::Awgn;
            s.carried = true;
        }
        state_ = s;
    }

    std::vector<Entry> frames_;
    uint64_t newest_ms_ = 0;
    bool awgn_proven_ = false;
    State state_;
};

inline const char* fadingVerdictName(fading_cfar::Verdict v) {
    switch (v) {
        case fading_cfar::Verdict::Awgn: return "AWGN";
        case fading_cfar::Verdict::Fading: return "FADING";
        default: return "UNKNOWN";
    }
}

}  // namespace ultra::protocol
