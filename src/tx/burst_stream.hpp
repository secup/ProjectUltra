#pragma once

// The streamed burst (docs/design/tx.md, Streaming a join; The safe stop): the burst's frames
// arrive one at a time, each rendered and limited alone; the stream joins them as assembleMembers
// does, each join limited once its local read is whole, and releases the result in certified
// cores. A core goes out only when its own double read and the burst's B leave its envelope within
// 1 + kLimitTolerance of the level, and when the stop after it (stopTail) certifies too: the stream
// can always end at its last released core. Nothing refused, the released samples are
// assembleMembers' bit for bit.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {

// How far past a core's end a stream's frames must reach before next() can release that core
// (unless the burst is finished), for a band of `taps` taps: the core's read and stop
// (kCertifiedGuard or the stop's reach), the filter's precursor, then the join stretch that may
// straddle them limited whole (the join, its correction's reach either side, and its read). An
// upper bound, for a sender timing its render (engine's BurstPump).
std::size_t streamLookahead(std::size_t taps);

class BurstStream {
   public:
    // `peak`: the PEP every core certifies against; the joins are limited to limitLevel's level of
    // `geometry` under it. `taps`: the band's (non-empty).
    BurstStream(double peak, const phy::OfdmGeometry& geometry, std::span<const float> taps);

    // The burst's next frame: its frame starts where the previous one's ends.
    void add(const OfdmFrameOnAir& frame);
    // No frame follows.
    void finish();

    enum class Step : std::uint8_t {
        Wait,     // nothing certain until more frames arrive
        Release,  // `samples`: the next certified core
        Stop,     // the next core (or the stop after it) did not certify: `samples` is the armed
                  // stop, and the stream ends
        End,      // every sample released
    };
    struct Next {
        Step step;
        std::vector<float> samples;
    };
    Next next();
    // Ends the stream now (a render late for its deadline): the armed stop.
    std::vector<float> stop();

    std::size_t released() const { return released_; }

   private:
    std::size_t sumFinalThrough() const;
    std::size_t audioFinalThrough(std::size_t stretches) const;
    std::size_t coreLength(bool all_final) const;
    std::size_t limitReadyJoins();
    bool armStop(std::size_t start, std::size_t length, const ReleaseBound& bound);
    Next ending(Step step);

    double peak_;
    double level_;
    std::vector<float> taps_;
    std::vector<dsp::Complex> htaps_;
    std::size_t reach_;            // the analytic taps' half: a join's correction and effect reach
    std::size_t stop_need_;        // how far past a boundary its stop reads the audio
    std::vector<float> original_;  // the frames' plain sum
    std::vector<float> audio_;     // the sum with every limited join's corrections
    std::vector<SampleSpan> references_;
    std::vector<SampleSpan> joins_;
    std::size_t at_ = 0;  // the next frame's first LTS sample
    bool started_ = false;
    bool finished_ = false;
    bool ended_ = false;
    std::size_t limited_ = 0;  // stretches limited
    std::size_t released_ = 0;
    std::vector<float> armed_;  // the stop at released_
    std::vector<float> pending_stop_;
    ReleaseBound bound_;
};

}  // namespace ultra::tx
