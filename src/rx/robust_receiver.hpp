#pragma once

// The robust receiver: finds every dual chirp in the received stream and decodes the frame after
// it as each frame shape it expects, shortest first (docs/design/rx.md). It keeps the analytic
// signal of the last chirp and the longest frame, so its memory is bounded whatever the stream's
// length, and the events do not depend on how the stream is cut into pushes.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::rx {

// A frame the receiver may meet after a chirp: its modulation and code.
struct RobustShape {
    Modulation modulation;
    fec::CodeSpec code;
};

class RobustReceiver {
   public:
    // shapes: every frame a chirp may carry (codes isValid, air bits whole symbols). check: what a
    // decoded information block must pass, for every shape.
    RobustReceiver(const sync::ChirpGeometry& geometry, std::span<const RobustShape> shapes,
                   fec::InfoCheck check);

    // The next received audio. Appends an event for each frame whose last shape has arrived.
    void push(std::span<const float> audio, std::vector<RxEvent>& events);

    // The stream has ended (a recording's last sample): decides every frame on what arrived, the
    // symbols that did not counting as no evidence.
    void finish(std::vector<RxEvent>& events);

    // The analytic samples held: at most two of the longest chirp-and-frame spans.
    std::size_t bufferedSamples() const { return history_.size(); }

   private:
    struct Candidate {
        sync::ChirpDetection chirp;
        std::size_t next_shape = 0;   // shapes before it were tried and refused
        std::optional<RxEvent> best;  // the refused attempt the frame most resembles
    };

    void takeChirps();
    bool advance(Candidate& candidate, bool ended, std::vector<RxEvent>& events);
    RxEvent attempt(const sync::ChirpDetection& chirp, std::size_t shape);
    RxEvent decodeAt(const sync::ChirpDetection& chirp, std::size_t shape,
                     phy::ResidualCfo residual);
    std::optional<RxEvent> join(std::size_t shape, const phy::SoftSymbols& symbols,
                                std::span<const float> llrs, const RxEvent& refused);
    FrameEvidence measure(const sync::ChirpDetection& chirp, const phy::FrameQuality& quality);
    double frameFirst(const sync::ChirpDetection& chirp) const;  // in history_
    SampleTime historyEnd() const;
    void trimHistory();

    sync::ChirpGeometry geometry_;
    std::vector<RobustShape> shapes_;  // shortest on the air first
    std::vector<fec::Codec> codecs_;   // one per shape
    fec::InfoCheck check_;
    sync::ChirpDetector detector_;
    dsp::AnalyticFilter analytic_;
    phy::RobustDemodulator demodulator_;
    CopyCombiner combiner_;
    SampleTime keep_;                    // the history a new chirp may need
    std::vector<dsp::Complex> history_;  // analytic samples, the first at history_start_
    SampleTime history_start_ = 0;
    std::vector<Candidate> candidates_;
    std::vector<sync::ChirpDetection> found_;
    std::vector<dsp::Complex> block_;
    std::vector<float> llrs_;
};

}  // namespace ultra::rx
