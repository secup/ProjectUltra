#pragma once

// One robust DATA frame through the production path (docs/design/tools.md, robust_fer): random
// content sealed as a station seals a DATA block, fec's encode, tx's burst at the station's peak
// with its chirp, the sweeps' two radios on sim::Air, and rx::RobustReceiver built and expecting
// the burst as a station's data session does, judged against the block sent.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sim/path.hpp"

namespace ultra::robustfer {

struct FrameSetup {
    RungCode rung;  // a robust data rung
    std::optional<sim::FadingProfile> fading;
    double snr_db = 0.0;     // the sender's PEP over the receiver's noise in 3 kHz
    double dial_hz = 0.0;    // the dials' difference
    double clock_ppm = 0.0;  // the cards' difference
};

// What the receiver made of one frame.
struct FrameResult {
    bool decoded = false;      // an event carried the block sent
    bool found = false;        // an event at the frame's chirp, decoded or not
    int iterations = 0;        // the turbo iterations of the frame's event (0: none)
    double snr_read_db = 0.0;  // its chirp's channel SNR reading, when found
    // Decoded events whose block is not the one sent: false deliveries (an acceptance passed on
    // wrong bits). The station would deliver them, so a point must show none.
    int false_decodes = 0;
    // The receiver's wall time on the frame: all its pushes and finish, and the longest one (the
    // frame's decision: a push that ends a shape's span demodulates and decodes it).
    double rx_s = 0.0;
    double longest_push_s = 0.0;
};

// An event belongs to the frame when its chirp starts within this of the frame's on the
// receiver's stream: a tenth of a second, far past the chirp's lock error and the design delay
// (2 ms), far inside the 1.2 s chirp, so neither a late lock nor another chirp is mistaken.
inline constexpr double kFoundToleranceSamples = 4800.0;

// The verdict on one frame from the receiver's events: decoded when a FrameDecoded event at member
// 0 carries `block`; found when it decoded or an event's chirp starts within the tolerance of
// `chirp_start` (receiver stream samples). The frame's event (the decoded one, else the first
// found) gives the iterations and the SNR reading. Every other FrameDecoded event is false.
FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start);

// Runs frames of one setup; one per worker thread (fec's codec is not reentrant).
class FrameRunner {
   public:
    explicit FrameRunner(const FrameSetup& setup);
    // The frame drawn from `seed`: its information, the channel's noise and fading all from it.
    FrameResult run(std::uint64_t seed) const;

   private:
    std::vector<float> burstAudio(std::span<const std::uint8_t> block) const;

    FrameSetup setup_;
    rx::RobustShape shape_;
    fec::Codec codec_;
    std::vector<rx::RobustShape> shapes_;  // a station's: every control and data shape
};

}  // namespace ultra::robustfer
