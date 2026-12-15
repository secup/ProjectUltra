#pragma once

// One robust DATA frame through the production path (docs/design/tools.md, robust_fer): a DATA
// frame of random payload packed and sealed as a station's sender does, fec's encode, tx's burst
// at the station's peak with its chirp, the sweeps' two radios on sim::Air, and rx::RobustReceiver
// built and expecting the burst as a station's data session does, judged on the first block the
// wire accepts.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "rx/data_shape.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"

namespace ultra::robustfer {

// The call the frames belong to: its pair's key (every frame but DATA) and its DATA key.
struct CallKeys {
    std::uint32_t control;
    std::uint32_t data;
};
CallKeys callKeys();

// Whether the wire accepts a decoded block as the call's: a DATA-sized block sealed with the DATA
// key whose content parses as a DATA frame (wire::parseData), any other sealed with the pair's key
// whose content parses as a control frame. What a station's receiver hands its session.
bool wireAccepts(std::span<const std::uint8_t> info, const CallKeys& keys);

// The DATA block of robust rung `rung` on the robust modem `modem`, in the rung's airtime: the most
// whole symbols' air bits whose frame fits the rung's (rung 1 on the spread modem: 160 blocks of
// 14, 2240 air bits for its 480, rate 3/14), the rung's own frame on its own modem.
rx::RobustShape dataShapeOn(RungCode rung, Modulation modem);

// A station's shapes with rung `rung`'s DATA slot carrying `shape`, the rung's block on the modem
// measured. Another modem takes the slot of the rung it would carry, as a station keying it would
// hold it, rather than joining the set beside it: beside it, each of its frames would first be
// read as the rung's own shape (rx keeps the station's order between frames of one length), a
// failed read its station would not pay, in CPU, deadlines and false accepts.
std::vector<rx::RobustShape> receiverShapes(RungCode rung, const rx::RobustShape& shape);

struct FrameSetup {
    RungCode rung;     // a robust data rung
    Modulation modem;  // the robust modem its block is sent on (dataShapeOn)
    std::optional<sim::FadingProfile> fading;
    double snr_db = 0.0;     // the sender's PEP over the receiver's noise in 3 kHz
    double dial_hz = 0.0;    // the dials' difference
    double clock_ppm = 0.0;  // the cards' difference
    // The station's read budget (rx.md, Read budget) on every shape rx tries on the frame's
    // chirp; none: every read and pass runs.
    std::optional<rx::ReadBudget> read_budget{};
    // The receiving radio's IF filter; none: the audio passes as it arrives.
    std::optional<sim::IfFilter> if_filter{};
};

// The two stations: the sweeps' radios (sweep::stationConfig), A sending with its dial and card
// off by half the differences one way, B receiving the other way through setup's IF filter.
std::array<sim::StationConfig, 2> stationConfigs(const FrameSetup& setup);

// What the receiver made of one frame.
struct FrameResult {
    bool decoded = false;      // the first block the wire accepted is the block sent
    int wrong_accepts = 0;     // blocks the wire accepted other than the block sent
    bool found = false;        // decoded, or an event at the frame's chirp
    int iterations = 0;        // the turbo iterations of the frame's event (0: none)
    double snr_read_db = 0.0;  // its chirp's channel SNR reading, when found
    // The receiver's wall time on the frame: all its pushes and finish, and the longest one (the
    // frame's decision: a push that ends a shape's span demodulates and decodes it).
    double rx_s = 0.0;
    double longest_push_s = 0.0;
};

// An event belongs to the frame when its chirp starts within this of the frame's on the
// receiver's stream: a tenth of a second, far past the chirp's lock error and the design delay
// (2 ms), far inside the 1.2 s chirp, so neither a late lock nor another chirp is mistaken.
inline constexpr double kFoundToleranceSamples = 4800.0;

// The verdict on one frame from the receiver's events, in the order rx produced them: its
// acceptances are the FrameDecoded events whose block the wire accepts (wireAccepts); decoded when
// the first of them is `block`, every other accepted block a wrong acceptance (a later copy of
// `block` is none); found when it decoded or an event at member 0 starts within the tolerance of
// `chirp_start` (receiver stream samples). The frame's event (the decoded one, else the first
// found) gives the iterations and the SNR reading.
FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start, const CallKeys& keys);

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
    std::vector<rx::RobustShape> shapes_;  // receiverShapes: the station's, the slot swapped
};

}  // namespace ultra::robustfer
