#pragma once

// One robust DATA frame through the production path (docs/design/tools.md, robust_fer): a DATA
// frame of random payload packed and sealed as a station's sender does, fec's encode, tx's burst
// at the station's peak with its chirp, the sweeps' two radios on sim::Air, and rx::RobustReceiver
// built and expecting the burst as a station's data session does, judged on the first block the
// wire accepts.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "engine/receiver_request.hpp"
#include "fec/codec.hpp"
#include "robust_fer/reception.hpp"
#include "rx/acceptance.hpp"
#include "rx/data_shape.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"
#include "sim/if_filter.hpp"
#include "sim/path.hpp"
#include "sweep_common/outcomes.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

// The sweeps' two stations, caller and answerer.
inline constexpr const char* kSender = "VE2ABC";
inline constexpr const char* kReceiver = "W1AW";
wire::Callsign stationCall(const char* text);

// The caller seals DATA with this key. The answerer's DataReceiver supplies the acceptance
// for every code rx tries, including a peer's control frame before the expected DATA.
struct DataCall {
    std::uint32_t data;
    rx::Acceptance accepts;
};
DataCall dataCall(RungCode rung);

// A decoded block must pass the call's acceptance at its actual code and modulation. DATA
// must also parse as a wire frame before it counts, as in DataReceiver::readMember.
bool wireAccepts(std::span<const std::uint8_t> info, const rx::RobustShape& shape,
                 const DataCall& call);

// How old the receiver's reading of the sender is when it names a short chirp: a short call's
// turn and more (its frames are 2-4 s apart).
inline constexpr double kShortPriorAgeS = 10.0;
// The short chirp's prior bound: a frame read at its own full chirp, grown by the dial's drift.
constexpr double shortPriorBoundHz(Band band) {
    return sync::phantomBoundHz(sync::chirpOf(band)) + sync::kDialDriftHzPerS * kShortPriorAgeS;
}

struct FrameSetup {
    RungCode rung;  // a robust data rung: its own frame (rx::robustDataShape)
    std::optional<sim::FadingProfile> fading;
    double snr_db = 0.0;     // the sender's PEP over the receiver's noise in 3 kHz
    double dial_hz = 0.0;    // the dials' difference
    double clock_ppm = 0.0;  // the cards' difference
    Band band = Band::Wide;  // --band: its chirp, its robust modems, its stations' shapes
    // The station's read budget (rx.md, Read budget) on every shape rx tries on the frame's
    // chirp; none: every read and pass runs.
    std::optional<rx::ReadBudget> read_budget{};
    // The receiving radio's IF filter; none: the audio passes as it arrives.
    std::optional<sim::IfFilter> if_filter{};
    // The frame's chirp (--chirp). Short: the receiver's expectation names it, at a prior centred
    // on the offset the receiver hears, within the span of a frame read at its own full chirp
    // grown by the dial's drift over kShortPriorAgeS (sync.md, Short chirps).
    sync::ChirpLength chirp = sync::ChirpLength::Full;
    // Short only (--prior-error-hz): the prior's centre this far above the offset the receiver
    // hears, at most its bound either way (shortPriorBoundHz): where a station's prior may stand.
    double prior_error_hz = 0.0;
    // Short only (--prior-bound-hz): the centred prior's bound, the CFO span the frame is read over
    // (spread searches it); the band's shortPriorBoundHz unless given.
    std::optional<double> prior_bound_hz{};
    // --prior previous: before each frame the receiver hears the sender's frame before it, this
    // rung's frame behind the full chirp on its own draw. A station names the short chirp only
    // after a frame it decoded, at the prior it keeps from that frame (engine::namedChirpPrior),
    // so a Short frame is read at that prior and, when the frame before failed, goes Full. Both
    // arms hear the frame before, so they pair on the same frames.
    bool prior_previous = false;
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
    // Its event's reading (rx::FrameEvidence), when that event is at the frame's own shape: an
    // event at another shape measures another modem (rate::readingOf takes none of it either).
    std::optional<sweep::FrameReading> reading{};
    // The receiver's wall time on the frame: all its pushes and finish, and the longest one (the
    // frame's decision: a push that ends a shape's span demodulates and decodes it).
    double rx_s = 0.0;
    double longest_push_s = 0.0;
    // Its event's chirp as a station keeps it from a decoded frame (engine::HeardChirp): what
    // the short chirp's prior is formed from. None unless decoded.
    std::optional<engine::HeardChirp> heard{};
    // --prior previous: the frame before decoded, so a Short arm's frame went Short at its prior.
    bool heard_previous = false;
};

// An event belongs to the frame when its chirp starts within this of the frame's on the
// receiver's stream: a tenth of a second, far past the chirp's lock error and the design delay
// (2 ms), far inside the 1.2 s chirp, so neither a late lock nor another chirp is mistaken.
inline constexpr double kFoundToleranceSamples = 4800.0;

// The verdict on one frame from the receiver's events, in the order rx produced them: its
// acceptances are the FrameDecoded events whose block the wire accepts (wireAccepts); decoded when
// the first is `block` at `shape`, every other acceptance a wrong one (a later exact copy of
// `block` is none); found when it decoded or an event at member 0 starts within the tolerance of
// `chirp_start` (receiver stream samples). The frame's event (the decoded one, else the first
// found) gives the iterations and the SNR reading, and its reading when it is at `shape`, the
// frame's.
FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start, const DataCall& call, const rx::RobustShape& shape);

// Runs frames of one setup; one per worker thread (fec's codec is not reentrant).
class FrameRunner {
   public:
    explicit FrameRunner(const FrameSetup& setup);
    // The frame drawn from `seed`: its information, the channel's noise and fading all from it.
    FrameResult run(std::uint64_t seed) const;
    // One DATA member under the supplied call's DATA key, from the same draw as run().
    std::vector<float> dataAudio(std::uint64_t seed, std::uint32_t key) const;

   private:
    std::vector<float> burstAudio(std::span<const std::uint8_t> block,
                                  sync::ChirpLength chirp) const;
    // `block` behind `chirp` on the draw `draw`, through the station's receiver; a Short chirp
    // read at prior(the link's truth).
    Reception hear(std::uint64_t draw, std::span<const std::uint8_t> block, sync::ChirpLength chirp,
                   const std::function<sync::CfoPrior(const sim::LinkTruth&)>& prior) const;
    // --prior previous: the prior a station keeps from the frame before `seed`'s, when it decoded.
    std::optional<sync::CfoPrior> previousPrior(std::uint64_t seed) const;

    FrameSetup setup_;
    DataCall call_;
    rx::RobustShape shape_;
    fec::Codec codec_;
    std::vector<rx::RobustShape> shapes_;  // the station's (engine::stationShapes)
};

}  // namespace ultra::robustfer
