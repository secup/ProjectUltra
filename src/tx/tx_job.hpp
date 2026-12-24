#pragma once

// One key-down, as the control thread asks for it (SPEC, Data that crosses modules): its frames,
// coded, and the earliest sample they may reach the air. tx renders it to audio off the
// callback; audio plays it and reports when it was on the air (docs/design/engine.md).

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

class OfdmRenderCache;

// An OfdmBurst job's shape and its frames' air bits: every frame one member of the job's rung and
// geometry.
struct OfdmJobFrames {
    phy::OfdmTables tables;
    std::vector<std::vector<std::uint8_t>> airs;
};

// One frame's coded air bits, packed MSB-first as fec::Codec::encode writes them, a whole number
// of symbols of `modulation` (phy::robustAirBits).
struct TxFrame {
    Modulation modulation;
    std::vector<std::uint8_t> air;
    std::size_t air_bits;
};

// How a job's frames reach the air. Each shape is one waveform's: an OFDM burst (M5) is a shape
// of its own, never a flag on these.
enum class TxShape : std::uint8_t {
    // Back to back, each a robust frame with its own chirp (control frames, each found alone).
    RobustFrames,
    // One robust burst: one chirp, then every frame as a member at its place (robustBurst), so
    // every frame shares one modulation and one air_bits. Link's data.
    RobustBurst,
    // One OFDM burst (ofdmBurst): the job's geometry's anchor, the job's descriptor if it has one,
    // then every frame as a member, each one frame of the job's rung on that geometry (one
    // air_bits).
    OfdmBurst,
};

struct TxJob {
    // The first sample of the frames may not reach the air before this, on the station's clock:
    // a reply waits for the peer to hear again, a retry for its back-off. 0: as soon as the
    // channel allows.
    SampleTime not_before = 0;
    // Nor start later: a reply past its place, or a burst past its grant, is not keyed at all.
    SampleTime start_by = std::numeric_limits<SampleTime>::max();
    std::vector<TxFrame> frames;
    TxShape shape = TxShape::RobustFrames;
    // A RobustBurst's chirp order: link's mark, the parity of the sender's rung changes (DownUp
    // when odd; docs/design/link.md, Rung changes). A control frame is found alone, so its order
    // carries nothing: UpDown, but for the frame 3 a caller sends where its callee also expects a
    // first burst, DownUp so the callee reads neither as the other (session.md, A short call).
    sync::ChirpOrder order = sync::ChirpOrder::UpDown;
    // The call's band: every shape's chirp, and an OfdmBurst's geometry (phy::ofdmOf).
    Band band = Band::Wide;
    // A data job's rung: an OfdmBurst renders at it; a RobustBurst's is its frames' rung, which
    // the station reports (its modulation and code are already in its frames).
    RungCode rung{};
    // An OfdmBurst's descriptor, encoded (ofdmDescriptorShape's code: kDescriptorAirBits); empty
    // for a burst without one (M5 slice 1).
    std::vector<std::uint8_t> descriptor_air;
    // An OfdmBurst's anchor: false, the descriptor first and no chirp (it must have a descriptor
    // that says so; link.md, The anchor).
    bool anchored = true;
    // Every robust frame's chirp, a RobustBurst's, or an anchored OfdmBurst's anchor: Short only
    // where the receiver named it (sync.md, Short chirps).
    sync::ChirpLength chirp = sync::ChirpLength::Full;
};

// The lead-in tone's raised-cosine ramps: 5 ms each.
inline constexpr auto kVoxLeadInRamp = static_cast<SampleTime>(0.005 * kSampleRateHz);
// How long a lead-in a VOX of `attack` needs: the attack counts from when the tone is up (past its
// rising ramp) and must end before the tone falls (its closing ramp, into silence ahead of the
// chirp), so the plateau holds the whole attack.
constexpr SampleTime voxLeadInSamples(SampleTime attack) {
    return attack + 2 * kVoxLeadInRamp;
}
static_assert(voxLeadInSamples(0) == 480);  // 10 ms: engine.md's VOX key-up of 24,480

// What keys a VOX radio before the frames: a 1500 Hz tone at `peak`, `samples` long, with
// kVoxLeadInRamp raised-cosine ramps. Mid-band on every SSB filter, so the VOX hears it; ending in
// silence, so the chirp after it starts as it would after any gap. The radio swallows its first
// part (the VOX attack); the rest reaches the air ahead of the chirp, which the detector ignores.
std::vector<float> voxLeadIn(std::size_t samples, double peak);

// The job's audio at `peak` (the analytic envelope's largest value): `lead_in` samples of
// voxLeadIn (0 under PTT), then the frames: each by robustFrame, in order, or as one robustBurst,
// or as one ofdmBurst.
std::vector<float> renderJob(const TxJob& job, double peak, std::size_t lead_in);
// The same audio, an OfdmBurst's frames taken from `cache` where it holds them (at its peak).
std::vector<float> renderJob(const TxJob& job, std::size_t lead_in, OfdmRenderCache& cache);

// An OfdmBurst job's frames, a frame at a time, for a stream (tx.md, The stream): the head, then
// every member after it, each from `cache` (rendered there if not held). The cache must outlive
// the feed; creating it begins a burst in the cache.
class OfdmJobFeed {
   public:
    OfdmJobFeed(const TxJob& job, OfdmRenderCache& cache);

    bool done() const { return next_ == frame_ends_.size(); }
    // The next frame, rendered if the cache does not hold it.
    OfdmFrameOnAir next();
    // Where each frame ends in the stream's samples (the burst's own, from the filter's precursor
    // on), the last at the burst's whole length: what a stream needs before it can release a core.
    std::span<const std::size_t> frameEnds() const { return frame_ends_; }
    // The burst's announced length (ofdmBurstLayout's total): the stream ends there unless it
    // stops.
    std::size_t samples() const { return frame_ends_.back(); }
    double peak() const;
    const phy::OfdmGeometry& geometry() const { return phy::ofdmOf(band_); }

   private:
    OfdmJobFeed(const TxJob& job, OfdmRenderCache& cache, OfdmJobFrames frames);

    phy::OfdmTables tables_;
    RungCode rung_;
    std::vector<std::vector<std::uint8_t>> airs_;
    std::vector<std::uint8_t> descriptor_;
    bool anchored_;
    sync::ChirpLength anchor_;
    sync::ChirpOrder order_;
    Band band_;
    OfdmRenderCache* cache_;
    std::vector<std::size_t> frame_ends_;
    std::size_t next_ = 0;
};

}  // namespace ultra::tx
