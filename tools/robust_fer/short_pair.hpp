#pragma once

// The short-call comparison (docs/study/short_call, question 2). Each trial reads
// one frame 3, and outside the pilot a signature on the very same channel draw.

#include <cstdint>
#include <optional>
#include <span>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/reception.hpp"
#include "sim/path.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::robustfer {

struct ShortPoint {
    std::optional<wire::SignatureKind> role;  // empty for frame 3 alone (the pilot)
    wire::ControlCode code;
    std::optional<sim::FadingProfile> fading;
    double snr_db;
};

struct ShortResult {
    std::optional<bool> signature;
    bool frame3;
};

class ShortRunner {
   public:
    explicit ShortRunner(const ShortPoint& point) : point_(point) {}
    ShortResult run(std::uint64_t seed) const;

   private:
    ShortPoint point_;
};

// What the short chirp costs a frame 3 or 4 of the short call, which share their codes' shapes
// (rate.md, Short chirps): frame 3 at `code` behind each chirp on one channel draw, after the
// signature it answers on a draw of its own.
struct ChirpPoint {
    wire::ControlCode code;
    FrameSetup channel;  // its band, channel and radios; the rung and chirp are not read
};

struct ChirpResult {
    // The signature before decoded, and rx reads at its prior: only then does a station name Short.
    bool named = false;
    double reading_db = 0.0;  // the signature's chirp, what the station's choice looks up
    bool full = false;
    bool brief = false;
};

class ChirpRunner {
   public:
    explicit ChirpRunner(const ChirpPoint& point) : point_(point) {}
    ChirpResult run(std::uint64_t seed) const;

   private:
    ChirpPoint point_;
};

// The stream sample by which a station of card period `period` has read a control frame whose chirp
// starts at `chirp_start`: its end, its reader's tail, and the receiver's step and filter delay.
SampleTime shortFrameDue(Band band, double chirp_start, const fec::CodeSpec& code,
                         SampleTime period, sync::ChirpLength chirp = sync::ChirpLength::Full);

// The first live acceptance must match every field and arrive by `due` (shortFrameDue). Only the
// scorer sees the complete sent information.
bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime due);

void checkShortPair();

}  // namespace ultra::robustfer
