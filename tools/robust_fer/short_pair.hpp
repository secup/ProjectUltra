#pragma once

// The short-call comparison (docs/study/short_call, question 2). Each trial reads
// one frame 3, and outside the pilot a signature on the very same channel draw.

#include <cstdint>
#include <optional>
#include <span>

#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "robust_fer/reception.hpp"
#include "sim/path.hpp"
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

// The first live acceptance must match every field and arrive within the station's
// receive envelope. Only the scorer sees the complete sent information.
bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime period);

void checkShortPair();

}  // namespace ultra::robustfer
