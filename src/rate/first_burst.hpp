#pragma once

// Whether a caller may send DATA straight behind the answer to its call signature, and up to
// which rung (docs/design/rate.md, The first burst's cap).

#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"

namespace ultra::rate {

// The spread of the channel between the signature's chirp and the first burst, on the chirp's
// scale: two readings of one call, 5 s apart, differ by 3.8-4.3 dB (standard deviation, by
// channel) on the ITU Good, Moderate and Poor paths.
inline constexpr double kReadingSpreadDb = 4.0;

// What the choice is worth, in the call's own times.
struct FirstBurstTimes {
    SampleTime setup;   // saved by leaving out the frames between the signatures and DATA
    SampleTime member;  // saved by a rung that carries the payload in one member fewer
    SampleTime failed;  // the extra time of a first burst not acknowledged, over one that is
};

// The highest OFDM rung the first burst may take, from the signature's chirp channel SNR; nullopt:
// none, and the call goes on with its setup frames (also without a reading or with a time that is
// not positive). The slowest rung is allowed when its expected loss is under `setup`, each faster
// one when its own is under `member`.
std::optional<RungCode> firstBurstCap(Band band, double signature_chirp_snr_db,
                                      const FirstBurstTimes& times);

// One member's decode odds at `rung` on that reading, averaged over kReadingSpreadDb; nullopt as
// connectOdds.
std::optional<double> firstBurstOdds(Band band, double signature_chirp_snr_db, RungCode rung);

}  // namespace ultra::rate
