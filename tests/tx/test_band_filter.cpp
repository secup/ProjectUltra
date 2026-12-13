#include <vector>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

// Codex on 06ae868b: a band dsp refuses comes back as nothing, in every build, never as empty
// taps. Wideband's flat edge is 117.1875 Hz, so a 120 Hz skirt would reach below 0 Hz.
ULTRA_TEST(aBandTheDesignerRefusesGivesNoTaps) {
    CHECK(!bandFilterTaps(ofdmBand(phy::kWideOfdm, ofdmChirp(phy::kWideOfdm), 120.0)).has_value());
    CHECK(bandFilterTaps(ofdmBand(phy::kWideOfdm, ofdmChirp(phy::kWideOfdm), 100.0)).has_value());
    CHECK(
        bandFilterTaps(ofdmBand(phy::kNarrowOfdm, ofdmChirp(phy::kNarrowOfdm), 120.0)).has_value());
}

// No taps: the audio as it is, no delay to take out (never an unsigned wrap of the delay).
ULTRA_TEST(noTapsPassTheAudioThrough) {
    const std::vector<float> audio = {0.5F, -0.25F, 0.125F};
    const BandFiltered out = filterBand(audio, {});
    CHECK(out.samples == audio && out.lead == 0);
}

}  // namespace ultra::tx
