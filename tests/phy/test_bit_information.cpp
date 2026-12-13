#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "check.hpp"
#include "phy/soft_bits.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// BPSK over AWGN with noise variance `variance` per real sample: the bit's sign `sign` (+-1) and
// its LLR 2y / variance, times `scale` (1: calibrated, above 1: overconfident).
struct SoftBit {
    double sign;
    float llr;
};

std::vector<SoftBit> bpsk(std::size_t count, double variance, double scale, sim::Random& random) {
    std::vector<SoftBit> bits(count);
    for (SoftBit& bit : bits) {
        bit.sign = random.uniform() < 0.5 ? 1.0 : -1.0;
        const double y = bit.sign + std::sqrt(variance) * random.gaussian();
        bit.llr = static_cast<float>(scale * 2.0 * y / variance);
    }
    return bits;
}

// The information the soft bits carry about the bits SENT: 1 - E[log2(1 + e^(-x L))], x the sent
// sign. It needs the truth; bitInformation reads only |L| and agrees with it when L is calibrated.
double informationAboutTheSent(const std::vector<SoftBit>& bits) {
    double loss = 0.0;
    for (const SoftBit& bit : bits)
        loss += std::log2(1.0 + std::exp(-bit.sign * static_cast<double>(bit.llr)));
    return 1.0 - loss / static_cast<double>(bits.size());
}

std::vector<float> llrsOf(const std::vector<SoftBit>& bits) {
    std::vector<float> llrs;
    llrs.reserve(bits.size());
    for (const SoftBit& bit : bits)
        llrs.push_back(bit.llr);
    return llrs;
}

}  // namespace

// Certain bits carry one bit each, erased bits none, and no bits read 0; huge LLRs do not
// overflow.
ULTRA_TEST(bitInformationRunsFromNothingToOneBit) {
    CHECK(bitInformation({}) == 0.0);
    const std::vector<float> erased(64, 0.0F);
    CHECK_NEAR(bitInformation(erased), 0.0, 1e-12);
    const std::vector<float> certain{1e4F, -1e4F, std::numeric_limits<float>::max()};
    CHECK_NEAR(bitInformation(certain), 1.0, 1e-12);
}

// With calibrated LLRs (BPSK over AWGN, 100k bits at -3, 0 and 3 dB) the mean information read
// from |L| alone is the information about the bits sent, within 0.005; overconfident LLRs (times
// 3) read more than they carry: what rate's thresholds assume is a calibrated soft bit.
ULTRA_TEST(calibratedSoftBitsReadTheInformationTheyCarry) {
    sim::Random random(11);
    for (const double snr_db : {-3.0, 0.0, 3.0}) {
        const double variance = std::pow(10.0, -snr_db / 10.0);
        const std::vector<SoftBit> calibrated = bpsk(100000, variance, 1.0, random);
        CHECK_NEAR(bitInformation(llrsOf(calibrated)), informationAboutTheSent(calibrated), 0.005);
        const std::vector<SoftBit> overconfident = bpsk(100000, variance, 3.0, random);
        CHECK(bitInformation(llrsOf(overconfident)) >
              informationAboutTheSent(overconfident) + 0.05);
    }
}

}  // namespace ultra::phy
