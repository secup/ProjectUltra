#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "tx/robust_frame.hpp"
#include "tx/tx_job.hpp"

namespace ultra::tx {

ULTRA_TEST(aJobIsItsFramesBackToBack) {
    const std::size_t fsk_bits = phy::robustAirBits(Modulation::Fsk16, 648);
    const std::size_t dpsk_bits = phy::robustAirBits(Modulation::Dqpsk, 648);
    TxJob job;
    job.frames.push_back(
        {Modulation::Fsk16, std::vector<std::uint8_t>(fsk_bits / 8, 0x3C), fsk_bits});
    job.frames.push_back(
        {Modulation::Dqpsk, std::vector<std::uint8_t>(dpsk_bits / 8, 0xA5), dpsk_bits});
    std::vector<float> expected = robustFrame(Modulation::Fsk16, job.frames[0].air, fsk_bits, 0.5);
    const std::vector<float> second =
        robustFrame(Modulation::Dqpsk, job.frames[1].air, dpsk_bits, 0.5);
    expected.insert(expected.end(), second.begin(), second.end());
    CHECK(renderJob(job, 0.5, 0) == expected);
    CHECK(renderJob(TxJob{}, 0.5, 0).empty());
    // A VOX lead-in goes ahead of the frames.
    const std::vector<float> with_lead_in = renderJob(job, 0.5, 960);
    CHECK(with_lead_in.size() == expected.size() + 960);
    CHECK(std::equal(expected.begin(), expected.end(), with_lead_in.begin() + 960));
}

ULTRA_TEST(theVoxLeadInIsARampedToneAtThePeak) {
    const std::vector<float> tone = voxLeadIn(1200, 0.5);
    CHECK(tone.size() == 1200);
    CHECK(tone.front() == 0.0F);
    CHECK(std::fabs(tone.back()) < 1e-3F);
    float largest = 0.0F;
    for (const float s : tone)
        largest = std::max(largest, std::fabs(s));
    CHECK_NEAR(largest, 0.5, 1e-3);
}

}  // namespace ultra::tx
