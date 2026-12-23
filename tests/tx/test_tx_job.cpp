#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "tx/tx_job.hpp"

namespace ultra::tx {

ULTRA_TEST(aJobIsItsFramesBackToBack) {
    const std::size_t spread_bits =
        controlCode(Modulation::Spread, wire::kShortContentBytes).air_bits;
    const std::size_t dpsk_bits = phy::robustAirBits(Band::Wide, Modulation::Dqpsk, 648);
    TxJob job;
    job.frames.push_back(
        {Modulation::Spread, std::vector<std::uint8_t>(spread_bits / 8, 0x3C), spread_bits});
    job.frames.push_back(
        {Modulation::Dqpsk, std::vector<std::uint8_t>(dpsk_bits / 8, 0xA5), dpsk_bits});
    std::vector<float> expected =
        robustFrame(Band::Wide, Modulation::Spread, job.frames[0].air, spread_bits, 0.5);
    const std::vector<float> second =
        robustFrame(Band::Wide, Modulation::Dqpsk, job.frames[1].air, dpsk_bits, 0.5);
    expected.insert(expected.end(), second.begin(), second.end());
    CHECK(renderJob(job, 0.5, 0) == expected);
    CHECK(renderJob(TxJob{}, 0.5, 0).empty());
    // A VOX lead-in goes ahead of the frames.
    const std::vector<float> with_lead_in = renderJob(job, 0.5, 960);
    CHECK(with_lead_in.size() == expected.size() + 960);
    CHECK(std::equal(expected.begin(), expected.end(), with_lead_in.begin() + 960));
}

// A lone frame's chirp goes in its job's order: UpDown unless the job says otherwise.
ULTRA_TEST(aLoneFramesChirpTakesItsJobsOrder) {
    const std::size_t bits = controlCode(Modulation::Spread, wire::kShortContentBytes).air_bits;
    const std::vector<std::vector<std::uint8_t>> one{std::vector<std::uint8_t>(bits / 8, 0x3C)};
    TxJob job;
    job.frames.push_back({Modulation::Spread, one[0], bits});
    const auto behind = [&](sync::ChirpOrder order) {
        return robustBurst(Modulation::Spread, one, bits, 0.5,
                           {.band = Band::Wide, .order = order});
    };
    CHECK(renderJob(job, 0.5, 0) == behind(sync::ChirpOrder::UpDown));
    job.order = sync::ChirpOrder::DownUp;
    CHECK(renderJob(job, 0.5, 0) == behind(sync::ChirpOrder::DownUp));
    CHECK(behind(sync::ChirpOrder::DownUp) != behind(sync::ChirpOrder::UpDown));
}

// The station renders through renderJob: a burst job is robustBurst exactly (one chirp, the
// members at their places, one tail), the audio rx's burst tests decode; two control frames are
// still two chirped frames.
ULTRA_TEST(aBurstJobIsOneChirpAndItsMembers) {
    const std::size_t bits = phy::robustAirBits(Band::Wide, Modulation::Dqpsk, 648);
    TxJob job;
    job.shape = TxShape::RobustBurst;
    std::vector<std::vector<std::uint8_t>> members;
    for (const std::uint8_t fill : {std::uint8_t{0x3C}, std::uint8_t{0xA5}, std::uint8_t{0x0F}}) {
        members.emplace_back(bits / 8, fill);
        job.frames.push_back({Modulation::Dqpsk, members.back(), bits});
    }
    const std::vector<float> expected =
        robustBurst(Modulation::Dqpsk, members, bits, 0.5, {Band::Wide});
    CHECK(renderJob(job, 0.5, 0) == expected);
    // One chirp: shorter than three framed members by two chirps' worth.
    const std::vector<float> framed =
        robustFrame(Band::Wide, Modulation::Dqpsk, members[0], bits, 0.5);
    CHECK(expected.size() < 3 * framed.size());
    const std::vector<float> with_lead_in = renderJob(job, 0.5, 960);
    CHECK(with_lead_in.size() == expected.size() + 960);
    CHECK(std::equal(expected.begin(), expected.end(), with_lead_in.begin() + 960));
    job.shape = TxShape::RobustFrames;
    std::vector<float> chirped;
    for (const std::vector<std::uint8_t>& member : members) {
        const std::vector<float> one =
            robustFrame(Band::Wide, Modulation::Dqpsk, member, bits, 0.5);
        chirped.insert(chirped.end(), one.begin(), one.end());
    }
    CHECK(renderJob(job, 0.5, 0) == chirped);
}

ULTRA_TEST(aBurstJobCarriesItsChirpOrder) {
    // link's mark is the burst's chirp order, and renderJob is the station's only way to the air,
    // so the order rides the job into robustBurst.
    const std::size_t bits = phy::robustAirBits(Band::Wide, Modulation::Dqpsk, 648);
    TxJob job;
    job.shape = TxShape::RobustBurst;
    job.order = sync::ChirpOrder::DownUp;
    std::vector<std::vector<std::uint8_t>> members(2, std::vector<std::uint8_t>(bits / 8, 0x5A));
    for (const std::vector<std::uint8_t>& member : members)
        job.frames.push_back({Modulation::Dqpsk, member, bits});
    const std::vector<float> down_up =
        robustBurst(Modulation::Dqpsk, members, bits, 0.5, {Band::Wide, sync::ChirpOrder::DownUp});
    CHECK(renderJob(job, 0.5, 0) == down_up);
    job.order = sync::ChirpOrder::UpDown;
    const std::vector<float> up_down = renderJob(job, 0.5, 0);
    CHECK(up_down == robustBurst(Modulation::Dqpsk, members, bits, 0.5, {Band::Wide}));
    CHECK(up_down.size() == down_up.size() && up_down != down_up);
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
