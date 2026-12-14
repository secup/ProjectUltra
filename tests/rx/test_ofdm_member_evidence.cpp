#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/data_reducer.hpp"
#include "rx/ofdm_frame_reader.hpp"

namespace ultra::rx {

namespace {

// A signature of the selected soft input. The alternate and the primary
// have different gains on this recording.
struct Signature final : DataReducer {
    phy::MemberInformation reduce(const phy::OfdmGeometry& geometry, RungCode rung,
                                  const phy::OfdmTables& tables,
                                  const phy::OfdmSoftCells& soft) const override {
        CHECK(geometry == tables.shape.geometry);
        CHECK(rung == RungCode{5});
        phy::MemberInformation result;
        const auto evidence = phy::ofdmDataEvidence(tables, soft);
        const double gain = evidence.bins.front().sinr;
        result.per_bit.fill(gain / (1.0 + gain));
        return result;
    }
};

struct Member {
    fec::Codec codec;
    phy::OfdmTables tables;
    test::OfdmAir air;

    Member(const phy::OfdmGeometry& geometry, const Rung& rung, double dial)
        : codec(test::ofdmCode(rung)),
          tables(phy::ofdmTables({.geometry = geometry,
                                  .modulation = rung.modulation,
                                  .pilot_spacing = phy::pilotSpacing(geometry, rung),
                                  .air_bits = codec.spec().air_bits})),
          air(test::ofdmAir(tables, codec, {.dial_hz = dial, .seed = 3})) {}

    OfdmDecision read(double bound, bool refuse, bool miss_lts = false) {
        const auto& g = tables.shape.geometry;
        phy::OfdmFrontEnd front(g);
        const Signature reducer;
        const OfdmCandidate candidate{
            .tables = &tables, .codec = &codec, .data_rung = {5}, .reducer = &reducer};
        const OfdmOrigin origin{.first = air.first,
                                .stride = static_cast<double>(phy::symbolSamples(g)),
                                .chirp_cfo_hz = 7.3,
                                .phantom_bound_hz = bound};
        const auto accepts = [&](std::span<const std::uint8_t> info) {
            return !refuse && std::ranges::equal(info, air.info);
        };
        OfdmFrameReader reader(front, std::span(&candidate, 1), origin, accepts);
        const std::size_t from =
            miss_lts ? static_cast<std::size_t>(air.first) + phy::symbolSamples(g) : 0;
        return reader.finish(std::span(air.analytic).subspan(from), from);
    }
};

void checkSameReading(const OfdmDecision& a, const OfdmDecision& b) {
    const auto& x = a.data_evidence;
    const auto& y = b.data_evidence;
    CHECK(a.read_cfo_hz == b.read_cfo_hz);
    CHECK(std::isfinite(a.carrier_snr_db));
    CHECK(a.carrier_snr_db == b.carrier_snr_db);
    CHECK(a.bit_information == b.bit_information);
    CHECK(x.carriers > 0 && x.carriers == y.carriers);
    CHECK(x.hard_evm_db == y.hard_evm_db);
    CHECK(x.information.per_bit == y.information.per_bit);
    for (std::size_t k = 0; k < x.bins.size(); ++k) {
        CHECK(x.bins[k].coded == y.bins[k].coded);
        CHECK(x.bins[k].erased == y.bins[k].erased);
        CHECK(x.bins[k].sinr == y.bins[k].sinr);
    }
}

}  // namespace

// Vary only the bound on the same samples. With the correction outside
// the bound, the good grid is the alternate. Inside, it is the primary.
// Refusing both attempts must keep the primary, whichever grid it was.
ULTRA_TEST(memberEvidenceFollowsTheReportedAttempt) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        // A 6 Hz residual defeats the uncorrected read on both bands while
        // the training pair can still resolve it unambiguously.
        Member frame(g, *rungOfCode({5}), 13.3);
        const auto retry = frame.read(0.0, false);
        const auto primary = frame.read(10.0, false);
        const auto refused = frame.read(0.0, true);
        const auto reversed = frame.read(10.0, true);
        CHECK(retry.accepted && retry.decode == OfdmDecode::Alternate);
        CHECK(primary.accepted && primary.decode == OfdmDecode::Primary);
        CHECK(retry.fec_attempts == 2 && primary.fec_attempts == 1);
        CHECK(!refused.accepted && !reversed.accepted);
        CHECK(refused.fec_attempts == 2 && reversed.fec_attempts == 2);
        CHECK(refused.decode == OfdmDecode::Primary && reversed.decode == OfdmDecode::Primary);
        CHECK(refused.data_evidence.carriers == g.carriers);
        CHECK(refused.read_cfo_hz == 7.3);
        CHECK(refused.data_evidence.hard_evm_db < primary.data_evidence.hard_evm_db);
        checkSameReading(retry, primary);
        checkSameReading(reversed, primary);
        for (const auto* decision : {&retry, &primary, &refused, &reversed}) {
            const auto& data = decision->data_evidence;
            const double gain = data.bins.front().sinr;
            CHECK(data.information.per_bit.front() == gain / (1.0 + gain));
        }
        const auto missing = frame.read(0.0, false, true);
        CHECK(missing.decode == OfdmDecode::None && missing.fec_attempts == 0);
        CHECK(missing.carrier_snr_db == -std::numeric_limits<double>::infinity());
        CHECK(missing.data_evidence.carriers == 0);
        CHECK(std::isnan(missing.data_evidence.hard_evm_db));
        CHECK(std::isnan(missing.data_evidence.information.per_bit.front()));
    }
}

}  // namespace ultra::rx
