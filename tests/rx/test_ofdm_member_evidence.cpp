#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_prior_choice.hpp"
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

    Member(const phy::OfdmGeometry& geometry, const Rung& rung, double dial,
           std::size_t cells = 2592, double snr_db = 30.0)
        : codec(test::ofdmCode(rung, cells)),
          tables(phy::ofdmTables({.geometry = geometry,
                                  .modulation = rung.modulation,
                                  .pilot_spacing = phy::pilotSpacing(geometry),
                                  .air_bits = codec.spec().air_bits})),
          air(test::ofdmAir(tables, codec, {.snr_db = snr_db, .dial_hz = dial, .seed = 3})) {}

    OfdmCandidate candidate(const Signature& reducer) {
        return {.tables = &tables, .codec = &codec, .data_rung = {5}, .reducer = &reducer};
    }

    OfdmDecision read(double bound, bool refuse, bool miss_lts = false) {
        const Signature reducer;
        const std::array one{candidate(reducer)};
        return readWith(one, {}, bound, refuse, miss_lts);
    }

    OfdmDecision readWith(std::span<const OfdmCandidate> candidates, OfdmReaderOptions options,
                          double bound, bool refuse, bool miss_lts = false) const {
        const auto& g = tables.shape.geometry;
        phy::OfdmFrontEnd front(g);
        const OfdmOrigin origin{.first = air.first,
                                .stride = static_cast<double>(phy::symbolSamples(g)),
                                .chirp_cfo_hz = 7.3,
                                .phantom_bound_hz = bound};
        const auto accepts = [&](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
            return !refuse && std::ranges::equal(info, air.info);
        };
        OfdmFrameReader reader(front, candidates, origin, accepts, std::move(options));
        const std::size_t from =
            miss_lts ? static_cast<std::size_t>(air.first) + phy::symbolSamples(g) : 0;
        return reader.finish(std::span(air.analytic).subspan(from), from);
    }
};

void checkSamePrior(const phy::PriorChoice& a, const phy::PriorChoice& b) {
    CHECK(a.chosen.delay_rms_s == b.chosen.delay_rms_s);
    CHECK(a.chosen.doppler_hz == b.chosen.doppler_hz);
    CHECK(a.fit.delay_rms_s == b.fit.delay_rms_s);
    CHECK(a.fit.doppler_hz == b.fit.doppler_hz);
    CHECK(a.contradicted == b.contradicted);
    CHECK(a.evidence.delay.cells > 0);
    CHECK(a.evidence.delay.cells == b.evidence.delay.cells);
    CHECK(a.evidence.delay.sums == b.evidence.delay.sums);
    for (std::size_t i = 0; i < phy::kPriorSteps; ++i)
        CHECK(a.evidence.doppler[i].sums == b.evidence.doppler[i].sums);
}

void checkSameReading(const OfdmDecision& a, const OfdmDecision& b) {
    CHECK(a.prior && b.prior);
    if (a.prior && b.prior) checkSamePrior(*a.prior, *b.prior);
    const auto& x = a.data_evidence;
    const auto& y = b.data_evidence;
    CHECK(a.read_cfo_hz == b.read_cfo_hz);
    CHECK(std::isfinite(a.carrier_snr_db));
    CHECK(a.carrier_snr_db == b.carrier_snr_db);
    CHECK(a.bit_information == b.bit_information);
    CHECK(x.carriers == y.carriers);
    CHECK(std::ranges::equal(a.member_cells.cells, b.member_cells.cells,
                             [](const phy::CellStatistic& p, const phy::CellStatistic& q) {
                                 return p.z == q.z && p.g == q.g;
                             }));
    CHECK(b.member_cells.cells.empty() == (y.carriers == 0));
    if (y.carriers == 0) {
        CHECK(std::isnan(x.hard_evm_db));
        CHECK(std::isnan(x.information.per_bit.front()));
        return;
    }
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
        CHECK(primary.data_evidence.carriers == g.carriers);
        CHECK(retry.fec_attempts == 2 && primary.fec_attempts == 1);
        CHECK(!refused.accepted && !reversed.accepted);
        // Both refused with energy: each DATA member re-read once, refused again (rx.md, Soft
        // re-read), its measurements still the primary's.
        CHECK(refused.fec_attempts == 3 && reversed.fec_attempts == 3);
        CHECK(refused.reread_attempted && !refused.reread_accepted);
        CHECK(reversed.reread_attempted && !reversed.reread_accepted);
        CHECK(!retry.reread_attempted && !primary.reread_attempted);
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
        CHECK(!missing.reread_attempted);
        CHECK(!missing.prior);
        CHECK(missing.carrier_snr_db == -std::numeric_limits<double>::infinity());
        CHECK(missing.data_evidence.carriers == 0 && missing.member_cells.cells.empty());
        CHECK(std::isnan(missing.data_evidence.hard_evm_db));
        CHECK(std::isnan(missing.data_evidence.information.per_bit.front()));
    }
}

// The shorter, non-DATA candidate is tried first even though it is listed
// second. Read each length alone on the same audio for its primary evidence.
ULTRA_TEST(memberPriorAndDataFollowTheNamedPrimaryOnRefusal) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const Rung& rung = *rungOfCode({5});
        Member sent(g, rung, 13.3);
        Member shorter(g, rung, 7.3, 1296);
        const OfdmCandidate control{.tables = &shorter.tables, .codec = &shorter.codec};
        const auto previous = shorter.readWith(std::span(&control, 1), {}, 0.0, false);
        CHECK(previous.accepted && previous.prior);
        if (!previous.prior) continue;
        const auto& history = previous.prior->evidence;
        const Signature reducer;
        const std::array both{sent.candidate(reducer), control};
        for (std::size_t named = 0; named < both.size(); ++named) {
            const auto one = std::span(both).subspan(named, 1);
            const auto alone = sent.readWith(one, {.pooled = history}, 0.0, true);
            const auto refused =
                sent.readWith(both, {.named = named, .pooled = history}, 0.0, true);
            // Only the DATA member (named 0) is re-read.
            CHECK(!alone.accepted && alone.fec_attempts == (named == 0 ? 3U : 2U));
            CHECK(!refused.accepted && refused.fec_attempts == (named == 0 ? 5U : 4U));
            CHECK(refused.reread_attempted == (named == 0) && !refused.reread_accepted);
            CHECK(refused.reported == named && refused.decode == OfdmDecode::Primary);
            CHECK(refused.end == alone.end);
            CHECK(alone.data_evidence.carriers == (named == 0 ? g.carriers : 0));
            checkSameReading(refused, alone);
        }
        // An accepted retry of the other length supersedes the named primary.
        const auto retry = sent.readWith(both, {.named = 1, .pooled = history}, 0.0, false);
        const auto direct =
            sent.readWith(std::span(both).first(1), {.pooled = history}, 10.0, false);
        CHECK(retry.accepted == 0 && retry.reported == 0 && retry.fec_attempts == 4);
        CHECK(direct.accepted == 0 && direct.fec_attempts == 1);
        CHECK(retry.decode == OfdmDecode::Alternate && direct.decode == OfdmDecode::Primary);
        CHECK(direct.data_evidence.carriers == g.carriers);
        checkSameReading(retry, direct);
    }
}

namespace {

// Reads a member of `rung` sent at `snr_db` a cell and holds its cells against those sent.
void checkScatter(const phy::OfdmGeometry& g, const Rung& rung, double snr_db) {
    Member member(g, rung, 7.3, phy::kOfdmMemberCells, snr_db);
    const OfdmCandidate one{
        .tables = &member.tables, .codec = &member.codec, .data_rung = rung.code};
    const OfdmDecision read = member.readWith(std::span(&one, 1), {}, 10.0, false);
    const auto& cells = read.member_cells.cells;
    CHECK(cells.size() == phy::kOfdmMemberCells);
    std::vector<std::uint8_t> air(member.codec.spec().air_bits / 8);
    member.codec.encode(member.air.info, air);
    double error = 0.0;
    double stated = 0.0;
    for (std::size_t d = 0; d < cells.size(); ++d) {
        const dsp::Complex sent = phy::dataCellPoint(member.tables, air, d);
        error += std::norm(cells[d].z / cells[d].g - sent);
        stated += 1.0 / cells[d].g;
    }
    // Both over the noise the air added.
    const double noise = static_cast<double>(phy::kOfdmMemberCells) * powerRatioFromDb(-snr_db);
    std::printf("rung %2d %2zu carriers %.0f dB: error %.2f, stated %.2f of the noise\n",
                static_cast<int>(rung.code.value), g.carriers, snr_db, error / noise,
                stated / noise);
    CHECK(error > 0.9 * noise && error < 1.15 * noise);
    CHECK(stated > 0.9 * error && stated < 1.15 * error);
}

}  // namespace

// The cells a frontend draws (RxEvent::cells) against the cells sent, on every OFDM modulation and
// both bands: each stands on its own ideal point but for the air's known noise and the estimate's
// error, and the noise stated with it is that error's.
ULTRA_TEST(aMembersCellsScatterByTheKnownNoise) {
    std::optional<Modulation> last;
    for (const RungCode code : kOfdmRungCodes) {
        const Rung& rung = *rungOfCode(code);
        if (last == rung.modulation) continue;
        last = rung.modulation;
        for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm})
            for (const double snr_db : {15.0, 20.0, 25.0})
                checkScatter(g, rung, snr_db);
    }
}

}  // namespace ultra::rx
