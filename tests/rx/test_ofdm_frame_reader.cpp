#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/ofdm_frame_reader.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

// A frame the reader may meet, built once: its tables and its codec.
struct Built {
    phy::OfdmTables tables;
    std::unique_ptr<fec::Codec> codec;
    OfdmCandidate candidate() const { return {.tables = &tables, .codec = codec.get()}; }
};

Built build(const phy::OfdmGeometry& g, std::uint8_t code, std::size_t cells = 2592) {
    const Rung& rung = *rungOfCode({code});
    const fec::CodeSpec spec = test::ofdmCode(rung, cells);
    return {.tables = phy::ofdmTables({.geometry = g,
                                       .modulation = rung.modulation,
                                       .pilot_spacing = phy::pilotSpacing(g, rung),
                                       .air_bits = spec.air_bits}),
            .codec = std::make_unique<fec::Codec>(spec)};
}

const sync::ChirpGeometry& chirpOf(const phy::OfdmGeometry& g) {
    return g == phy::kNarrowOfdm ? sync::kNarrowChirp : sync::kWideChirp;
}

OfdmOrigin originOf(const phy::OfdmGeometry& g, const test::OfdmAir& air,
                    double chirp_cfo_hz = 7.3) {
    return {.first = air.first,
            .stride = static_cast<double>(phy::symbolSamples(g)),
            .chirp_cfo_hz = chirp_cfo_hz,
            .phantom_bound_hz = sync::phantomBoundHz(chirpOf(g))};
}

Acceptance acceptsSent(const test::OfdmAir& air) {
    return [&sent = air.info](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
        return std::equal(info.begin(), info.end(), sent.begin(), sent.end());
    };
}

struct Run {
    OfdmDecision decision;
    std::size_t decided_at = 0;  // the stream's end when the decision came
};

// The air read with `candidates` (of one geometry), the stream pushed `piece` samples at a time;
// the caller keeps it from sample `from` on.
Run read(std::span<const OfdmCandidate> candidates, const test::OfdmAir& air, double chirp_cfo_hz,
         std::size_t piece, std::size_t from = 0) {
    const phy::OfdmGeometry& g = candidates.front().tables->shape.geometry;
    phy::OfdmFrontEnd front_end(g);
    OfdmFrameReader reader(front_end, candidates, originOf(g, air, chirp_cfo_hz), acceptsSent(air));
    const std::span<const dsp::Complex> kept = std::span(air.analytic).subspan(from);
    std::size_t have = 0;
    while (have < kept.size()) {
        have = std::min(kept.size(), have + piece);
        if (const std::optional<OfdmDecision> d = reader.advance(kept.first(have), from))
            return {.decision = *d, .decided_at = from + have};
    }
    return {.decision = reader.finish(kept, from), .decided_at = from + have};
}

double frameEnd(const phy::OfdmGeometry& g, const Built& built, const test::OfdmAir& air) {
    const std::size_t symbols = phy::kLtsSymbols + phy::dataSymbols(built.tables.shape);
    return air.first + static_cast<double>(symbols * phy::symbolSamples(g));
}

// A fresh two-symbol read, independent of the incremental grids and data residuals.
struct Meter {
    double db;
    double residual;
    double error;
};

Meter meterAt(const Built& built, const test::OfdmAir& air, double cfo_hz,
              std::optional<double> advance) {
    const phy::OfdmGeometry& g = built.tables.shape.geometry;
    const OfdmOrigin origin = originOf(g, air);
    const phy::OfdmGridRead grid{.first = air.first,
                                 .stride = origin.stride,
                                 .cfo_hz = cfo_hz,
                                 .backoff = advance.value_or(g == phy::kWideOfdm ? 24.0 : 48.0)};
    phy::OfdmFrontEnd front_end(g);
    phy::OfdmCells pair;
    front_end.read(grid, air.analytic, phy::kLtsSymbols, pair);
    const phy::LtsReading lts = phy::readLts(pair, built.tables.lts, grid.stride);
    const std::vector<double> floor = phy::noisePerCarrier(lts);
    double total = 0.0;
    double noise = 0.0;
    for (const auto& cell : lts.channel)
        total += static_cast<double>(std::norm(cell));
    for (const double power : floor)
        noise += power;
    CHECK(lts.heard && noise > 0.0 && total > noise / 2.0);
    return {10.0 * std::log10(total / noise - 0.5), lts.residual_hz, lts.residual_sigma_hz};
}

void checkMeter(const Built& built, const test::OfdmAir& air, const OfdmDecision& d, bool corrected,
                std::optional<double> advance = std::nullopt) {
    const Meter probe = meterAt(built, air, 7.3, advance);
    const Meter other = meterAt(built, air, 7.3 + probe.residual, advance);
    CHECK(std::abs(probe.db - other.db) > 1e-6);
    CHECK(d.chirp_cfo_hz == 7.3);
    CHECK_NEAR(d.lts_residual_hz, probe.residual, 1e-9);
    CHECK_NEAR(d.lts_residual_sigma_hz, probe.error, 1e-9);
    CHECK_NEAR(d.read_cfo_hz, corrected ? 7.3 + probe.residual : 7.3, 1e-9);
    CHECK_NEAR(d.carrier_snr_db, corrected ? other.db : probe.db, 1e-7);
}

}  // namespace

// Every OFDM rung on both geometries, at 30 dB and the chirp's CFO exact: the primary decodes,
// the information is the sent block, the decode's CFO the dial's, within the budget (rx.md,
// OFDM step 6: two grids, each FFT once per grid).
ULTRA_TEST(everyRungDecodesThroughTheFrameReader) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        for (std::uint8_t code = 4; code <= 13; ++code) {
            const Built built = build(g, code);
            const test::OfdmAir air = test::ofdmAir(built.tables, *built.codec, {.seed = code});
            const std::vector<OfdmCandidate> one{built.candidate()};
            const OfdmDecision d = read(one, air, 7.3, 4096).decision;
            const std::size_t symbols = phy::kLtsSymbols + phy::dataSymbols(built.tables.shape);
            CHECK(d.accepted == std::optional<std::size_t>{0} && d.info == air.info);
            CHECK(d.decode == OfdmDecode::Primary && d.fec_attempts == 1);
            CHECK_NEAR(d.read_cfo_hz, 7.3, 0.05);
            // Even without noise the meter sees boundary transients (phy.md, Guard interval).
            // theLtsMeterReadsTheCarrierSnr checks its accuracy with noise.
            CHECK(std::isfinite(d.carrier_snr_db) && d.carrier_snr_db > 20.0);
            CHECK(d.ffts <= 2 * symbols);
            CHECK(d.chirp_cfo_hz == 7.3);
        }
    }
}

// A 2 Hz residual falls inside the wideband phantom bound (4.8 Hz), so the primary
// corrects it. A 6 Hz residual exceeds both bounds (0.5 Hz at 500 Hz) but stays
// unambiguous on the training pair. On both geometries the uncorrected primary
// then fails and the retry must recover the bytes and report its own meter.
ULTRA_TEST(aResidualInsideTheBoundCorrectsThePrimaryOneBeyondItIsTheRetrys) {
    struct Case {
        phy::OfdmGeometry g;
        double dial;
        OfdmDecode decode;
    };
    for (const Case& c : {Case{phy::kWideOfdm, 9.3, OfdmDecode::Primary},
                          Case{phy::kWideOfdm, 13.3, OfdmDecode::Alternate},
                          Case{phy::kNarrowOfdm, 13.3, OfdmDecode::Alternate}}) {
        const Built built = build(c.g, 5);
        const test::OfdmAir air =
            test::ofdmAir(built.tables, *built.codec, {.dial_hz = c.dial, .seed = 3});
        const std::vector<OfdmCandidate> one{built.candidate()};
        const OfdmDecision d = read(one, air, 7.3, 4096).decision;
        CHECK(d.accepted == std::optional<std::size_t>{0} && d.info == air.info);
        CHECK(d.decode == c.decode);
        CHECK(d.fec_attempts == (c.decode == OfdmDecode::Primary ? 1U : 2U));
        CHECK_NEAR(d.lts_residual_hz, c.dial - 7.3, 0.1);
        CHECK_NEAR(d.read_cfo_hz, c.dial, 0.1);
        checkMeter(built, air, d, true);
    }
}

// A frame whose first LTS symbol was not heard (its samples no longer kept when the reader came:
// unheard, never read from samples that are gone) has no noise floor: refused before decoding (no
// FEC attempt, no bit information, the carrier SNR -inf), and decided only once the stream holds
// the whole frame, as a refusal is.
ULTRA_TEST(anUnheardLtsIsRefusedBeforeDecodingAtTheFramesEnd) {
    CHECK(phy::defaultOfdmAdvance(phy::kWideOfdm) == 24);
    CHECK(phy::defaultOfdmAdvance(phy::kNarrowOfdm) == 48);
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const Built built = build(g, 5);
        const test::OfdmAir air = test::ofdmAir(built.tables, *built.codec, {.seed = 4});
        const std::vector<OfdmCandidate> one{built.candidate()};
        // Pin CP minus advance independently of the reader: 128 - 24 and 192 - 48.
        const auto start = static_cast<std::size_t>(air.first) + (g == phy::kWideOfdm ? 104 : 144);
        CHECK(read(one, air, 7.3, 64, start).decision.accepted);
        const Run run = read(one, air, 7.3, 64, start + 1);
        const OfdmDecision& d = run.decision;
        CHECK(!d.accepted && d.decode == OfdmDecode::None && d.fec_attempts == 0);
        CHECK(std::isnan(d.bit_information) && std::isnan(d.read_cfo_hz));
        CHECK(std::isnan(d.lts_residual_hz) && std::isinf(d.carrier_snr_db) &&
              d.carrier_snr_db < 0.0);
        CHECK(static_cast<double>(run.decided_at) >= frameEnd(g, built, air));
        CHECK(static_cast<double>(run.decided_at) < frameEnd(g, built, air) + 64.0);
    }
}

// The stream pushed a sample at a time reads the decision it reads in large pieces, bit for bit,
// with the same FFTs.
ULTRA_TEST(theStreamInAnyPiecesGivesTheSameDecision) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Built built = build(g, 9);
    const test::OfdmAir air =
        test::ofdmAir(built.tables, *built.codec, {.snr_db = 14.0, .seed = 5});
    const std::vector<OfdmCandidate> one{built.candidate()};
    const OfdmDecision whole = read(one, air, 7.3, air.analytic.size()).decision;
    const OfdmDecision single = read(one, air, 7.3, 1).decision;
    CHECK(whole.accepted == single.accepted && whole.info == single.info);
    CHECK(whole.read_cfo_hz == single.read_cfo_hz && whole.ffts == single.ffts);
    CHECK(whole.bit_information == single.bit_information);
    CHECK(whole.lts_residual_hz == single.lts_residual_hz);
}

// The LTS meter is the carrier SNR, per bin, the band's: on AWGN at 0 and 10 dB per-carrier
// Es/N0, its mean over 20 frames reads the Es/N0 within 0.4 dB. At 0 dB a meter that kept the pair
// mean's half of the noise would read 1.8 dB high, one that took all of it off 3 dB low; at 10 dB
// both stay within 0.25 dB, so 10 dB alone could not tell them. (One frame's floor has 2 N_c
// degrees of freedom: +-0.57 dB wideband, +-0.95 at 500 Hz; over 20 frames +-0.13 and +-0.21.)
ULTRA_TEST(theLtsMeterReadsTheCarrierSnr) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const Built built = build(g, 4);
        const std::vector<OfdmCandidate> one{built.candidate()};
        for (const double snr_db : {0.0, 10.0}) {
            double sum = 0.0;
            for (std::uint64_t seed = 1; seed <= 20; ++seed) {
                const test::OfdmAir air =
                    test::ofdmAir(built.tables, *built.codec, {.snr_db = snr_db, .seed = seed});
                sum += read(one, air, 7.3, air.analytic.size()).decision.carrier_snr_db;
            }
            CHECK_NEAR(sum / 20.0, snr_db, 0.4);
        }
    }
}

// Candidates are read in airtime order, each as its last symbol arrives: a short frame sent is
// accepted before the long candidate's end; a long one sent is accepted after the short
// candidate's primary was refused (two FEC attempts), reported under the caller's index.
ULTRA_TEST(candidatesAreReadInAirtimeOrder) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Built long_frame = build(g, 5);
    const Built short_frame = build(g, 5, 1296);
    const std::vector<OfdmCandidate> both{long_frame.candidate(), short_frame.candidate()};
    const test::OfdmAir short_air =
        test::ofdmAir(short_frame.tables, *short_frame.codec, {.seed = 6});
    const Run s = read(both, short_air, 7.3, 256);
    CHECK(s.decision.accepted == std::optional<std::size_t>{1} && s.decision.fec_attempts == 1);
    CHECK(static_cast<double>(s.decided_at) < frameEnd(g, long_frame, short_air));
    CHECK(static_cast<double>(s.decided_at) >=
          std::floor(frameEnd(g, short_frame, short_air) - 24.0));
    const test::OfdmAir long_air = test::ofdmAir(long_frame.tables, *long_frame.codec, {.seed = 7});
    const Run l = read(both, long_air, 7.3, 256);
    CHECK(l.decision.accepted == std::optional<std::size_t>{0} && l.decision.fec_attempts == 2);
    CHECK(l.decision.end == frameEnd(g, long_frame, long_air));
}

// Both grids fail on both candidates. The caller names the shorter one, second in its list.
// Exercise both orders of the two CFOs, so the last attempt cannot supply the meter.
ULTRA_TEST(aRefusalKeepsTheNamedPrimaryMeter) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Built sent = build(g, 5);
    const Built longer = build(g, 5, 3888);
    const std::vector<OfdmCandidate> both{longer.candidate(), sent.candidate()};
    for (const double dial : {9.3, 13.3}) {
        test::OfdmAir air = test::ofdmAir(sent.tables, *sent.codec, {.dial_hz = dial, .seed = 3});
        air.analytic.resize(static_cast<std::size_t>(frameEnd(g, longer, air)));
        phy::OfdmFrontEnd front_end(g);
        const auto refuse = [](std::span<const std::uint8_t>, const fec::CodeSpec&) {
            return false;
        };
        OfdmFrameReader reader(front_end, both, originOf(g, air), refuse, {.named = 1});
        const OfdmDecision d = reader.finish(air.analytic, 0);
        CHECK(!d.accepted && d.reported == 1 && d.decode == OfdmDecode::Primary);
        CHECK(d.fec_attempts == 4 && d.end == frameEnd(g, sent, air));
        CHECK(std::isfinite(d.bit_information));
        checkMeter(sent, air, d, dial == 9.3);
        CHECK(!reader.earliestNeeded());
    }
}

namespace {

void checkSameDecision(const OfdmDecision& a, const OfdmDecision& b) {
    CHECK(a.accepted == b.accepted && a.reported == b.reported && a.info == b.info);
    CHECK(a.decode == b.decode && a.end == b.end && a.read_cfo_hz == b.read_cfo_hz);
    CHECK(a.chirp_cfo_hz == b.chirp_cfo_hz && a.lts_residual_hz == b.lts_residual_hz);
    CHECK(a.lts_residual_sigma_hz == b.lts_residual_sigma_hz);
    CHECK(a.bit_information == b.bit_information && a.carrier_snr_db == b.carrier_snr_db);
    CHECK(a.ffts == b.ffts && a.fec_attempts == b.fec_attempts);
}

// Retain exactly the first FFT sample, then discard just that sample. The probe
// still has both symbols, but only the full history lets the retry see LTS1.
void checkRetryWindow(std::optional<double> advance) {
    const auto& g = phy::kWideOfdm;
    const Built built = build(g, 5);
    const test::OfdmAir air =
        test::ofdmAir(built.tables, *built.codec, {.dial_hz = 13.3, .seed = 3});
    const std::vector<OfdmCandidate> one{built.candidate()};
    const std::span<const dsp::Complex> stream = air.analytic;
    OfdmOrigin origin = originOf(g, air);
    origin.advance = advance;
    const auto start = static_cast<std::size_t>(
        std::floor(air.first + static_cast<double>(g.cp_samples) - advance.value_or(24.0)));
    const auto through = start + phy::symbolSamples(g) + g.fft_size;
    phy::OfdmFrontEnd reference(g);
    OfdmFrameReader full(reference, one, origin, acceptsSent(air));
    const OfdmDecision expected = full.finish(stream, 0);
    CHECK(expected.accepted && expected.decode == OfdmDecode::Alternate &&
          expected.fec_attempts == 2);
    for (const std::size_t trim : {start, start + 1}) {
        phy::OfdmFrontEnd front_end(g);
        OfdmFrameReader reader(front_end, one, origin, acceptsSent(air));
        CHECK(reader.earliestNeeded() == start);
        CHECK(!reader.advance(stream.first(start + g.fft_size), 0));
        CHECK(reader.earliestNeeded() == start);
        CHECK(!reader.advance(stream.first(through), 0));
        CHECK(reader.earliestNeeded() == start);
        const OfdmDecision d = reader.finish(stream.subspan(trim), trim);
        CHECK(std::abs(d.lts_residual_hz) > d.lts_residual_sigma_hz);
        CHECK(!reader.earliestNeeded());
        if (trim == start) {
            checkSameDecision(expected, d);
        } else {
            CHECK(!d.accepted && d.decode == OfdmDecode::Primary && d.fec_attempts == 1);
            checkMeter(built, air, d, false, advance);
        }
    }
}

}  // namespace

ULTRA_TEST(oneSamplePastTheRetainedWindowCostsTheRetry) {
    checkRetryWindow(0.0);
    checkRetryWindow(std::nullopt);
}

// A corrected primary reads both pairs at the probe. A possible raw retry still needs
// data symbol zero even after the primary has consumed it.
ULTRA_TEST(aCorrectedPrimaryReleasesOnlyTheSharedPair) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Built built = build(g, 5);
    const test::OfdmAir air =
        test::ofdmAir(built.tables, *built.codec, {.dial_hz = 9.3, .seed = 3});
    const std::vector<OfdmCandidate> one{built.candidate()};
    const std::span<const dsp::Complex> stream = air.analytic;
    const std::size_t stride = phy::symbolSamples(g);
    const std::size_t data = static_cast<std::size_t>(air.first) + phy::kLtsSymbols * stride;
    const std::size_t keep = data + 104;
    phy::OfdmFrontEnd front_end(g);
    const auto refuse = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; };
    OfdmFrameReader reader(front_end, one, originOf(g, air), refuse);
    CHECK(!reader.advance(stream.first(data + stride), 0));
    CHECK(reader.earliestNeeded() == keep);
    const OfdmDecision d = reader.finish(stream.subspan(keep), keep);
    CHECK(!d.accepted && d.fec_attempts == 2);
    CHECK(d.ffts == 2 * (phy::kLtsSymbols + phy::dataSymbols(built.tables.shape)));
    checkMeter(built, air, d, true);
}

// The short candidate needs the alternate after the longer primary has failed. Release
// everything the reader permits after each push, including the lead before the first FFT.
ULTRA_TEST(aDelayedShortRetrySurvivesMovingHistory) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Built sent = build(g, 5);
    const Built longer = build(g, 5, 3888);
    const std::vector<OfdmCandidate> both{longer.candidate(), sent.candidate()};
    test::OfdmAir air = test::ofdmAir(sent.tables, *sent.codec, {.dial_hz = 13.3, .seed = 3});
    air.analytic.resize(static_cast<std::size_t>(frameEnd(g, longer, air)));
    const std::span<const dsp::Complex> stream = air.analytic;
    const OfdmDecision full = read(both, air, 7.3, stream.size()).decision;
    CHECK(full.accepted == std::optional<std::size_t>{1} && full.decode == OfdmDecode::Alternate);
    CHECK(full.fec_attempts == 3 && full.end == frameEnd(g, sent, air));
    phy::OfdmFrontEnd front_end(g);
    OfdmFrameReader reader(front_end, both, originOf(g, air), acceptsSent(air));
    std::size_t offset = 0;
    for (std::size_t end = 1; end < stream.size(); end += 317) {
        const auto first = reader.earliestNeeded();
        CHECK(first && *first >= offset);
        if (!first || *first < offset) return;
        offset = std::min(end, *first);
        CHECK(!reader.advance(stream.subspan(offset, end - offset), offset));
    }
    CHECK(offset == static_cast<std::size_t>(air.first) + 104);
    const auto result = reader.advance(stream.subspan(offset), offset);
    CHECK(result && !reader.earliestNeeded());
    if (result) checkSameDecision(full, *result);
}

}  // namespace ultra::rx
