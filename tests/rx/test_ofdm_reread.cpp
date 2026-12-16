// The soft re-read (docs/design/rx.md, Soft re-read): a refused DATA member read once more with
// its primary decode's extrinsic information as soft data symbols. Its block passes the frame's
// acceptance like any other; its measurements and prior stay the primary's.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_air.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/ofdm_frame_reader.hpp"

namespace ultra::rx {

namespace {

constexpr RungCode kRung{4};  // QPSK R1/4, where the re-read gains most (phy.md, The ceiling)

struct Sent {
    fec::Codec codec;
    phy::OfdmTables tables;
    test::OfdmAir air;

    Sent(const phy::OfdmGeometry& geometry, double snr_db, std::uint64_t seed,
         std::optional<sim::FadingProfile> fading = std::nullopt)
        : codec(test::ofdmCode(*rungOfCode(kRung))),
          tables(phy::ofdmTables({.geometry = geometry,
                                  .modulation = rungOfCode(kRung)->modulation,
                                  .pilot_spacing = phy::pilotSpacing(geometry, *rungOfCode(kRung)),
                                  .air_bits = codec.spec().air_bits})),
          air(test::ofdmAir(tables, codec, {.snr_db = snr_db, .seed = seed, .fading = fading})) {}

    // `data`: read as a DATA member (re-read allowed) or as a control frame (never re-read).
    OfdmDecision read(bool data, bool refuse_all, const OfdmReaderOptions& options = {}) {
        const auto& g = tables.shape.geometry;
        phy::OfdmFrontEnd front(g);
        const OfdmCandidate candidate{
            .tables = &tables, .codec = &codec, .data_rung = data ? kRung : kNoRung};
        const OfdmOrigin origin{.first = air.first,
                                .stride = static_cast<double>(phy::symbolSamples(g)),
                                .chirp_cfo_hz = 7.3,
                                .phantom_bound_hz = 10.0};
        const auto accepts = [&](std::span<const std::uint8_t> info, const fec::CodeSpec& code) {
            CHECK(sameCode(code, codec.spec()));
            return !refuse_all && std::ranges::equal(info, air.info);
        };
        OfdmFrameReader reader(front, std::span(&candidate, 1), origin, accepts, options);
        return reader.finish(air.analytic, 0);
    }
};

void checkPrimaryReading(const OfdmDecision& a, const OfdmDecision& b) {
    CHECK(a.reported == b.reported && a.end == b.end);
    CHECK(a.read_cfo_hz == b.read_cfo_hz);
    CHECK(a.carrier_snr_db == b.carrier_snr_db);
    CHECK(a.bit_information == b.bit_information);
    CHECK(a.data_evidence.carriers == b.data_evidence.carriers);
    CHECK(a.data_evidence.hard_evm_db == b.data_evidence.hard_evm_db);
    CHECK(a.prior.has_value() && b.prior.has_value());
    if (a.prior && b.prior) {
        CHECK(a.prior->chosen.delay_rms_s == b.prior->chosen.delay_rms_s);
        CHECK(a.prior->chosen.doppler_hz == b.prior->chosen.doppler_hz);
        CHECK(a.prior->evidence.delay.sums == b.prior->evidence.delay.sums);
    }
}

}  // namespace

// Frames at QPSK R1/4's waterfall on ITU Poor, both bands: every refused DATA member is re-read
// once (one more decode), a control frame never; a rescued block is the one sent, reported as
// Reread with the primary's measurements; refusing every block refuses the re-read's too. Seeds
// 1-8 and, from a probe of 160 seeds per band at -1 dB (12 wide and 19 narrow rescues, every
// check held), four the re-read rescued: wide 15, 33 and 80, narrow 7 and 124 (4 too, on both).
// On AWGN the re-read gains ~0 (24 seeds at the waterfall rescued none).
// One frame read three ways (a DATA member, a control frame, a DATA member every block refused):
// 1 when the re-read rescued it.
std::size_t checkThreeReads(const phy::OfdmGeometry& g, std::uint64_t seed) {
    Sent sent(g, -1.0, seed, sim::kItuPoor);
    const OfdmDecision member = sent.read(true, false);
    const OfdmDecision control = sent.read(false, false);
    const OfdmDecision refused = sent.read(true, true);
    CHECK(!control.reread_attempted && !control.reread_accepted);
    CHECK(!refused.accepted && !refused.reread_accepted);
    CHECK(refused.reread_attempted == (refused.outcome.stop != fec::DecodeStop::NoEnergy));
    if (control.accepted) {
        CHECK(member.accepted && member.decode == control.decode);
        CHECK(!member.reread_attempted && member.fec_attempts == control.fec_attempts);
        return 0;
    }
    CHECK(member.reread_attempted);
    CHECK(member.fec_attempts == control.fec_attempts + 1);
    checkPrimaryReading(member, refused);
    if (!member.reread_accepted) {
        CHECK(!member.accepted && member.decode == OfdmDecode::Primary);
        return 0;
    }
    CHECK(member.accepted == std::optional<std::size_t>{0});
    CHECK(member.decode == OfdmDecode::Reread && member.info == sent.air.info);
    CHECK(member.outcome.stop == fec::DecodeStop::Accepted);
    return 1;
}

ULTRA_TEST(aRefusedDataMemberIsReReadOnceOnItsPrimarysReading) {
    constexpr std::array<std::uint64_t, 12> kSeeds{1, 2, 3, 4, 5, 6, 7, 8, 15, 33, 80, 124};
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        std::size_t rescued = 0;
        for (const std::uint64_t seed : kSeeds)
            rescued += checkThreeReads(g, seed);
        CHECK(rescued >= 2);
    }
}

// A member whose data symbols are digital silence decodes to NoEnergy: its posterior is 0, and a
// re-read from it would invert every bit, so none is attempted.
ULTRA_TEST(noReReadAfterNoEnergy) {
    for (const auto& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        Sent sent(g, 30.0, 1);
        const auto data_start =
            static_cast<std::size_t>(sent.air.first) + phy::kLtsSymbols * phy::symbolSamples(g);
        std::fill(sent.air.analytic.begin() + static_cast<std::ptrdiff_t>(data_start),
                  sent.air.analytic.end(), dsp::Complex{});
        const OfdmDecision member = sent.read(true, false);
        CHECK(!member.accepted && member.outcome.stop == fec::DecodeStop::NoEnergy);
        CHECK(member.fec_attempts > 0 && !member.reread_attempted && !member.reread_accepted);
    }
}

// rx.md, Read budget: the primary always runs; the alternate and the re-read only while what the
// frame's reads spent plus their own cost fits its budget.
ULTRA_TEST(aReadBeyondTheFramesBudgetIsNotMade) {
    Sent sent(phy::kWideOfdm, -1.0, 1, sim::kItuPoor);
    const OfdmDecision free = sent.read(true, true);
    CHECK(free.reread_attempted);
    const auto budgeted = [&](SampleTime budget, SampleTime read, SampleTime reread) {
        return sent.read(true, true, {.budget = budget, .costs = {.read = read, .reread = reread}});
    };
    const OfdmDecision tight = budgeted(0, 0, 1);
    CHECK(!tight.reread_attempted && tight.fec_attempts + 1 == free.fec_attempts);
    const OfdmDecision fits = budgeted(1, 0, 1);
    CHECK(fits.reread_attempted && fits.fec_attempts == free.fec_attempts);
    for (const SampleTime budget : {0, 1}) {
        const OfdmDecision primary = budgeted(budget, 1, 1);
        CHECK(!primary.reread_attempted && primary.fec_attempts == 1);
        checkPrimaryReading(primary, free);
    }
}

// The re-read is charged after the alternate: at a budget of two reads it runs only on a frame
// whose probe asked for no alternate, at three on every frame. Seeds 1-8 hold both kinds; the first
// of each is enough.
ULTRA_TEST(theReReadIsChargedAfterTheAlternate) {
    std::array<std::size_t, 2> kinds{};  // frames without and with an alternate
    for (std::uint64_t seed = 1; seed <= 8 && (kinds[0] == 0 || kinds[1] == 0); ++seed) {
        Sent sent(phy::kWideOfdm, -1.0, seed, sim::kItuPoor);
        const OfdmDecision free = sent.read(true, true);
        if (!free.reread_attempted) continue;
        const bool alternate = free.fec_attempts == 3;
        ++kinds[alternate ? 1 : 0];
        const auto read = [&](SampleTime budget) {
            return sent.read(true, true, {.budget = budget, .costs = {.read = 1, .reread = 1}});
        };
        CHECK(read(2).reread_attempted == !alternate);
        const OfdmDecision three = read(3);
        CHECK(three.reread_attempted && three.fec_attempts == free.fec_attempts);
    }
    CHECK(kinds[0] > 0 && kinds[1] > 0);
}

namespace {

void checkLastMemberBudget(const burst_test::Burst& sent, bool erased) {
    using namespace burst_test;
    const auto& g = phy::kNarrowOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52003});
    for (const bool budgeted : {false, true}) {
        auto expected = expect(g, order, 2, kCall + 1);  // every member refused
        CHECK(expected.ofdm_burst.has_value());
        if (budgeted)
            expected.read_budget =
                ReadBudget{.decode_bound = 4800, .ofdm = {.read = 4800, .reread = 4800}};
        const auto events = receive(heard.audio, expected, 1024);
        CHECK(events.size() == 3);
        if (events.size() != 3) continue;
        CHECK((events[0].kind == RxEventKind::DescriptorDecoded) == !erased);
        CHECK(events[1].kind == RxEventKind::FrameFailed && events[1].evidence.reread_attempted);
        CHECK(events[2].kind == RxEventKind::FrameFailed);
        CHECK(events[2].evidence.reread_attempted == !budgeted);
    }
}

}  // namespace

// At the burst: with decode_bound one read, the last member is read once while the member before
// it, a frame's airtime earlier, is re-read; without a budget both are. The same with the
// descriptor erased: the last place is the last member either way.
ULTRA_TEST(onlyAMemberOutOfTimeSkipsItsReRead) {
    using namespace burst_test;
    const auto& g = phy::kNarrowOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    for (const bool erased : {false, true}) {
        auto sent = render(g, order, 2);
        if (erased)
            std::fill(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.descriptor),
                      sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.boundaries[0]), 0.0F);
        checkLastMemberBudget(sent, erased);
    }
}

}  // namespace ultra::rx
