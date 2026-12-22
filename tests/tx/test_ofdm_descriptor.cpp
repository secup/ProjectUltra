// M5 S3: the OFDM burst's descriptor on the air (docs/design/tx.md, The OFDM burst; link.md,
// Shape). It sits between the anchor and member 0, at sync's place for it, rendered from its own
// shape (QPSK at the geometry's pilot spacing, kDescriptorRung's clip), and its air decodes back
// to the frame under the pair key alone.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <variant>
#include <vector>

#include "base/bits.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr std::size_t kMembers = 3;
constexpr wire::StationHash kFrom{0x123456};
constexpr wire::StationHash kTo{0x654321};

wire::ControlFrame descriptorFrame() {
    return {.seq = 0,
            .from = kFrom,
            .to = kTo,
            .body = wire::Descriptor{.frames = 13,
                                     .codewords = 12,
                                     .rung = RungCode{8},
                                     .full_anchor = true,
                                     .window_base = 4321,
                                     .move_epoch = 2}};
}

OfdmAirSettings settingsOf(const phy::OfdmGeometry& g, RungCode rung,
                           const std::vector<float>& taps) {
    const std::optional<OfdmClip> clip = ofdmClip(g, rung);
    return {.peak = kPeak,
            .control = {.clip_ratio = clip ? clip->clip_ratio : 1.0,
                        .iterations = kClipPasses,
                        .unit_gain = true},
            .taps = taps,
            .final_limit = clip ? clip->limit : 1.0};
}

// The largest |a - b| over the span, b read `shift` samples later.
double worstDifference(std::span<const float> a, std::span<const float> b, std::ptrdiff_t shift) {
    double worst = 0.0;
    for (std::size_t n = 0; n + 1 < a.size(); ++n)
        worst = std::max(
            worst,
            static_cast<double>(std::abs(
                a[n] - b[static_cast<std::size_t>(static_cast<std::ptrdiff_t>(n) + shift)])));
    return worst;
}

struct Fit {
    double aligned = 0.0;
    double shifted = 1e9;
};

// A frame's first LTS sample in some audio.
struct FrameAt {
    std::span<const float> audio;
    std::size_t at;
};

// A frame's body in the burst (its first and last symbols aside: the joins' cuts) against the
// same frame rendered alone.
void fitBody(FrameAt burst, FrameAt alone, std::size_t frame_samples, std::size_t symbol,
             Fit& fit) {
    const std::size_t length = frame_samples - 2 * symbol;
    const std::span<const float> mine = burst.audio.subspan(burst.at + symbol, length + 1);
    const std::span<const float> own = alone.audio.subspan(alone.at + symbol, length + 1);
    fit.aligned = std::max(fit.aligned, worstDifference(mine, own, 0));
    fit.shifted = std::min(fit.shifted, worstDifference(mine, own, 1));
}

}  // namespace

// The descriptor's shape: 160 information bits (16 content bytes and the CRC) in 648 QPSK air
// bits at the geometry's pilot spacing, on both geometries.
ULTRA_TEST(theDescriptorShapeIsQpskAtTheGeometrysSpacing) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const OfdmDescriptorShape d = ofdmDescriptorShape(*g);
        CHECK(d.shape.geometry == *g && d.shape.modulation == Modulation::Qpsk);
        CHECK(d.shape.air_bits == 648 && d.code.air_bits == 648 && d.code.info_bits == 160);
        CHECK(d.shape.pilot_spacing == phy::pilotSpacing(*g));
        CHECK(fec::isValid(d.code));
    }
}

// The descriptor's air decodes, from clean soft bits, to the frame it was built from, under the
// pair key; under the call's data key, or the other direction's pair key, it does not.
ULTRA_TEST(theDescriptorsAirDecodesUnderThePairKeyAlone) {
    const wire::ControlFrame frame = descriptorFrame();
    const std::vector<std::uint8_t> air = ofdmDescriptorAir(frame);
    const fec::CodeSpec code = ofdmDescriptorShape(phy::kWideOfdm).code;
    CHECK(air.size() == code.air_bits / 8);
    std::vector<fec::Llr> llrs(code.air_bits);
    for (std::size_t i = 0; i < code.air_bits; ++i)
        llrs[i] = bitOf(air, i) != 0 ? -8.0F : 8.0F;
    fec::Codec codec(code);
    const auto decode = [&](std::uint32_t key, std::vector<std::uint8_t>& block) {
        return codec.decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block).stop ==
               fec::DecodeStop::Accepted;
    };
    std::vector<std::uint8_t> block(code.info_bits / 8);
    CHECK(!decode(wire::dataKey(wire::pairKey(kFrom, kTo), 1), block));
    CHECK(!decode(wire::pairKey(kTo, kFrom), block));
    CHECK(decode(wire::pairKey(kFrom, kTo), block));
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::openInfoBlock(block, content);
    const std::optional<wire::ControlFrame> parsed = wire::parseControl(content);
    CHECK(parsed.has_value() && std::holds_alternative<wire::Descriptor>(parsed->body));
    if (!parsed || !std::holds_alternative<wire::Descriptor>(parsed->body)) return;
    const auto& d = std::get<wire::Descriptor>(parsed->body);
    CHECK(d.frames == 13 && d.codewords == 12 && d.rung == RungCode{8} && d.full_anchor &&
          d.window_base == 4321 && d.move_epoch == 2);
}

// A first burst's header takes the same place: it decodes to a block only the station called opens.
ULTRA_TEST(aCallBurstsAirDecodesUnderTheCallsKeyAlone) {
    const std::uint32_t callee_key = 0x12345678;
    const wire::ControlFrame frame{7, kFrom, kTo, wire::CallBurst{1, RungCode{4}, 170, 58}};
    const std::vector<std::uint8_t> air = callBurstAir(frame, callee_key);
    const fec::CodeSpec code = ofdmDescriptorShape(phy::kWideOfdm).code;
    CHECK(air.size() == code.air_bits / 8);
    std::vector<fec::Llr> llrs(code.air_bits);
    for (std::size_t i = 0; i < code.air_bits; ++i)
        llrs[i] = bitOf(air, i) != 0 ? -8.0F : 8.0F;
    fec::Codec codec(code);
    std::vector<std::uint8_t> block(code.info_bits / 8);
    const std::uint32_t pair = wire::pairKey(kFrom, kTo);
    CHECK(codec.decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &pair}, block).stop !=
          fec::DecodeStop::Accepted);
    const std::uint32_t key = wire::callPairKey(kFrom, kTo, callee_key);
    CHECK(codec.decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block).stop ==
          fec::DecodeStop::Accepted);
    const auto opened = wire::openCallBurst(block, {kTo, callee_key});
    CHECK(opened && opened->from == kFrom && opened->seq == 7);
    CHECK(!wire::openCallBurst(block, {kTo, callee_key + 1}));
}

// A burst with its descriptor: the descriptor's body sits at sync's place for it (after the
// anchor) and every member at memberStart(k), each matching its frame rendered alone and one
// sample off not; the layout counts the descriptor's frame, the burst is layout.total long and
// reaches its PEP. A burst without one keeps slice 1's places.
ULTRA_TEST(aBurstsDescriptorAndMembersSitAtSyncsPlaces) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        const RungCode rung{8};
        std::optional<BuiltFrame> member = designFrame(*g, rung);
        CHECK(member.has_value());
        if (!member) continue;
        std::uint64_t state = 0x64657363;  // "desc"
        std::vector<std::vector<std::uint8_t>> airs;
        airs.reserve(kMembers);
        for (std::size_t k = 0; k < kMembers; ++k)
            airs.push_back(seededAir(member->air.size(), state));
        const std::vector<std::uint8_t> descriptor = ofdmDescriptorAir(descriptorFrame());
        const OfdmBurst burst = ofdmBurst(member->tables, rung,
                                          OfdmBurstAirs{.descriptor = descriptor, .members = airs},
                                          sync::ChirpOrder::UpDown, kPeak);
        const OfdmBurstLayout& layout = burst.layout;
        const phy::OfdmShape descriptor_shape = ofdmDescriptorShape(*g).shape;
        CHECK(layout.places.descriptor_samples == phy::frameSamples(descriptor_shape));
        CHECK(layout.places.memberStart(0) ==
              layout.places.anchor_samples + layout.places.descriptor_samples);
        CHECK(burst.samples.size() == layout.total);
        CHECK(layout.total == ofdmBurstLayout(member->tables.shape, kMembers).total +
                                  layout.places.descriptor_samples);
        const std::vector<float> taps =
            bandFilterTaps(ofdmBand(*g, sync::ofdmChirp(*g))).value_or(std::vector<float>{});
        const std::size_t symbol = phy::symbolSamples(*g);
        Fit fit;
        const OfdmKeyDown head =
            ofdmKeyDown(phy::ofdmTables(descriptor_shape), descriptor, sync::ChirpOrder::UpDown,
                        settingsOf(*g, kDescriptorRung, taps));
        fitBody({burst.samples, layout.lead + layout.places.anchor_samples},
                {head.samples, head.frame_start}, layout.places.descriptor_samples, symbol, fit);
        const Fit descriptor_fit = fit;
        for (std::size_t k = 0; k < kMembers; ++k) {
            const OfdmFrameOnAir alone =
                ofdmFrameOnAir(member->tables, airs[k], settingsOf(*g, rung, taps));
            fitBody({burst.samples, layout.lead + layout.places.memberStart(k)},
                    {alone.samples, alone.frame_start}, layout.places.member_samples, symbol, fit);
        }
        const double pep = envelopePeak(burst.samples);
        std::printf(
            "fft %zu: descriptor %zu samples (aligned %.2e, off %.2e), members aligned "
            "%.2e, off %.2e, total %zu, PEP %.4f x the peak\n",
            g->fft_size, layout.places.descriptor_samples, descriptor_fit.aligned / kPeak,
            descriptor_fit.shifted / kPeak, fit.aligned / kPeak, fit.shifted / kPeak, layout.total,
            pep / kPeak);
        CHECK(fit.aligned <= 0.02 * kPeak);
        CHECK(fit.shifted >= 0.1 * kPeak);
        CHECK(pep <= kPeak * (1.0 + kLimitTolerance));
    }
}

// renderJob's OfdmBurst with a descriptor is ofdmBurst's with it, after the lead-in.
ULTRA_TEST(anOfdmBurstJobCarriesItsDescriptor) {
    const RungCode rung{8};
    const std::optional<BuiltFrame> member = designFrame(phy::kWideOfdm, rung);
    CHECK(member.has_value());
    if (!member) return;
    std::uint64_t state = 0x6a6f62;  // "job"
    std::vector<std::vector<std::uint8_t>> airs;
    airs.reserve(kMembers);
    for (std::size_t k = 0; k < kMembers; ++k)
        airs.push_back(seededAir(member->air.size(), state));
    TxJob job;
    job.shape = TxShape::OfdmBurst;
    job.band = Band::Wide;
    job.rung = rung;
    job.descriptor_air = ofdmDescriptorAir(descriptorFrame());
    for (const std::vector<std::uint8_t>& air : airs)
        job.frames.push_back({member->tables.shape.modulation, air, member->tables.shape.air_bits});
    const std::vector<float> burst =
        ofdmBurst(member->tables, rung,
                  OfdmBurstAirs{.descriptor = job.descriptor_air, .members = airs},
                  sync::ChirpOrder::UpDown, kPeak)
            .samples;
    const std::vector<float> rendered = renderJob(job, kPeak, 960);
    CHECK(rendered.size() == burst.size() + 960);
    CHECK(std::equal(burst.begin(), burst.end(), rendered.begin() + 960));
}

}  // namespace ultra::tx
