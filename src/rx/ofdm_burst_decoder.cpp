#include "rx/ofdm_burst_decoder.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <utility>
#include <variant>

#include "base/units.hpp"
#include "rx/data_shape.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"

namespace ultra::rx {

namespace {

constexpr std::size_t kMaxMembers = wire::kAckMaskBits;  // slots in the ACK mask

bool sameChirp(const sync::ChirpGeometry& a, const sync::ChirpGeometry& b) {
    return a.low_hz == b.low_hz && a.high_hz == b.high_hz && a.sweep_s == b.sweep_s &&
           a.gap_s == b.gap_s && a.ramp_s == b.ramp_s;
}

wire::KnownBits descriptorHead(const OfdmBurstExpectation& expected) {
    if (expected.first_contact) return {};
    // The kind, zero sequence and both addresses are invariant across all recuts.
    const wire::Descriptor body{.frames = static_cast<std::uint8_t>(expected.window),
                                .codewords = 0,
                                .rung = expected.settled_rung,
                                .full_anchor = true,
                                .window_base = 0,
                                .move_epoch = 0};
    std::array<std::uint8_t, wire::kShortContentBytes> content{};
    wire::packControl({0, expected.from, expected.to, body}, content);
    std::array<std::uint8_t, wire::kShortContentBytes> mask{};
    std::fill_n(mask.begin(), wire::kHeadBytes, std::uint8_t{0xFF});
    return wire::knownBlock(content, mask, wire::pairKey(expected.from, expected.to));
}

}  // namespace

std::shared_ptr<Format> FormatCache::get(RungCode rung, const phy::OfdmShape& shape,
                                         const fec::CodeSpec& spec) {
    for (const std::shared_ptr<Format>& format : formats_)
        if (format->rung == rung && format->tables.shape == shape && format->codec.spec() == spec)
            return format;
    return formats_.emplace_back(std::make_shared<Format>(rung, shape, spec));
}

OfdmBurstDecoder::OfdmBurstDecoder(const phy::OfdmShape& settled, const OfdmBurstExpectation& burst,
                                   std::optional<ReadBudget> read_budget,
                                   std::shared_ptr<PriorPool> path_pool, FormatCache& formats)
    : front(settled.geometry),
      places(
          sync::ofdmBurstPlaces(settled, burst.window, phy::frameSamples(burst.descriptor_shape))),
      short_places(sync::hasShortChirp(sync::ofdmChirpBand(settled.geometry))
                       ? std::optional(sync::ofdmBurstPlaces(
                             settled, burst.window, phy::frameSamples(burst.descriptor_shape),
                             sync::ChirpLength::Short))
                       : std::nullopt),
      chirpless(sync::ofdmChirplessPlaces(settled, burst.window,
                                          phy::frameSamples(burst.descriptor_shape))),
      expected(burst),
      budget(read_budget),
      descriptor(formats.get(kNoRung, burst.descriptor_shape, burst.descriptor_code)),
      head(descriptorHead(burst)),
      pool(std::move(path_pool)) {
    if (sync::LtsPlacement::resolves(settled.geometry)) placement.emplace(settled.geometry);
    if (burst.reply_window)
        search.emplace(settled.geometry, static_cast<std::size_t>(burst.reply_window->to -
                                                                  burst.reply_window->from + 1));
    // Every rung a member of this length can carry, from the receiver's formats: only the active
    // reader selects a rung, since other detections under this expectation can still be in flight.
    data.reserve(kRungs.size());
    for (const auto& rung : kRungs) {
        const auto member = ofdmDataShape(settled.geometry, rung.code);
        if (member && phy::frameSamples(member->shape) == places.member_samples)
            data.push_back(formats.get(rung.code, member->shape, member->code));
    }
}

Format& OfdmBurstDecoder::format(std::optional<RungCode> rung) {
    if (!rung) return *descriptor;
    const auto it = std::ranges::find_if(
        data, [&](const std::shared_ptr<Format>& format) { return format->rung == *rung; });
    assert(it != data.end());
    return **it;
}

// A block sealed for this burst: by its known parties' key, or as the first contact opens it.
std::optional<FirstBurst> OfdmBurstDecoder::open(std::span<const std::uint8_t> info) const {
    if (info.size() != fec::infoBytes(expected.descriptor_code)) return std::nullopt;
    if (expected.first_contact) return expected.first_contact(info);
    const auto key = wire::pairKey(expected.from, expected.to);
    if (!wire::infoBlockAccepts(info, &key)) {
        if (!expected.repeated) return std::nullopt;
        std::optional<FirstBurst> again = expected.repeated->opens(info);
        return again && again->from == expected.from ? again : std::nullopt;
    }
    std::array<std::uint8_t, wire::kShortContentBytes> content{};
    wire::openInfoBlock(info, content);
    const auto frame = wire::parseControl(content);
    if (!frame || frame->from != expected.from || frame->to != expected.to) return std::nullopt;
    const auto* body = std::get_if<wire::Descriptor>(&frame->body);
    if (!body) return std::nullopt;
    return FirstBurst{.from = expected.from, .descriptor = *body, .accepts = expected.accepts};
}

void OfdmBurstDecoder::pinHead(OfdmCandidate& candidate, bool anchored) const {
    candidate.known = {.values = head.values, .mask = head.mask};
    if (anchored && expected.repeated)
        candidate.otherwise_known = {.values = expected.repeated->known.values,
                                     .mask = expected.repeated->known.mask};
}

std::shared_ptr<PriorPool> OfdmBurstDecoder::firstPool(wire::StationHash caller) const {
    return std::make_shared<PriorPool>(
        PriorPath{.from = caller, .to = expected.to, .carriers = front.geometry().carriers});
}

std::optional<FirstBurst> OfdmBurstDecoder::parse(std::span<const std::uint8_t> info,
                                                  bool anchored) const {
    std::optional<FirstBurst> burst = open(info);
    if (!burst || !burst->accepts || burst->from == wire::kNoStation ||
        burst->from == wire::kEveryStation)
        return std::nullopt;
    const wire::Descriptor* body = &burst->descriptor;
    // A short transfer's tail may announce fewer members than the window (link.md), never more.
    if (body->full_anchor != anchored || body->frames == 0 || body->frames > places.members)
        return std::nullopt;
    // Count short blocks of coded air bits, independent of the DATA code rate.
    const auto it = std::ranges::find_if(
        data, [&](const std::shared_ptr<Format>& format) { return format->rung == body->rung; });
    if (it == data.end() ||
        body->codewords * expected.descriptor_code.air_bits != (*it)->codec.spec().air_bits)
        return std::nullopt;
    return burst;
}

bool isPreparable(const OfdmBurstExpectation& expected) {
    const bool first = static_cast<bool>(expected.first_contact);
    if (!expected.geometry || first == static_cast<bool>(expected.accepts) ||
        (first && (expected.reply_window || expected.from != wire::kNoStation)) ||
        (expected.repeated && (first || !expected.repeated->opens)) || expected.window == 0 ||
        expected.window > kMaxMembers)
        return false;
    const auto& g = *expected.geometry;
    const auto& shape = expected.descriptor_shape;
    const auto& code = expected.descriptor_code;
    const auto& window = expected.reply_window;
    return ofdmDataShape(g, expected.settled_rung) && shape.geometry == g && phy::isValid(shape) &&
           shape.modulation == Modulation::Qpsk && code.info_bits == 8 * wire::kShortBlockBytes &&
           code.air_bits == shape.air_bits && fec::isValid(code) &&
           !(window && window->to < window->from);
}

std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp,
    std::shared_ptr<PriorPool> pool, std::optional<ReadBudget> budget, FormatCache* formats) {
    // A first contact's bursts each open their own pool.
    if (!expected || !isPreparable(*expected) || (expected->first_contact && pool) ||
        !sameChirp(chirp, sync::ofdmChirp(*expected->geometry)))
        return {};
    const auto data = ofdmDataShape(*expected->geometry, expected->settled_rung);
    if (!data) return {};  // isPreparable checked it
    FormatCache own;       // a caller with no cache: the decoder's formats are its own
    auto decoder = std::make_shared<OfdmBurstDecoder>(data->shape, *expected, budget,
                                                      std::move(pool), formats ? *formats : own);
    // rx.md, Read budget: a member's attempts, at most three, fit its own airtime, so none waits on
    // another: the primary, the alternate and the re-read, or a join for one of the last two.
    assert(!budget || 2 * budget->ofdm.read + budget->ofdm.reread <=
                          static_cast<SampleTime>(decoder->places.member_samples));
    return decoder;
}

std::optional<ChirplessPlan> chirplessPlan(const std::shared_ptr<OfdmBurstDecoder>& decoder) {
    if (!decoder || !decoder->expected.reply_window || !decoder->search || !decoder->pool)
        return std::nullopt;
    return ChirplessPlan{.decoder = decoder,
                         .geometry = decoder->expected.geometry,
                         .window = *decoder->expected.reply_window,
                         .search = &*decoder->search,
                         .places = decoder->chirpless,
                         .pool = decoder->pool};
}

}  // namespace ultra::rx
