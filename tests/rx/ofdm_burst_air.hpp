#pragma once

// Render a short pair-key descriptor and independently coded DATA frames through
// tx's actual band filter, peak control and overlap-add. The returned TX boundaries
// are the timing oracle for the reader, independent of its prediction from the chirp.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx::burst_test {

inline constexpr RungCode kRung{5};
inline constexpr RungCode kControl{4};
inline constexpr fec::CodeSpec kDescriptorCode{
    .info_bits = 8 * (wire::kShortContentBytes + wire::kCrcBytes),
    .air_bits = tx::kShortControlAirBits};

// The value of an optional the fixture's own constants always give: a test fails (and gets a
// default) when one does not, rather than reading an empty optional.
template <typename T>
T required(std::optional<T>&& value) {
    CHECK(value.has_value());
    return std::move(value).value_or(T{});
}

inline phy::OfdmShape descriptorShape(const phy::OfdmGeometry& geometry) {
    return required(phy::ofdmShape(geometry, kControl, kDescriptorCode.air_bits));
}

inline constexpr std::uint16_t kCall = 11;
inline constexpr std::array kShapes{test::kShortControl};

inline std::uint32_t keyFor(std::uint16_t seq) {
    return wire::dataKey(wire::pairKey({1}, {2}), seq);
}

inline OfdmBurstExpectation burstExpectation(const phy::OfdmGeometry& geometry,
                                             sync::ChirpOrder order, std::size_t members,
                                             Acceptance accepts, RungCode settled = kRung) {
    return {.geometry = &geometry,
            .descriptor_shape = descriptorShape(geometry),
            .descriptor_code = kDescriptorCode,
            .settled_rung = settled,
            .window = members,
            .from = {1},
            .to = {2},
            .order = order,
            .accepts = std::move(accepts)};
}

inline Expectation expect(const phy::OfdmGeometry& geometry, sync::ChirpOrder order,
                          std::size_t members, std::uint16_t call = kCall) {
    const auto data = [key = keyFor(call)](std::span<const std::uint8_t> block,
                                           const fec::CodeSpec&) {
        return wire::infoBlockAccepts(block, &key);
    };
    return {.accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; },
            .known = {},
            .ofdm_burst = burstExpectation(geometry, order, members, data)};
}

struct Burst {
    std::vector<float> audio;
    std::vector<std::vector<std::uint8_t>> blocks;
    std::vector<std::size_t> boundaries;
    std::size_t anchor = 0;
    std::size_t descriptor = 0;
};

inline tx::OfdmAirSettings settings(const phy::OfdmGeometry& geometry, RungCode rung,
                                    std::span<const float> taps) {
    const auto clip = required(tx::ofdmClip(geometry, rung));
    return {.peak = test::kPeak,
            .control = {.clip_ratio = clip.clip_ratio,
                        .iterations = tx::kClipPasses,
                        .unit_gain = true},
            .taps = taps,
            .final_limit = clip.limit};
}

// The first seq of the fixture's bursts and of their epoch.
inline constexpr std::uint16_t kFirstSeq = 8191;

// full_anchor false: a chirpless burst's descriptor (S7, rx.md, OFDM bursts without the anchor).
inline wire::ControlFrame announce(std::size_t members, RungCode rung, bool full_anchor = true) {
    const auto data = ofdmDataCode(*rungOfCode(rung));
    const wire::Descriptor body{
        .frames = static_cast<std::uint8_t>(members),
        .codewords = static_cast<std::uint8_t>(data.air_bits / tx::kShortControlAirBits),
        .rung = rung,
        .full_anchor = full_anchor,
        .window_base = kFirstSeq,
        .move_epoch = 3};
    return {0, {1}, {2}, body};
}

// The descriptor after its anchor (the chirp at `anchor`), or alone (none: chirpless).
inline tx::OfdmFrameOnAir header(
    const phy::OfdmGeometry& g, sync::ChirpOrder order, const wire::ControlFrame& desc,
    std::span<const float> taps,
    std::optional<sync::ChirpLength> anchor = sync::ChirpLength::Full) {
    const auto& code = kDescriptorCode;
    const fec::Codec codec(code);
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(desc, content);
    std::vector<std::uint8_t> block(code.info_bits / 8);
    wire::sealInfoBlock(content, wire::pairKey(desc.from, desc.to), block);
    std::vector<std::uint8_t> air(code.air_bits / 8);
    codec.encode(block, air);
    const auto tables = phy::ofdmTables(descriptorShape(g));
    if (!anchor) return tx::ofdmFrameOnAir(tables, air, settings(g, kControl, taps));
    auto head = tx::ofdmKeyDown(tables, air, order, settings(g, kControl, taps), *anchor);
    const auto span = head.frame_start - head.chirp_start;
    return {.samples = std::move(head.samples),
            .frame_start = head.chirp_start,
            .frame_samples = span + head.frame_samples,
            .lts_samples = span + phy::kLtsSymbols * phy::symbolSamples(g)};
}

struct Contents {
    RungCode rung = kRung;
    std::optional<wire::ControlFrame> descriptor{};
    std::optional<std::size_t> distinct{};
    std::uint32_t data_key = keyFor(kCall);
    bool chirpless = false;  // no anchor, the descriptor first (its default says full_anchor false)
    sync::ChirpLength anchor = sync::ChirpLength::Full;  // the anchor's chirp
};

inline Burst render(const phy::OfdmGeometry& g, sync::ChirpOrder order, std::size_t members,
                    const Contents& contents = {}) {
    const auto& [rung, descriptor, distinct, data_key, chirpless, anchor] = contents;
    const auto data = required(ofdmDataShape(g, rung));
    const fec::Codec codec(data.code);
    const auto tables = phy::ofdmTables(data.shape);
    const auto taps = required(tx::bandFilterTaps(tx::ofdmBand(g, sync::ofdmChirp(g))));
    const auto tx_settings = settings(g, rung, taps);
    std::vector<tx::OfdmFrameOnAir> frames;
    frames.push_back(header(g, order, descriptor.value_or(announce(members, rung, !chirpless)),
                            taps, chirpless ? std::nullopt : std::optional(anchor)));
    Burst burst;
    for (std::size_t k = 0; k < members; ++k) {
        auto& block = burst.blocks.emplace_back(data.code.info_bits / 8);
        const auto index = k % distinct.value_or(members);
        std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
        const auto payload =
            test::randomInfo(wire::dataCapacityBytes(content.size()), 52001 + index);
        wire::DataHeader fields{};
        fields.seq = static_cast<std::uint16_t>(kFirstSeq + index);
        fields.from_origin = wire::fromOrigin(fields.seq, kFirstSeq);
        fields.move_epoch = 3;
        wire::packData(fields, payload, content);
        wire::sealInfoBlock(content, data_key, block);
        std::vector<std::uint8_t> air(data.code.air_bits / 8);
        codec.encode(block, air);
        frames.push_back(tx::ofdmFrameOnAir(tables, air, tx_settings));
    }
    const auto rendered = tx::assembleMembers(frames, test::kPeak, taps);
    burst.audio.resize(static_cast<std::size_t>(kSampleRateHz));
    burst.anchor = burst.audio.size() + rendered.frame_starts.front();
    burst.descriptor =
        burst.anchor + (chirpless ? 0 : sync::anchorSamples(sync::ofdmChirp(g, anchor)));
    for (std::size_t k = 1; k <= members; ++k)
        burst.boundaries.push_back(burst.audio.size() + rendered.frame_starts[k]);
    burst.boundaries.push_back(burst.boundaries.back() + frames.back().frame_samples);
    burst.audio.insert(burst.audio.end(), rendered.samples.begin(), rendered.samples.end());
    return burst;
}

// short_chirp: the receiver holds the band's short chirp too (a station's).
inline std::vector<RxEvent> receive(std::span<const float> audio, const Expectation& expected,
                                    std::size_t piece,
                                    std::span<const RobustShape> shapes = kShapes,
                                    bool short_chirp = false) {
    CHECK(expected.ofdm_burst.has_value());
    if (!expected.ofdm_burst) return {};
    const phy::OfdmGeometry& geometry = *expected.ofdm_burst->geometry;
    RobustReceiver receiver(sync::ofdmChirpBand(geometry), shapes, expected.accepts, std::nullopt,
                            short_chirp
                                ? std::optional(sync::ofdmChirp(geometry, sync::ChirpLength::Short))
                                : std::nullopt);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    while (!audio.empty()) {
        const auto take = std::min(piece, audio.size());
        receiver.push(audio.first(take), events);
        audio = audio.subspan(take);
    }
    receiver.finish(events);
    if (std::ranges::find(events, RxEventKind::FrameDecoded, &RxEvent::kind) != events.end())
        CHECK(receiver.heldReceptions() == 0);
    return events;
}

}  // namespace ultra::rx::burst_test
