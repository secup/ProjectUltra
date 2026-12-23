#include "render_bound/jobs.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::renderbound {

namespace {

// The engine's transmit level, and the lead-in a 500 ms VOX attack takes (StationCore's).
constexpr double kPeak = engine::StationSettings{}.peak;
constexpr auto kVoxLeadIn = static_cast<std::size_t>(tx::voxLeadInSamples(24000));
constexpr std::size_t kNarrowMembers[] = {2, 4};

wire::StationHash hashOf(const char* callsign) {
    const std::optional<wire::Callsign> parsed = wire::makeCallsign(callsign);
    if (!parsed) throw std::logic_error("not a callsign");
    return wire::hashCallsign(*parsed);
}

// The call the jobs belong to: its two stations and the key its data frames are sealed with.
struct Call {
    wire::StationHash from = hashOf("W1AW");
    wire::StationHash to = hashOf("K1JT");
    std::uint32_t data_key;
};

// DATA frame `seq` as DataSender::frameOf builds it: a file's bytes after the header (uniform,
// as a compressed file's are), sealed under the call's key, through the rung's code.
tx::TxFrame dataFrame(const fec::Codec& codec, Modulation modulation, std::uint16_t seq,
                      const Call& call, std::uint64_t& state) {
    const fec::CodeSpec& code = codec.spec();
    std::vector<std::uint8_t> content(wire::contentBytes(code.info_bits / 8));
    std::vector<std::uint8_t> file(wire::dataCapacityBytes(content.size()));
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    const wire::DataHeader header{.seq = seq,
                                  .offset = static_cast<std::uint32_t>(seq * file.size()),
                                  .from_origin = wire::kFarFromOrigin,
                                  .move_epoch = 0};
    wire::packData(header, file, content);
    std::vector<std::uint8_t> block(code.info_bits / 8);
    wire::sealInfoBlock(content, call.data_key, block);
    tx::TxFrame frame{.modulation = modulation,
                      .air = std::vector<std::uint8_t>((code.air_bits + 7) / 8),
                      .air_bits = code.air_bits};
    codec.encode(block, frame.air);
    return frame;
}

// The burst's descriptor as DataSender::descriptorOf builds it, encoded.
std::vector<std::uint8_t> descriptorAir(const Call& call, RungCode rung, std::size_t members,
                                        const fec::CodeSpec& code) {
    return tx::ofdmDescriptorAir(
        {.seq = 0,
         .from = call.from,
         .to = call.to,
         .body = wire::Descriptor{
             .frames = static_cast<std::uint8_t>(members),
             .codewords = static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
             .rung = rung,
             .full_anchor = true,
             .window_base = 0,
             .move_epoch = 0}});
}

Band bandOf(Geometry geometry) {
    return geometry == Geometry::Narrow ? Band::Narrow : Band::Wide;
}

const phy::OfdmGeometry& geometryOf(Geometry geometry) {
    return phy::ofdmOf(bandOf(geometry));
}

// The case's OFDM member shape: every OFDM rung has one on both geometries (phy).
rx::OfdmDataShape ofdmShapeOf(const Case& c) {
    const std::optional<rx::OfdmDataShape> shape =
        rx::ofdmDataShape(geometryOf(c.geometry), c.rung);
    if (!shape) throw std::logic_error("no OFDM shape for a case");
    return *shape;
}

// The case's job on `seed`: its file depends on the seed, geometry, rung and members only, so
// every keying, order and cache of a case renders the same frames.
tx::TxJob jobFor(const Case& c, std::uint64_t seed) {
    std::uint64_t state = seed * 0x100000001B3ULL + std::uint64_t{c.rung.value} * 64U +
                          std::uint64_t{c.members} * 4U + static_cast<std::uint64_t>(c.geometry);
    const Call call{.data_key = wire::dataKey(wire::pairKey(hashOf("W1AW"), hashOf("K1JT")),
                                              static_cast<std::uint16_t>(seed))};
    const Rung& rung = *rungOfCode(c.rung);
    const bool robust = c.geometry == Geometry::Robust;
    const fec::CodeSpec code = robust ? rx::robustDataShape(rung).code : ofdmShapeOf(c).code;
    const fec::Codec codec(code);
    tx::TxJob job{};
    job.order = c.order;
    job.shape = robust ? tx::TxShape::RobustBurst : tx::TxShape::OfdmBurst;
    if (!robust) {
        job.band = bandOf(c.geometry);
        job.rung = c.rung;
        job.descriptor_air = descriptorAir(call, c.rung, c.members, code);
    }
    const Modulation modulation = robust ? rx::robustDataShape(rung).modulation : rung.modulation;
    for (std::size_t m = 0; m < c.members; ++m)
        job.frames.push_back(
            dataFrame(codec, modulation, static_cast<std::uint16_t>(m), call, state));
    return job;
}

// From dispatch until Playout holds the audio: the render, the key-down's audio and the submit,
// what Inline charges R for.
template <typename Render>
std::int64_t timed(std::unique_ptr<audio::KeyDownAudio>& kept, bool vox, std::size_t lead_in,
                   Render render) {
    audio::KeyingTiming keying{};
    keying.method = vox ? audio::KeyingMethod::Vox : audio::KeyingMethod::Ptt;
    audio::Playout playout(keying, 1);
    const auto start = std::chrono::steady_clock::now();
    audio::KeyDown key_down{.not_before = 0,
                            .frames_ready = 0,
                            .decided = 0,
                            .lead_in = lead_in,
                            .audio = std::make_unique<audio::KeyDownAudio>(render())};
    const audio::KeyDownAudio* audio = key_down.audio.get();
    const bool queued = playout.submit(std::move(key_down));
    const auto end = std::chrono::steady_clock::now();
    if (!queued) throw std::logic_error("Playout refused a key-down");
    kept = std::make_unique<audio::KeyDownAudio>(
        std::vector<float>(audio->prefix().begin(), audio->prefix().end()));
    return std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count();
}

}  // namespace

std::vector<Case> casesFor(bool wide, bool narrow, bool ptt, bool vox) {
    std::vector<Case> cases;
    std::vector<bool> keyings;
    if (ptt) keyings.push_back(false);
    if (vox) keyings.push_back(true);
    for (const bool keying : keyings) {
        for (const sync::ChirpOrder order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
            for (const Rung& rung : kRungs) {
                const bool ofdm = isOfdm(rung);
                if (wide)
                    cases.push_back({ofdm ? Geometry::Wide : Geometry::Robust, rung.code,
                                     engine::dataWindow(Band::Wide, rung.code), keying, order});
                if (narrow && ofdm)
                    for (const std::size_t members : kNarrowMembers)
                        cases.push_back({Geometry::Narrow, rung.code, members, keying, order});
            }
        }
    }
    return cases;
}

Timed timeCase(const Case& c, std::uint64_t seed) {
    const tx::TxJob job = jobFor(c, seed);
    const std::size_t lead_in = c.vox ? kVoxLeadIn : 0;
    std::unique_ptr<audio::KeyDownAudio> cold;
    if (c.geometry == Geometry::Robust) {
        const std::int64_t ns =
            timed(cold, c.vox, lead_in, [&] { return tx::renderJob(job, kPeak, lead_in); });
        return {.cold_ns = ns, .hot_ns = 0, .same_audio = true};
    }
    tx::OfdmRenderCache empty(kPeak);
    const std::int64_t cold_ns =
        timed(cold, c.vox, lead_in, [&] { return tx::renderJob(job, lead_in, empty); });
    // Rendered ahead as StationCore's renderAhead does: the head, then every member.
    tx::OfdmRenderCache ahead(kPeak);
    const phy::OfdmTables tables = phy::ofdmTables(ofdmShapeOf(c).shape);
    ahead.prepareHead(tables, job.descriptor_air, job.order, job.anchored);
    for (const tx::TxFrame& frame : job.frames)
        ahead.prepare(tables, c.rung, frame.air);
    std::unique_ptr<audio::KeyDownAudio> hot;
    const std::int64_t hot_ns =
        timed(hot, c.vox, lead_in, [&] { return tx::renderJob(job, lead_in, ahead); });
    const std::span<const float> a = cold->prefix();
    const std::span<const float> b = hot->prefix();
    return {.cold_ns = cold_ns,
            .hot_ns = hot_ns,
            .same_audio = std::equal(a.begin(), a.end(), b.begin(), b.end())};
}

}  // namespace ultra::renderbound
