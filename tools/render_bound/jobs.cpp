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
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/tx_job.hpp"

namespace ultra::renderbound {

namespace {

// The engine's transmit level, and the lead-in a 500 ms VOX attack takes (StationCore's).
constexpr double kPeak = engine::StationSettings{}.peak;
constexpr std::size_t kVoxLeadIn = 24000 + static_cast<std::size_t>(engine::kVoxLeadInMargin);
constexpr std::size_t kNarrowMembers[] = {2, 4};

// Coded air is the code's output on a scrambled block: uniform bits, drawn here per seed.
std::vector<std::uint8_t> airBits(std::size_t bits, std::uint64_t& state) {
    std::vector<std::uint8_t> air((bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    if (bits % 8 != 0) air.back() &= static_cast<std::uint8_t>(0xFF << (8 - bits % 8));
    return air;
}

const phy::OfdmGeometry& geometryOf(Geometry geometry) {
    return geometry == Geometry::Narrow ? phy::kNarrowOfdm : phy::kWideOfdm;
}

// The case's OFDM member shape: every OFDM rung has one on both geometries (phy).
rx::OfdmDataShape ofdmShapeOf(const Case& c) {
    const std::optional<rx::OfdmDataShape> shape =
        rx::ofdmDataShape(geometryOf(c.geometry), c.rung);
    if (!shape) throw std::logic_error("no OFDM shape for a case");
    return *shape;
}

// The case's job on `seed`: its air depends on the seed, geometry, rung and members only.
tx::TxJob jobFor(const Case& c, std::uint64_t seed) {
    std::uint64_t state = seed * 0x100000001B3ULL + std::uint64_t{c.rung.value} * 64U +
                          std::uint64_t{c.members} * 4U + static_cast<std::uint64_t>(c.geometry);
    const Rung& rung = *rungOfCode(c.rung);
    tx::TxJob job{};
    if (c.geometry == Geometry::Robust) {
        const rx::RobustShape shape = rx::robustDataShape(rung);
        job.shape = tx::TxShape::RobustBurst;
        for (std::size_t m = 0; m < c.members; ++m)
            job.frames.push_back(
                {shape.modulation, airBits(shape.code.air_bits, state), shape.code.air_bits});
        return job;
    }
    const rx::OfdmDataShape shape = ofdmShapeOf(c);
    job.shape = tx::TxShape::OfdmBurst;
    job.geometry = &geometryOf(c.geometry);
    job.rung = c.rung;
    job.descriptor_air = airBits(tx::kDescriptorAirBits, state);
    for (std::size_t m = 0; m < c.members; ++m)
        job.frames.push_back(
            {rung.modulation, airBits(shape.code.air_bits, state), shape.code.air_bits});
    return job;
}

// From dispatch to the audio published to Playout: what Inline charges R for.
template <typename Render>
double timed(std::unique_ptr<audio::KeyDownAudio>& audio, Render render) {
    const auto start = std::chrono::steady_clock::now();
    audio = std::make_unique<audio::KeyDownAudio>(render());
    const auto end = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(end - start).count();
}

}  // namespace

std::vector<Case> casesFor(bool wide, bool narrow, bool ptt, bool vox) {
    std::vector<Case> cases;
    std::vector<bool> keyings;
    if (ptt) keyings.push_back(false);
    if (vox) keyings.push_back(true);
    for (const bool keying : keyings) {
        for (const Rung& rung : kRungs) {
            const bool ofdm = rung.waveform == Waveform::Ofdm;
            if (wide)
                cases.push_back({ofdm ? Geometry::Wide : Geometry::Robust, rung.code,
                                 engine::dataWindow(rung.code), keying});
            if (narrow && ofdm)
                for (const std::size_t members : kNarrowMembers)
                    cases.push_back({Geometry::Narrow, rung.code, members, keying});
        }
    }
    return cases;
}

Timed timeCase(const Case& c, std::uint64_t seed) {
    const tx::TxJob job = jobFor(c, seed);
    const std::size_t lead_in = c.vox ? kVoxLeadIn : 0;
    std::unique_ptr<audio::KeyDownAudio> cold;
    if (c.geometry == Geometry::Robust) {
        const double ms = timed(cold, [&] { return tx::renderJob(job, kPeak, lead_in); });
        return {.cold_ms = ms, .hot_ms = 0.0, .same_audio = true};
    }
    tx::OfdmRenderCache empty(kPeak);
    const double cold_ms = timed(cold, [&] { return tx::renderJob(job, lead_in, empty); });
    // Rendered ahead as StationCore's renderAhead does: the head, then every member.
    tx::OfdmRenderCache ahead(kPeak);
    const phy::OfdmTables tables = phy::ofdmTables(ofdmShapeOf(c).shape);
    ahead.prepareHead(tables, job.descriptor_air, job.order);
    for (const tx::TxFrame& frame : job.frames)
        ahead.prepare(tables, c.rung, frame.air);
    std::unique_ptr<audio::KeyDownAudio> hot;
    const double hot_ms = timed(hot, [&] { return tx::renderJob(job, lead_in, ahead); });
    const std::span<const float> a = cold->prefix();
    const std::span<const float> b = hot->prefix();
    return {.cold_ms = cold_ms,
            .hot_ms = hot_ms,
            .same_audio = std::equal(a.begin(), a.end(), b.begin(), b.end())};
}

}  // namespace ultra::renderbound
