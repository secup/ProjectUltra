#pragma once

// sent_data's test fixtures (test_sent_data.cpp, test_sent_chirp.cpp): a DATA member's payload, the
// audit's channel ceilings, and a whole burst as the engine reports it.

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::sweep::test {

inline constexpr RungCode kLow{4};

inline std::size_t payload(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(Band::Wide, rung)));
}

inline Ceilings limits() {
    const auto bounds = ceilings(phy::kWideOfdm, kLow, 20);
    if (!bounds) throw std::logic_error("test needs valid channel bounds");
    return *bounds;
}

// A robust rung's frame on the air.
inline std::size_t robustFrameSamples(RungCode code) {
    const auto* rung = rungOfCode(code);
    if (!rung) throw std::logic_error("test needs a catalogued rung");
    const auto shape = rx::robustDataShape(*rung);
    return phy::robustModem(Band::Wide, shape.modulation).frame_samples(shape.code.air_bits);
}

// A whole burst of `members` at `rung` from sample 0 behind the `chirp` (an OFDM anchor, a robust
// head), as the engine reports it: its key, its record, a member in every slot.
inline std::vector<engine::CallTrace> burstOf(RungCode rung, sync::ChirpLength chirp,
                                              std::uint16_t members) {
    const auto data = rx::ofdmDataShape(phy::kWideOfdm, rung);
    std::vector<engine::CallTrace> records;
    engine::CallTrace key{};
    key.kind = engine::TraceKind::KeyedSpan;
    key.key = engine::TraceKey::Data;
    key.begin = 0;
    key.scheduled = 0;
    key.at = engine::dataBurstSamples(Band::Wide, rung, members, true, chirp);
    records.push_back(key);
    engine::CallTrace burst{};
    burst.kind = engine::TraceKind::DataKeyDown;
    burst.rung = rung;
    burst.flag = data.has_value();
    burst.anchor = data ? engine::TraceAnchor::Kept : engine::TraceAnchor::None;
    burst.chirp = chirp;
    burst.chirp_at = data ? static_cast<SampleTime>(
                                tx::ofdmBurstLayout(data->shape, members, true, true, chirp).lead)
                          : 0;
    burst.at = key.at;
    burst.count = members;
    records.push_back(burst);
    for (std::uint16_t slot = 0; slot < members; ++slot) {
        engine::CallTrace member{};
        member.kind = engine::TraceKind::Member;
        member.at = key.at;
        member.slot = slot;
        member.length = 16;
        records.push_back(member);
    }
    return records;
}

}  // namespace ultra::sweep::test
