#pragma once
// Scripted receiver events for the DataReceiver's tests: a call's answerer and its bursts' events.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::receiver_events {

// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
inline constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};

inline session::DataSetup answererAt(RungCode rung) {
    return {.role = session::CallRole::Answerer,
            .peer = wire::StationHash{0x1234},
            .seq = 77,
            .generation = 1,
            .band = Band::Wide,
            .first_rung = rung,
            .deaf_after = 4800,
            .peer_deaf_after = 9600,
            .peer_free_at = 600000,
            .peer_frame_start = 100000,
            .keys = kKeys};
}

// A burst's descriptor at `rung`, decoded; `alone`: the burst ends with it (no member event).
inline rx::RxEvent descriptorAt(RungCode rung, SampleTime start, bool alone) {
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::DescriptorDecoded;
    event.evidence.start = start;
    event.evidence.clock_ratio = 1.0;
    event.last = alone;
    const auto frames = static_cast<std::uint8_t>(engine::dataWindow(Band::Wide, rung));
    const auto codewords =
        static_cast<std::uint8_t>(rx::ofdmDataCode(*rungOfCode(rung)).air_bits / 648);
    event.descriptor = wire::Descriptor{frames, codewords, rung, true, 0, 0};
    return event;
}

inline rx::RxEvent failedMember(RungCode rung, SampleTime start, std::size_t slot) {
    rx::RxEvent event{};
    const Rung& shape = *rungOfCode(rung);
    event.kind = rx::RxEventKind::FrameFailed;
    event.evidence.start = start;
    event.evidence.clock_ratio = 1.0;
    event.member = slot;
    event.last = slot + 1 == engine::dataWindow(Band::Wide, rung);
    event.modulation = shape.modulation;
    event.code = rx::ofdmDataCode(shape);
    return event;
}

// A burst of `rung`'s robust shape under the flipped chirp order (DownUp), every member failed.
inline std::vector<rx::RxEvent> flippedRobustFailed(SampleTime start) {
    constexpr RungCode kRobust{3};
    const Rung& shape = *rungOfCode(kRobust);
    const std::size_t members = engine::dataWindow(Band::Wide, kRobust);
    std::vector<rx::RxEvent> events;
    for (std::size_t k = 0; k < members; ++k) {
        rx::RxEvent member{};
        member.kind = rx::RxEventKind::FrameFailed;
        member.evidence.start = start;
        member.evidence.clock_ratio = 1.0;
        member.evidence.chirp_order = sync::ChirpOrder::DownUp;
        member.member = k;
        member.last = k + 1 == members;
        member.modulation = shape.modulation;
        member.code = rx::robustDataShape(shape).code;
        events.push_back(member);
    }
    return events;
}

}  // namespace ultra::receiver_events
