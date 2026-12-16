#pragma once

// Two or more CallControls on one shared clock. Each key-down's frame is decoded from its coded
// air bits as a receiver would - every control frame size tried with the pair key, accepted only
// on the CRC - and parsed by wire; the stations' own timing is checked against each other's.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::session::harness {

inline constexpr SampleTime kDeafAfter = 4800;    // 100 ms, a whole 10 ms
inline constexpr SampleTime kReplySlack = 24000;  // 0.5 s

inline wire::Callsign callsignOf(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

inline CallSettings settingsFor(const char* callsign, std::uint64_t seed) {
    CallSettings settings{};
    settings.me = callsignOf(callsign);
    settings.seed = seed;
    settings.deaf_after = kDeafAfter;
    settings.reply_slack = kReplySlack;
    return settings;
}

// A key-down on the air: its frame as the receiver decoded it, and its timing.
struct OnAir {
    bool decoded = false;
    wire::ControlFrame frame{};
    Modulation modulation = tx::kControlModulation;
    SampleTime start = 0;
    SampleTime end = 0;
    std::vector<std::uint8_t> air;
};

// Tries one control frame size, as a receiver with the pair key would.
inline std::optional<wire::ControlFrame> decodeAs(const tx::TxFrame& f, std::size_t content_bytes,
                                                  std::uint32_t key) {
    const fec::CodeSpec spec = tx::controlCode(f.modulation, content_bytes);
    if (spec.air_bits != f.air_bits) return std::nullopt;
    std::vector<fec::Llr> llrs(f.air_bits);
    for (std::size_t i = 0; i < f.air_bits; ++i)
        llrs[i] = ((f.air[i / 8] >> (7 - i % 8)) & 1U) != 0 ? -8.0F : 8.0F;
    std::vector<std::uint8_t> block(spec.info_bits / 8);
    const fec::DecodeOutcome outcome =
        fec::Codec(spec).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    std::vector<std::uint8_t> content(content_bytes);
    wire::openInfoBlock(block, content);
    return wire::parseControl(content);
}

inline OnAir airOf(const tx::TxJob& job, SampleTime start, std::uint32_t key) {
    const tx::TxFrame& f = job.frames.front();
    OnAir air;
    for (const std::size_t bytes : {wire::kLongContentBytes, wire::kShortContentBytes}) {
        if (const std::optional<wire::ControlFrame> frame = decodeAs(f, bytes, key)) {
            air.decoded = true;
            air.frame = *frame;
        }
    }
    air.modulation = f.modulation;
    air.start = start;
    air.end = start + tx::robustFrameSamples(f.modulation, f.air_bits);
    air.air = f.air;
    return air;
}

struct Station {
    CallControl control;
    wire::StationHash hash;
    SampleTime deaf_after = kDeafAfter;  // the actual one, which the announced one bounds
    SampleTime ready = 0;                // the transmitter is free from here

    // Takes the next job and puts it on the air no earlier than `now`, then reports it.
    std::optional<OnAir> transmit(SampleTime now, wire::StationHash to) {
        const std::optional<tx::TxJob> job = control.takeJob();
        if (!job) return std::nullopt;
        SampleTime start = job->not_before > now ? job->not_before : now;
        start = start > ready ? start : ready;
        OnAir air = airOf(*job, start, wire::pairKey(hash, to));
        ready = air.end + deaf_after;
        control.sent(Sent{air.end, air.end + deaf_after});
        return air;
    }
};

inline Station stationOf(const char* callsign, std::uint64_t seed) {
    const CallSettings settings = settingsFor(callsign, seed);
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

inline Heard heardOf(const OnAir& air) {
    return Heard{air.frame, air.start, air.end - air.start};
}

inline std::vector<CallEventKind> eventsOf(CallControl& control) {
    std::vector<CallEventKind> kinds;
    while (const std::optional<CallEvent> event = control.takeEvent())
        kinds.push_back(event->kind);
    return kinds;
}

// Advances a caller's decisions from `from` in quarter-slack steps, keying whatever it queues: its
// next frame on the air, or nothing if it stopped calling first.
inline std::optional<OnAir> nextFrame(Station& station, SampleTime from, wire::StationHash to) {
    for (SampleTime t = from; t < from + 400 * kReplySlack; t += kReplySlack / 4) {
        station.control.advance(t);
        if (std::optional<OnAir> air = station.transmit(t, to)) return air;
        if (station.control.state() != CallState::Calling) return std::nullopt;
    }
    return std::nullopt;
}

}  // namespace ultra::session::harness
