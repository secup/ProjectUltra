#pragma once

// Two or more CallControls on one shared clock. Each key-down's frame is decoded from its coded
// air bits as a receiver would - every control frame size tried with the pair key, accepted only
// on the CRC - and parsed by wire; the stations' own timing is checked against each other's.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <variant>
#include <vector>

#include "base/bits.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "session/call_control.hpp"
#include "session/control_check.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/signature.hpp"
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

// A key-down on the air: its first frame as the receiver decoded it, the Idents behind it on the
// same key-down (a Disconnect's), and its timing.
struct OnAir {
    Band band = Band::Wide;
    bool decoded = false;
    wire::ControlFrame frame{};
    std::vector<wire::ControlFrame> idents_behind{};
    Modulation modulation = tx::kControlModulation;
    sync::ChirpLength chirp = sync::ChirpLength::Full;  // its frames' chirp (tx::TxJob::chirp)
    SampleTime start = 0;
    SampleTime first_end = 0;  // the first frame's: what a receiver of it hears end
    SampleTime end = 0;        // the key-down's
    std::vector<std::uint8_t> air;
};

// Tries one control frame size, as a receiver with the frame's key would.
inline std::optional<wire::ControlFrame> decodeAs(const tx::TxFrame& f, const fec::CodeSpec& spec,
                                                  std::size_t content_bytes, std::uint32_t key) {
    if (spec.air_bits != f.air_bits) return std::nullopt;
    std::vector<fec::Llr> llrs(f.air_bits);
    for (std::size_t i = 0; i < f.air_bits; ++i)
        llrs[i] = bitOf(f.air, i) != 0 ? -8.0F : 8.0F;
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
    air.band = job.band;
    for (const std::size_t bytes : {wire::kLongContentBytes, wire::kShortContentBytes}) {
        if (const auto frame = decodeAs(f, tx::controlCode(f.modulation, bytes), bytes, key)) {
            air.decoded = true;
            air.frame = *frame;
        }
    }
    // The short call's frames 3 and 4, at either study code (a receiver is told which).
    for (const wire::ControlCode code : {wire::ControlCode::Bits224, wire::ControlCode::Bits336}) {
        const auto spec = tx::shortCallCode(code);
        if (!spec) continue;
        if (const auto frame = decodeAs(f, *spec, wire::kShortContentBytes, key)) {
            air.decoded = true;
            air.frame = *frame;
        }
    }
    air.modulation = f.modulation;
    air.chirp = job.chirp;
    air.start = start;
    air.first_end = start + tx::robustFrameSamples(job.band, f.modulation, f.air_bits, job.chirp);
    air.end = start;
    for (const tx::TxFrame& each : job.frames)
        air.end += tx::robustFrameSamples(job.band, each.modulation, each.air_bits, job.chirp);
    for (std::size_t i = 1; i < job.frames.size(); ++i) {
        const tx::TxFrame& behind = job.frames[i];
        const auto frame =
            decodeAs(behind, tx::controlCode(behind.modulation, wire::kLongContentBytes),
                     wire::kLongContentBytes, wire::publicKey());
        if (frame) air.idents_behind.push_back(*frame);
    }
    air.air = f.air;
    return air;
}

struct Station {
    CallControl control;
    wire::StationHash hash;
    SampleTime deaf_after = kDeafAfter;    // the actual one, which the announced one bounds
    SampleTime ready = 0;                  // the transmitter is free from here
    std::vector<std::uint32_t> callees{};  // every call's callee key this station has keyed under

    // Takes the next job and puts it on the air no earlier than `now`, then reports it. The air is
    // read as an observer would: under each key a frame of this station's could be sealed with
    // (wire::controlKey), the public key, its own callsign's and every call's callee's. A job
    // queued for one call and taken after the next began (a redial's Disconnect) keeps the earlier
    // call's key.
    std::optional<OnAir> transmit(SampleTime now, wire::StationHash to) {
        const std::uint32_t callee = control.keys().callee;
        if (std::ranges::find(callees, callee) == callees.end()) callees.push_back(callee);
        const std::optional<tx::TxJob> job = control.takeJob();
        if (!job) return std::nullopt;
        SampleTime start = job->not_before > now ? job->not_before : now;
        start = start > ready ? start : ready;
        OnAir air = airOf(*job, start, wire::publicKey());
        if (!air.decoded) air = airOf(*job, start, wire::callPairKey(hash, to, control.keys().own));
        for (auto it = callees.rbegin(); !air.decoded && it != callees.rend(); ++it)
            air = airOf(*job, start, wire::callPairKey(hash, to, *it));
        ready = air.end + deaf_after;
        control.sent(Sent{air.end, air.end + deaf_after});
        return air;
    }
};

inline Station stationOf(const char* callsign, std::uint64_t seed) {
    const CallSettings settings = settingsFor(callsign, seed);
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

inline Station shortStation(const char* callsign, std::uint64_t seed, RungCode rung = kNoRung) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = rung;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

inline Heard heardOf(const OnAir& air) {
    return Heard{air.frame, air.band, air.start, air.first_end - air.start};
}

inline constexpr double kNoReading = -std::numeric_limits<double>::infinity();

// A signature as rx reads it on a clean channel: its air bits decoded at its kind's code with the
// awaited station's hash pinned (session::SignatureCheck), without a chirp reading. None when it
// does not decode: another station's, the other kind, or nothing on the air.
inline std::optional<HeardSignature> signatureOf(const OnAir& air, wire::SignatureKind kind,
                                                 wire::StationHash awaited,
                                                 wire::ControlCode named) {
    const fec::CodeSpec spec = tx::signatureCode(kind);
    if (air.air.size() != fec::airBytes(spec)) return std::nullopt;
    std::vector<fec::Llr> llrs(spec.air_bits);
    for (std::size_t i = 0; i < llrs.size(); ++i)
        llrs[i] = bitOf(air.air, i) != 0 ? -8.0F : 8.0F;
    const bool calls = kind == wire::SignatureKind::Call;
    const SignatureCheck check(awaited, calls, calls ? wire::kNoStation : awaited);
    const auto accepts = [](std::span<const std::uint8_t> info, const void* context) {
        const auto& [c, s] =
            *static_cast<const std::pair<const SignatureCheck*, fec::CodeSpec>*>(context);
        return (*c)(info, s);
    };
    const std::pair<const SignatureCheck*, fec::CodeSpec> context{&check, spec};
    const auto pinned = wire::packSignature(
        {kind, awaited, 0, calls ? std::nullopt : std::optional(wire::ControlCode::Bits224)});
    const std::array<std::uint8_t, wire::kSignatureInfoBytes> values{pinned[0], pinned[1],
                                                                     pinned[2], 0};
    const std::array<std::uint8_t, wire::kSignatureInfoBytes> mask{0xFF, 0xFF, 0xFF, 0};
    std::array<std::uint8_t, wire::kSignatureInfoBytes> info{};
    fec::Codec codec(spec);
    const fec::DecodeOutcome outcome =
        codec.decode(llrs, {.accepts = accepts, .context = &context}, info, {values, mask});
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    const auto signature = wire::parseSignature(info, kind);
    if (!signature) return std::nullopt;
    return HeardSignature{*signature, air.band, air.start, air.end - air.start, named};
}

// The station hears a signature it awaits, as the engine hands rx's event to session.
inline bool hearSignature(CallControl& control, const OnAir& air, wire::SignatureKind kind,
                          wire::StationHash awaited, wire::ControlCode named) {
    const std::optional<HeardSignature> heard = signatureOf(air, kind, awaited, named);
    if (heard) control.heardSignature(*heard);
    return heard.has_value();
}

// A prior every row rate measured the short chirp at holds (rate::ShortChirpLoss): the bound a
// frame heard at a reading names its next chirp at (Heard::prior_bound_hz).
inline constexpr double kHeldPriorBoundHz = 1.0;

// The same signature, its chirp read at `snr_db` (rx's FrameEvidence::channel_snr_db) and a prior
// rate's rows hold at.
inline bool hearSignatureAt(CallControl& control, std::optional<HeardSignature> heard,
                            double snr_db) {
    if (!heard) return false;
    heard->channel_snr_db = snr_db;
    heard->prior_bound_hz = kHeldPriorBoundHz;
    control.heardSignature(*heard);
    return true;
}

inline constexpr wire::ControlCode kFrame3 = wire::ControlCode::Bits224;
inline constexpr wire::ControlCode kFrame4 = wire::ControlCode::Bits336;

struct ShortExchange {
    OnAir call, answer, request, accept;
};

// Both signatures are heard, each chirp read at `snr_db`. Stop before B hears frame 3 so a test
// can set its reading or offer.
inline ShortExchange sendShortRequest(Station& a, Station& b, double snr_db = kNoReading) {
    ShortExchange x;
    x.call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignatureAt(b.control,
                          signatureOf(x.call, wire::SignatureKind::Call, b.hash, kFrame3), snr_db));
    x.answer = b.transmit(x.call.end, wire::kNoStation).value_or(OnAir{});
    a.control.advance(x.answer.start);
    CHECK(hearSignatureAt(
        a.control, signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4), snr_db));
    x.request = a.transmit(x.answer.end, b.hash).value_or(OnAir{});
    CHECK(x.request.decoded && std::holds_alternative<wire::ShortConnect>(x.request.frame.body));
    return x;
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

// Advances a callee's decisions from `from` in the same steps until it gives up its exchange.
inline void giveUp(Station& station, SampleTime from) {
    for (SampleTime t = from; t < from + 400 * kReplySlack; t += kReplySlack / 4) {
        if (station.control.state() == CallState::Idle) return;
        station.control.advance(t);
    }
}

}  // namespace ultra::session::harness
