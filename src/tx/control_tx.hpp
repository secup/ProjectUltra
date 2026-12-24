#pragma once

// Control frames as the air carries them: the one place that says which code carries a control
// frame and how long a robust frame lasts, so session and rx never recompute either.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "sync/chirp.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::tx {

// The CONNECT exchange and DISCONNECT share a waveform and a receiver shape per length.
inline constexpr Modulation kControlModulation = Modulation::Spread;

// Air bits of a short control frame's block (160 bits) and of a long one's (320), before the
// modulation rounds them up to whole symbols and whole bytes.
inline constexpr std::size_t kShortControlAirBits = 648;
inline constexpr std::size_t kLongControlAirBits = 1296;

// The code of a control frame of `content_bytes` (wire::kShortContentBytes or kLongContentBytes)
// on a robust modulation (DQPSK or spread): the block in kShort/kLongControlAirBits,
// rounded up to the fewest whole symbols (spread: blocks) that are also whole bytes, as fec takes
// them (DQPSK's short frame: 656; spread's 672 and 1344).
fec::CodeSpec controlCode(Modulation modulation, std::size_t content_bytes);

// The short call's codes on spread, one per assigned label. Each spread block carries 14 bits:
// 16 or 24 whole blocks (both also whole bytes) for the same 16 content bytes and CRC.
struct ShortCallCode {
    wire::ControlCode choice;
    fec::CodeSpec spec;
};
inline constexpr std::size_t kShortCallInfoBits = wire::kShortBlockBytes * 8;
inline constexpr std::array<ShortCallCode, 2> kShortCallCodes{
    {{wire::ControlCode::Bits224, fec::CodeSpec{kShortCallInfoBits, 224}},
     {wire::ControlCode::Bits336, fec::CodeSpec{kShortCallInfoBits, 336}}}};

// A label's code from the table; an unassigned label has none.
std::optional<fec::CodeSpec> shortCallCode(wire::ControlCode choice);

// For an actual frame. Only ShortConnect and ShortConnectAck take a choice, and both
// require it. The exchange chooses this frame's code before the frame is read. A burst's head
// (wire::headsBurst) has none: it goes on OFDM alone.
std::optional<fec::CodeSpec> controlCode(Modulation modulation, const wire::FrameBody& body,
                                         std::optional<wire::ControlCode> selection);

// Packed, sealed with wire::controlKey(frame, callee_key) - `callee_key` the callsignKey of the
// station the call is to (wire/station.hpp); an Ident's is the public key - and encoded. No frame
// for an invalid choice or one no receiver would take (wire::validCallFrame).
std::optional<TxFrame> controlTxFrame(const wire::ControlFrame& frame, Modulation modulation,
                                      std::optional<wire::ControlCode> selection,
                                      std::uint32_t callee_key);

// An OFDM burst's descriptor ready for TxJob::descriptor_air: `frame` (a Descriptor body, seq 0)
// packed, sealed with pairKey(from, to) and encoded with kDescriptorCode, the same on
// both geometries.
std::vector<std::uint8_t> ofdmDescriptorAir(const wire::ControlFrame& frame);
// The same of a call's first burst's header (`frame` a CallBurst), sealed as the call request it
// is: with wire::controlKey(frame, callee_key).
std::vector<std::uint8_t> callBurstAir(const wire::ControlFrame& frame, std::uint32_t callee_key);

// Samples a robust frame of `air_bits` on `band` puts on the air: its dual chirp at `length`, its
// symbols, peak control's tail. Equal to robustFrame(...).size().
SampleTime robustFrameSamples(Band band, Modulation modulation, std::size_t air_bits,
                              sync::ChirpLength length = sync::ChirpLength::Full);

// Samples a robust burst of `members` frames of `air_bits` each puts on the air: one dual chirp,
// every member's symbols (each with its own reference), one tail. Equal to robustBurst(...).size();
// link sizes its window with it.
SampleTime robustBurstSamples(Band band, Modulation modulation, std::size_t air_bits,
                              std::size_t members,
                              sync::ChirpLength length = sync::ChirpLength::Full);

}  // namespace ultra::tx
