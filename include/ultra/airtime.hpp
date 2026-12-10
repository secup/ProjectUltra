#pragma once

// ultra::airtime - what the transmitter puts on the air, in 48 kHz samples (INV-AIRTIME-001).
//
// The one model of a frame's, a burst's, an anchor's and a tone ACK's length, computed from the
// geometry the encoder itself builds on: the OFDM presets (FFT + cyclic prefix, carriers, the pilot
// grid of the rung), the MC-DPSK rung geometry (carriers, samples per symbol, the constellation's
// bits per symbol time), the chirp configs, the control profile and the tone-ACK symbol count.
// CTest Airtime renders every shape through ModemEngine and requires the exact sample count.
//
// Use it for what is not yet sent (window sizing, the duty ceiling, a receiver's expectation, a
// timeout before the burst exists). A burst already queued is priced by its ACTUAL sample count:
// whether its descriptor carries the chirp depends on the encoder's history (warm after warm).

#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>

namespace ultra::airtime {

inline constexpr uint32_t kSampleRateHz = 48000;

enum class Waveform : uint8_t {
    McDpsk,        // wideband MC-DPSK: every data rung, the wideband handshake
    McDpskNarrow,  // the 500 Hz MC-DPSK handshake profile (mc_dpsk_presets::narrowband)
    OfdmWide,      // OFDM_CHIRP (presets::balanced)
    OfdmNarrow,    // OFDM_NARROW (presets::narrowbandOFDM)
};
bool isOfdm(Waveform w);

// One DATA frame. MC-DPSK geometry is the rung's (connection_policy::ladderRungForId: every rung
// runs 8 carriers at 1024 samples per symbol; only the constellation changes).
struct FrameShape {
    Waveform waveform = Waveform::OfdmWide;
    Modulation modulation = Modulation::QPSK;
    CodeRate rate = CodeRate::R1_2;
    int codewords = 1;
    int mc_dpsk_carriers = 8;
    int mc_dpsk_samples_per_symbol = 1024;
};

// An OFDM symbol with its cyclic prefix (0 for MC-DPSK).
uint64_t ofdmSymbolSamples(Waveform w);

// The anchor a transmission leads with. OFDM: the dual chirp with its gaps (each frame carries its
// own LTS pair). MC-DPSK: the whole preamble - the dual chirp, the training symbols and the
// reference symbol - which a burst sends once before all its frames.
uint64_t anchorSamples(Waveform w);

// One DATA frame inside a burst. OFDM: its LTS pair and data symbols (the cw x 648 air bits on the
// rung's pilot grid). MC-DPSK: its data symbols (the compact frame's air bits, mcdpsk_frame::airBitsFor).
uint64_t frameSamples(const FrameShape& f);

// A frame sent alone: its anchor and the frame.
uint64_t loneFrameSamples(const FrameShape& f);

// A v2 control frame of `codewords` LDPC codewords (1; a CONNECT 2), without the anchor.
//   OFDM: the control profile (ultra/control_profile.hpp, QPSK R1/4) - its LTS pair and data
//   symbols, whatever the data rung (a burst's descriptor is one).
//   MC-DPSK: its data symbols on `mc_dpsk_constellation`. The handshake (CONNECT / CONNECT_ACK)
//   rides the control profile's DBPSK; in a session, control frames ride the session's
//   constellation (a 16-FSK session's DISCONNECT is 16-FSK: as robust as its data).
uint64_t controlFrameSamples(Waveform w, int codewords = 1,
                             Modulation mc_dpsk_constellation = Modulation::DBPSK);

// A burst as encodeBurstLight emits it, before the modem's lead-in and tail.
//   frames == 1: a lone frame (OFDM: its full anchor; MC-DPSK: its preamble).
//   MC-DPSK: one anchor, then every frame's data symbols (the flags below do not apply).
//   OFDM, 2+ frames: [descriptor: (chirp) + control frame] [group chirp] frames x frame.
struct BurstShape {
    FrameShape frame;
    size_t frames = 1;
    bool chirp = true;              // the descriptor leads with the chirp (false: a warm burst after a warm one)
    bool descriptor = true;         // the burst carries its descriptor (false: a steady 500 Hz group)
    bool full_group_start = false;  // a full anchor at the data group start (a resend, a switch)
};
uint64_t burstSamples(const BurstShape& b);

// A tone ACK: 34 symbols (Costas header + payload) of symbol_ms each.
uint64_t toneAckSamples(uint32_t symbol_ms);
// The tone ACK at the staircase's slowest symbol (tone_burst_constants.hpp kStaircaseSymbolMs).
uint64_t longestToneAckSamples();

// The key-down around a waveform. lead_ms is the lead-in the modem used (the silent relay floor
// and its fill, extended to the peer's remaining release when there is one).
struct Keying {
    uint32_t lead_ms = 0;
    uint32_t tail_ms = 0;
    uint32_t vox_hang_ms = 0;  // a VOX radio holds the key this long after the audio ends
};
uint64_t guardSamples(uint32_t ms);
// What the modem emits: lead-in, waveform, tail.
uint64_t emittedSamples(const Keying& k, uint64_t waveform_samples);
// How long the transmitter is keyed: what it emits and the VOX hang.
uint64_t keyedSamples(const Keying& k, uint64_t waveform_samples);

}  // namespace ultra::airtime
