#pragma once

// One SNR reading of one received frame, with what it measured.
//
// A peak-limited transmitter sends each waveform at its own average level under its peak
// (ultra/tx_level.hpp), and a reading is the received waveform's average power over the noise (its
// DECODING SNR). So the same channel reads differently on a DBPSK CONNECT, a DBPSK DATA frame and
// each OFDM rung. A reading therefore carries the waveform it was taken on (`level`, and the rung for
// OFDM), and with it the frame's CHANNEL SNR (`channel`, phy/core/snr_scale.hpp, INV-SNR-SCALE-001):
// the one scale every pick and display compares across waveforms. (Until 2026-12-11 a per-level
// offset table, channelSnrDb(SnrReading), converted readings to the channel scale:
// INV-SNR-READING-001, superseded by INV-SNR-SCALE-001.)
//
// The reading travels with its frame: the decoder fills it where it routed the frame's SNR, and the
// engine hands it to the protocol with the frame. It is never re-read from a shared stats snapshot,
// whose live overlay could put the primary decoder's last OFDM reading on a frame the other
// dual-listen decoder delivered (BUG-SNR-READING-OVERLAY).

#include "phy/core/snr_scale.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace ultra {

// One received frame's OWN fading measurement (INV-FADING-EVIDENCE-001): what this frame's
// demodulation read, never pooled across frames, never a decoder's latched value. A channel-class
// decision pools these over the session; SnrReading::fading_index stays the decoder's latched index
// for the consumers that read it today. All indices are on the amplitude-equivalent scale (power
// coefficient of variation / 2) the class boundaries use (protocol::kFading*Max).
struct FadingEvidence {
    bool measured = false;  // the frame measured its channel (false: every field below is unset)
    // The waveform's own index for this frame (MC-DPSK/16-FSK: frequency + temporal; OFDM: the
    // LTS reading as the session index pools it).
    float index = std::numeric_limits<float>::quiet_NaN();
    // Across-carrier (per-tone) selectivity of this frame alone: a static IF filter or a still
    // multipath reads here as much as fading does - never a class verdict on its own.
    float frequency = std::numeric_limits<float>::quiet_NaN();
    // The channel's variation IN TIME, which a static response cannot produce. MC-DPSK/16-FSK: the
    // noise-corrected temporal CV of each carrier's (tone's) power over the frame; OFDM: the LTS
    // reading against the session's static carrier profile (fading_index.hpp), NaN until the session
    // has a profile decorrelated from this frame.
    float temporal = std::numeric_limits<float>::quiet_NaN();
    // temporal's departure from its no-fading null, in standard errors of that null at this frame's
    // noise (OFDM: c / sqrt(Var c) of the profiled reading). NaN: the waveform has no null law for it.
    float temporal_z = std::numeric_limits<float>::quiet_NaN();
    // What temporal_z would read, in expectation and spread, on the smallest fading the class
    // decision must not miss (the design channel: ITU Good, two equal Rayleigh paths 0.5 ms apart at
    // 0.1 Hz Doppler), from THIS frame's geometry, length and noise. The source derives it, because
    // the channel-to-statistic map is the waveform's own (MC-DPSK: Doppler over the frame span; OFDM:
    // delay over the band). A pooled z far enough below the pooled design mean rules fading out.
    // NaN: not derived.
    float temporal_z_design = std::numeric_limits<float>::quiet_NaN();
    float temporal_z_design_sd = std::numeric_limits<float>::quiet_NaN();
    // ... and its skewness: a Rayleigh pair that holds nearly steady for a frame gives the design
    // reading a heavy LOWER tail (MC-DPSK bootstrap -0.84..-1.35; OFDM's noise-free two-path law
    // -0.64), which a bound 3 sd under the mean ignores. NaN: 0 - only beside a derived mean and sd.
    float temporal_z_design_skew = std::numeric_limits<float>::quiet_NaN();
    int symbols = 0;   // symbols per carrier (tone) the temporal term was taken over; 0 unknown
    int carriers = 0;  // carriers (tones) that entered it; 0 unknown
    // The decision cells behind the frame's own EVM SNR (OFDM: evm_carrier_count). The class test's
    // effect-size floor: a temporal variation below the frame's EVM noise, 4.343 / sqrt(N) dB, moves no
    // rate decision; CV^2 = 1 / N (fading_cfar.hpp). 0: no floor.
    int decision_cells = 0;
    // The Doppler-coherence verdict (Good vs Moderate) of the decoder that decoded the frame, as it
    // stood at this frame (OFDM; invalid elsewhere).
    bool coherence_valid = false;
    float coherence_score = std::numeric_limits<float>::quiet_NaN();
    float doppler_hz = std::numeric_limits<float>::quiet_NaN();
};

enum class ReadingLevel : uint8_t {
    Unknown = 0,    // no waveform known: the idle meter (chirp-referenced, not verified against the
                    // dial), a configured seed, a replayed trace
    McDpskControl,  // a v2 MC-DPSK frame at the control clip (the handshake); 16-FSK readings are
                    // mapped onto this scale where they are measured (snr_scale::kMfskOverDbpskReadingDb)
    McDpskData,     // a compact DBPSK / DQPSK DATA frame at the data clip (both h = 0)
    Ofdm,           // an OFDM frame at its rung (mod, rate)
};

inline const char* readingLevelToString(ReadingLevel level) {
    switch (level) {
        case ReadingLevel::McDpskControl: return "mcdpsk_control";
        case ReadingLevel::McDpskData:    return "mcdpsk_data";
        case ReadingLevel::Ofdm:          return "ofdm";
        case ReadingLevel::Unknown:
        default:                          return "unknown";
    }
}

// An MC-DPSK frame's level: a compact DATA frame on DBPSK / DQPSK rides the data clip; 16-FSK
// (constant envelope) readings and every control frame are on the control scale.
inline ReadingLevel mcDpskReadingLevel(Modulation mod, bool data_frame) {
    const bool mfsk = mod == Modulation::MFSK16 || mod == Modulation::MFSK16_FAST;
    return (data_frame && !mfsk) ? ReadingLevel::McDpskData : ReadingLevel::McDpskControl;
}

struct SnrReading {
    float db = std::numeric_limits<float>::quiet_NaN();
    SNRSource source = SNRSource::NONE;
    bool data_aided = false;      // MC-DPSK: the whole-frame data-aided estimate, not the training
    ReadingLevel level = ReadingLevel::Unknown;
    Modulation mod = Modulation::AUTO;  // Ofdm: the frame's rung
    CodeRate rate = CodeRate::AUTO;
    // The frame's physical SNR, (P_rx - N) / N over its training or data span: its own scale (logged
    // with the reading). NaN when the waveform measured none.
    float physical_db = std::numeric_limits<float>::quiet_NaN();
    // The frame's channel SNR on the one scale (phy/core/snr_scale.hpp, INV-SNR-SCALE-001): comparable
    // across waveforms as it stands, no per-level offset.
    snr_scale::ChannelSnr channel;
    // The fading index of the decoder that decoded the frame, as that decoder held it when it handed
    // the frame over (class scale, protocol::kFading*Max); NaN when that decoder has measured none.
    // Never another decoder's: the idle receiver's CONNECT reached the protocol with the reset session
    // decoder's "unmeasured" (BUG-IDLE-RECEIVER-CONNECT-NO-FADING, INV-SNR-READING-001).
    float fading_index = std::numeric_limits<float>::quiet_NaN();
    // This frame's own fading measurement (FadingEvidence, INV-FADING-EVIDENCE-001).
    FadingEvidence frame_fading;

    bool valid() const { return std::isfinite(db) && source != SNRSource::NONE; }
};

}  // namespace ultra
