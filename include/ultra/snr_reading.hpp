#pragma once

// One SNR reading of one received frame, with what it measured.
//
// A peak-limited transmitter sends each waveform at its own average level under its peak
// (ultra/tx_level.hpp), and a reading is the received waveform's average power over the noise (its
// DECODING SNR). So the same channel reads differently on a DBPSK CONNECT, a DBPSK DATA frame and
// each OFDM rung. A reading therefore carries the waveform it was taken on (`level`, and the rung for
// OFDM), and with it the frame's CHANNEL SNR (`channel`, ultra/snr_scale.hpp, INV-SNR-SCALE-001):
// the one scale every pick and display compares across waveforms. (Until 2026-12-11 a per-level
// offset table, channelSnrDb(SnrReading), converted readings to the channel scale:
// INV-SNR-READING-001, superseded by INV-SNR-SCALE-001.)
//
// The reading travels with its frame: the decoder fills it where it routed the frame's SNR, and the
// engine hands it to the protocol with the frame. It is never re-read from a shared stats snapshot,
// whose live overlay could put the primary decoder's last OFDM reading on a frame the other
// dual-listen decoder delivered (BUG-SNR-READING-OVERLAY).

#include "ultra/snr_scale.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace ultra {

enum class ReadingLevel : uint8_t {
    Unknown = 0,    // no waveform known: the idle meter (chirp-referenced, not verified against the
                    // dial), a configured seed, a replayed trace
    McDpskControl,  // a v2 MC-DPSK frame at the control clip (the handshake); 16-FSK readings are
                    // mapped onto this scale where they are measured (kMfskOverDbpskReadingDb)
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
    // The frame's channel SNR on the one scale (ultra/snr_scale.hpp, INV-SNR-SCALE-001): comparable
    // across waveforms as it stands, no per-level offset.
    snr_scale::ChannelSnr channel;
    // The fading index of the decoder that decoded the frame, as that decoder held it when it handed
    // the frame over (class scale, protocol::kFading*Max); NaN when that decoder has measured none.
    // Never another decoder's: the idle receiver's CONNECT reached the protocol with the reset session
    // decoder's "unmeasured" (BUG-IDLE-RECEIVER-CONNECT-NO-FADING, INV-SNR-READING-001).
    float fading_index = std::numeric_limits<float>::quiet_NaN();

    bool valid() const { return std::isfinite(db) && source != SNRSource::NONE; }
};

}  // namespace ultra
