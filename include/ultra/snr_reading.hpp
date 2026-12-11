#pragma once

// One SNR reading of one received frame, with what it measured (INV-SNR-READING-001).
//
// A peak-limited transmitter sends each waveform at its own average level under its peak (Q1a,
// ultra/tx_level.hpp), and a reading is the received waveform's average power over the noise. So the
// same channel reads differently on a DBPSK CONNECT, a DBPSK DATA frame and each OFDM rung. A reading
// therefore carries the waveform it was taken on (`level`, and the rung for OFDM), and ONE function
// maps any reading onto the channel scale (the dial: the gate's --snr-db, a full-peak signal 0.7 dB
// under the peak): channelSnrDb(). Comparing, pooling or averaging readings of different waveforms
// without it mixes scales several dB apart.
//
// The reading travels with its frame: the decoder fills it where it routed the frame's SNR, and the
// engine hands it to the protocol with the frame. It is never re-read from a shared stats snapshot,
// whose live overlay could put the primary decoder's last OFDM reading on a frame the other
// dual-listen decoder delivered (BUG-SNR-READING-OVERLAY).

#include "ultra/peak_control.hpp"
#include "ultra/snr_scale.hpp"
#include "ultra/tx_level.hpp"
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
    // The frame's physical SNR, (P_rx - N) / N over its training or data span: its own scale, never
    // converted by channelSnrDb. NaN when the waveform measured none.
    float physical_db = std::numeric_limits<float>::quiet_NaN();
    // The frame's channel SNR on the one scale (ultra/snr_scale.hpp, INV-SNR-SCALE-001): comparable
    // across waveforms as it stands, no per-level offset.
    snr_scale::ChannelSnr channel;

    bool valid() const { return std::isfinite(db) && source != SNRSource::NONE; }
};

namespace tx_level {

// How far a reading on `level` sits under the channel (dial) it was taken on. NaN when not known.
inline float readingBelowChannelDb(ReadingLevel level, Modulation mod, CodeRate rate) {
    switch (level) {
        case ReadingLevel::McDpskControl:
            return kMcDpskReadingBelowChannelDb;
        case ReadingLevel::McDpskData:
            return kMcDpskReadingBelowChannelDb - peak_control::mcDpskDbpskDataOverControlReadingDb();
        case ReadingLevel::Ofdm:
            return kMcDpskReadingBelowChannelDb + ofdmBelowHandshakeDb(mod, rate);
        case ReadingLevel::Unknown:
        default:
            return std::numeric_limits<float>::quiet_NaN();
    }
}

}  // namespace tx_level

// The channel (dial) SNR a reading implies; NaN when its level is unknown.
inline float channelSnrDb(const SnrReading& r) {
    return r.db + tx_level::readingBelowChannelDb(r.level, r.mod, r.rate);
}

}  // namespace ultra
