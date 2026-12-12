#pragma once
// A frame's physical SNR: (P_rx - N) / N, the power of one of its spans over the burst-time noise
// reference (MultiCarrierDPSKDemodulator; docs/SNR_CALIBRATION_HANDOFF_2026_07_08.md §2).
//
// A frame has up to two spans at different average levels: a DPSK frame's training is a fixed
// carrier pattern 2.0 dB under a DQPSK data span (measured on the TX audio), a 16-FSK payload sits
// at the full peak. Which span speaks for a frame is the decoder's rule
// (StreamingDecoder::populateDecodeMetrics, INV-SNR-READING-001): the payload, the span the data
// and its reading experience, except a DPSK v2 control frame (the handshake), whose physical bound
// the connect pick was measured on with the training span.

#include <cstdint>
#include <limits>

namespace ultra {

enum class PhysicalSpan : uint8_t {
    Training,  // the frame's training symbols (a burst continuation has none)
    Payload,   // the frame's data span (a 16-FSK span on the control scale, like its reading)
};

struct PhysicalSnr {
    float db = 0.0f;       // the published value (a 16-FSK payload on the DPSK control scale)
    float span_db = 0.0f;  // the span's own power ratio, (P_rx - N) / N: what the one-scale channel
                           // SNR is derived from (phy/core/snr_scale.hpp)
    // span_db's standard deviation over noise (dB): the span's and the reference's sampling errors
    // through in_band::powerRatioSdDb (NaN: no reference error known)
    float span_sd_db = std::numeric_limits<float>::quiet_NaN();
    bool measured = false;  // P_rx > N: db holds the value
    bool present = false;   // P_rx > 2 N: the 3 dB signal-presence test (for a span no CRC vouches for)
};

}  // namespace ultra
