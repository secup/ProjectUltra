#pragma once

// What the receiver says about every frame it demodulates: the receiver's only output
// (docs/design/rx.md).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

// One frame's measurements, whether it decoded or not.
struct FrameEvidence {
    SampleTime start;  // the frame's chirp: its first sweep's first sample in the stream
    // One past the frame's last symbol in the stream: a member's own place; a frame that failed,
    // as the shape its event reports. The frame's, not the burst's end on the air (no tail, and a
    // failed frame's shape is the best reading's): link computes that from `start`.
    SampleTime end;
    double cfo_hz;          // the chirp's reading plus what the demodulator removed beyond it
    double channel_snr_db;  // the chirp's PEP over the noise in 3 kHz: the one SNR scale
    double carrier_snr_db;  // the frame's signal over its noise, per used FFT bin; -inf: none
    double chirp_strength;  // the detection's S * TB (its weaker sweep)
    sync::ChirpOrder chirp_order;  // the chirp's sweep order: DownUp is link's mark
    // The frame's soft bits as read, before decoding: their mean information per coded bit
    // (phy::bitInformation), rate's decision statistic.
    double bit_information;
    // The session's clock ratio (receiver samples per sender sample) when rx found the frame's
    // chirp: the one every place of its burst was laid with, so link converts the burst's nominal
    // length with it rather than a later estimate (#141).
    double clock_ratio;
};

// A chirp's own frame read as one of the receiver's shapes and refused: the measurements a
// session weighs which frame it was (a Connect retry or a burst's first frame) by. Carrier SNRs of
// two modulations are on their own scales (rate::carrierOverChannelDb converts them).
struct ShapeReading {
    Modulation modulation;
    fec::CodeSpec code;
    double carrier_snr_db;   // as FrameEvidence's: -inf, none
    double bit_information;  // as FrameEvidence's
};

enum class RxEventKind : std::uint8_t {
    FrameDecoded,  // the InfoCheck accepted the frame's information block
    FrameFailed,   // a chirp was found and no expected frame decoded after it
};

struct RxEvent {
    RxEventKind kind;
    Modulation modulation;  // decoded: the frame's; failed: the shape it read with most carrier
    fec::CodeSpec code;
    std::vector<std::uint8_t> info;  // decoded: the information block; failed: empty
    FrameEvidence evidence;          // the newest reception's
    fec::DecodeOutcome outcome;
    std::size_t copies = 1;  // decoded: the receptions joined to decode it (1: this one alone)
    std::size_t member = 0;  // its place in its burst: 0 is the chirp's own frame
    // A chirp's own frame that failed: each shape it was read as before its verdict, in the order
    // the receiver tries them, shortest on the air first (every shape, unless a later member
    // decoded first and proved the burst). Empty for a decoded frame and for a member, read as its
    // burst's shape alone.
    std::vector<ShapeReading> tried{};
    // The chirp's last event: a lone frame's, or its burst's last place (decoded or not). link
    // answers a burst on it.
    bool last = false;
};

}  // namespace ultra::rx
