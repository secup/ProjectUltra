#pragma once

// What the receiver says about every frame it demodulates: the receiver's only output
// (docs/design/rx.md).

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm_evidence.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"

namespace ultra::rx {

// One frame's measurements, whether it decoded or not.
// How rx found a frame's burst: its dual chirp, or (S7) the descriptor's LTS pair inside the reply
// window, with no chirp (rx.md, OFDM bursts without the anchor).
enum class Acquired : std::uint8_t { Chirp, Structure };

struct FrameEvidence {
    // The frame's chirp: its first sweep's first sample in the stream. A structure-acquired
    // burst's: its descriptor's first sample, the burst's first, shared by all its frames.
    SampleTime start;
    Band band = Band::Wide;  // its receiver's: the band whose chirp or burst it is
    // One past the frame's last symbol in the stream: a member's own place; a frame that failed,
    // as the shape its event reports. The frame's, not the burst's end on the air (no tail, and a
    // failed frame's shape is the best reading's): link computes that from `start`.
    SampleTime end;
    double cfo_hz;  // the chirp's reading plus what the demodulator removed beyond it
    // The chirp's PEP over the noise in 3 kHz: the one SNR scale. NaN without a chirp.
    double channel_snr_db;
    double carrier_snr_db;  // the frame's signal over its noise, per used FFT bin; -inf: none
    double chirp_strength;  // the detection's S * TB (its weaker sweep); NaN without a chirp
    // The chirp's sweep order: DownUp is link's mark. Without a chirp, the expectation's.
    sync::ChirpOrder chirp_order;
    // The frame's soft bits as read, before decoding: their mean information per coded bit
    // (phy::bitInformation), rate's decision statistic.
    double bit_information;
    // The session's clock ratio (receiver samples per sender sample) when rx found the frame's
    // chirp: the one every place of its burst was laid with, so link converts the burst's nominal
    // length with it rather than a later estimate.
    double clock_ratio;
    // Only OFDM DATA members. The same attempt as the CFO and bit information.
    phy::OfdmDataEvidence data_evidence{};
    // Only OFDM DATA members: the soft re-read ran (every ordinary attempt refused, the decoder
    // reached with energy), and its block was accepted (implies attempted). The evidence above
    // stays the ordinary attempt's (rx.md, Soft re-read).
    bool reread_attempted = false;
    bool reread_accepted = false;
    Acquired acquired = Acquired::Chirp;
    // The chirp that headed it (Acquired::Chirp): a request for a short chirp may be answered by
    // a full one (every retry sends Full), and the sender's frame ends where its own chirp says.
    sync::ChirpLength chirp_length = sync::ChirpLength::Full;
    // How far the CFO the frame was read at may lie from the sender's, for a decoded frame: what
    // its own symbols measured (phy::FrameQuality::residual_bound_hz, an OFDM frame's LTS by
    // sync::certifiedBy), within the span its read searched, carried to
    // the CFO it ended at (its chirp's phantom bound, a
    // short chirp's prior bound, an OFDM burst's prior bound). A frame read at a prior measures
    // the sender anew, so a run of short chirps does not widen it. A failed frame's says nothing. A
    // station naming a short chirp reads the next one at cfo_hz within this, grown by the dial's
    // drift since (sync::kDialDriftHzPerS). NaN when unknown: a joined decode's (copies > 1), whose
    // sum confirms the payload but no copy's CFO.
    double cfo_span_hz = std::numeric_limits<double>::quiet_NaN();
};

// A chirp's own frame read as one of the receiver's shapes and refused: the measurements a
// session weighs which frame it was (a Connect retry or a burst's first frame) by. Carrier SNRs of
// two modulations are on their own scales (rate::carrierShiftDb carries one onto another).
struct ShapeReading {
    Modulation modulation;
    fec::CodeSpec code;
    double carrier_snr_db;   // as FrameEvidence's: -inf, none
    double bit_information;  // as FrameEvidence's
};

enum class RxEventKind : std::uint8_t {
    FrameDecoded,       // the InfoCheck accepted the frame's information block
    FrameFailed,        // the frame or member failed
    DescriptorDecoded,  // the pair-key and layout checks both passed
    DescriptorLost,     // the anchor alone locates the window
};

// A new caller's burst, named once per receiver (rx.md, A burst from a new caller).
struct FirstBurstId {
    std::uint32_t value = 0;
    friend constexpr bool operator==(FirstBurstId, FirstBurstId) = default;
};
inline constexpr FirstBurstId kNoFirstBurst{};

struct RxEvent {
    RxEventKind kind;
    Modulation modulation;  // decoded: the frame's; failed: the shape it read with most carrier
    fec::CodeSpec code;
    std::vector<std::uint8_t> info;  // decoded: the information block; failed: empty
    FrameEvidence evidence;          // the newest reception's
    fec::DecodeOutcome outcome;
    std::size_t copies = 1;  // decoded: the receptions joined to decode it (1: this one alone)
    std::size_t member = 0;  // zero-based DATA slot, also zero for a descriptor or lone frame
    // A chirp's own frame that failed: each shape it was read as before its verdict, in the order
    // the receiver tried them: shortest on the air first, but one put behind a control frame after
    // it (every shape, unless a later member decoded first and proved the burst). Empty for a
    // decoded frame and for a member, read as its burst's shape alone.
    std::vector<ShapeReading> tried{};
    // The chirp's last event: a lone frame's, or its burst's last place (decoded or not). link
    // answers a burst on it.
    bool last = false;
    // Only a decoded descriptor can settle a rung or announce an epoch. Both descriptor
    // verdicts give the exclusive end on the receiver clock, excluding the filter tail.
    std::optional<wire::Descriptor> descriptor{};
    std::optional<SampleTime> burst_end{};
    // A new caller's decoded descriptor: names what the burst leaves for its resend, for the call
    // it makes (RobustReceiver::newSession).
    FirstBurstId first_burst = kNoFirstBurst;
    // An OFDM burst's last event: its path's CFO tracker as the burst left it (after it taught
    // it), so a thread that does not own the receiver can judge the next window
    // (chirplessEligible). None on other events and when the expectation has no path pool.
    std::optional<sync::CfoTracker> path_cfo{};
    // A robust frame's: how long after the push's input its candidate's reads end at the station's
    // declared costs (ReadLedger::delay), in samples of real time. 0, not stated: no costs
    // declared, no read still running, or an OFDM event.
    SampleTime read_delay = 0;
    // Only an OFDM DATA member's, decoded or failed: the equalised cells the soft bits of its
    // evidence's attempt came from (phy::OfdmSoftCells), in air order. Empty when it was not read.
    std::vector<phy::CellStatistic> cells{};
};

}  // namespace ultra::rx
