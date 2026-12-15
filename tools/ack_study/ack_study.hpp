#pragma once

// ACK study (scratch, never merged): candidate ACK waveforms for the v2 HF modem, each carrying
// the tone ACK's 56-bit block (wire::sealAck: 32 content bits and a CRC-24 under the call's ACK
// key), measured through sim::Air (two stations, their sound cards, keying, the peak-limited
// transmitter, the path and the receiver's noise) with the receiver's honest uncertainty:
// - acceptance is wire::ackAccepts under the call's key, the truth compared only after the
//   decision (a block that passes the check and is not the sent one counts as a wrong acceptance);
// - the ACK's start is unknown over link's whole reply window, 2 kReplyGuard + kMaxAnswerLateness
//   = 72,960 samples (1.52 s), the ACK placed uniformly in it, the receiver searching all of it;
// - the CFO the receiver uses is a session reading: sync::ChirpDetector on a chirp the same radios
//   sent through an independent realisation of the same channel (an earlier frame), never truth;
// - the sending card's clock runs +-100 ppm against the receiver's (sign drawn per ACK), the
//   sender's dial 7.3 Hz up.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "base/sample_time.hpp"

namespace ackstudy {

using ultra::SampleTime;
using Complex = std::complex<float>;
inline constexpr double kFs = 48000.0;
inline constexpr double kPeak = 0.5;         // the transmitter's PEP amplitude
inline constexpr double kNoiseSigma = 0.01;  // the receiver's noise; the path gain sets the SNR
inline constexpr std::size_t kInfoBits = 56;  // wire::kAckBlockBytes * 8
// link::replyWindow's span: [e + d, e + d + 2 G + L], G = wire::kReplyGuard (480),
// L = wire::kMaxAnswerLateness (72,000).
inline constexpr SampleTime kWindowSamples = 2 * 480 + 72000;

enum class ChannelKind { Awgn, Good, Moderate, Poor };
ChannelKind parseChannel(const std::string& s);
const char* channelName(ChannelKind kind);

struct Scenario {
    double snr_db = 0.0;  // PEP over the noise in 3 kHz (sim's scale)
    ChannelKind channel = ChannelKind::Awgn;
    std::uint64_t seed = 0;
    double dial_hz = 7.3;      // the receiver hears the sender this far up (before the clocks)
    double clock_ppm = 100.0;  // the sending card's offset magnitude; its sign is drawn per seed
    double window_s = kWindowSamples / kFs;
};

// What the ACK's receiver has: its card's samples, the window its ACK's first modulated sample
// may lie in, and the session's CFO. The truth fields are for the log only.
struct Heard {
    std::vector<float> audio;
    SampleTime window_from = 0;
    SampleTime window_to = 0;
    double session_cfo_hz = 0.0;
    int chirp_tries = 0;        // chirps the session needed until one was found (an earlier frame)
    double clock_ppm = 0.0;     // the sending card's offset this trial
    double true_start = 0.0;    // receiver sample of the ACK's first modulated sample
    double true_cfo_hz = 0.0;   // at 1500 Hz, dial and clocks
};

// The sender keys `keyed` (peak control's output: `lead` samples before the first modulated
// sample) at a start drawn uniformly over the window; an empty `keyed` sends nothing (noise only).
Heard overTheAir(std::span<const float> keyed, std::size_t lead, const Scenario& scenario);

// The block the check sees, and what the receiver concluded.
struct Check {
    std::uint32_t key = 0;  // the call's ACK key (wire::ackKey)
    bool refuse_all = false;  // noise / mismatch: a check no block passes (the decoders run in full)
    // Every block the decoders offered the check, in order (the false-accept estimator's input).
    std::vector<std::vector<std::uint8_t>> offered;
    bool operator()(std::span<const std::uint8_t> block);
};

struct Decision {
    bool accepted = false;
    std::vector<std::uint8_t> block;  // the accepted block
    double start = 0.0;               // the ACK's first modulated sample as timed (receiver samples)
    bool timed = false;               // start is set: accepted, or a miss's first timing tried
    int candidates = 0;               // timings decoded
    int decodes = 0;                  // decoder runs (timings x passes)
    double rx_ms = 0.0;
    double cfo_hz = 0.0;              // the CFO the decision used (session + residual)
};

// One ACK candidate: its air and its receiver.
class AckWave {
   public:
    virtual ~AckWave() = default;
    virtual std::string name() const = 0;
    virtual std::size_t airBits() const = 0;
    // Peak control's output for the block: `lead` samples before the first modulated sample.
    virtual std::vector<float> keyed(std::span<const std::uint8_t> block, std::size_t* lead) const = 0;
    virtual double bodySeconds() const = 0;
    // The unit-amplitude body before peak control (for the energy report).
    virtual std::vector<float> body(std::span<const std::uint8_t> block) const = 0;
    virtual Decision receive(const Heard& heard, Check& check) const = 0;
};

struct WaveOptions {
    std::string kind = "tone";  // tone | dsss
    std::size_t air_bits = 240;  // tone: the coded bits (240 = today's ACK)
    int sf = 8;                  // dsss: chips per slot
    int pilot = 8;               // dsss: every pilot-th slot a known pilot
    int slots = 384;             // dsss: slots (384 x 8 chips at 2000 chip/s = 1.536 s)
    int candidates = 4;          // dsss: timings decoded, best acquisition statistic first
    int passes = 3;              // dsss: decode passes (decision-directed re-estimation)
    double cfo_search_hz = 6.0;  // dsss: residual CFO searched +- this (chirp phantom + Doppler)
    double dd_gate = 0.0;
    bool cv_min_only = false;  // dsss: the smoother at the cross-validation's minimum (no 1-SE rule)        // dsss: a DD pass only after a decode whose half agreement >= this
};
std::unique_ptr<AckWave> makeWave(const WaveOptions& options);
std::unique_ptr<AckWave> makeToneAck(const WaveOptions& options);
std::unique_ptr<AckWave> makeDsssAck(const WaveOptions& options);

// The bits of a coded block, one per element, MSB first.
std::vector<std::uint8_t> unpackBits(std::span<const std::uint8_t> packed, std::size_t bits);

}  // namespace ackstudy
