#pragma once

// Bottom-rung study (scratch, never merged): link-level FER of candidate robust waveforms through
// v2's simulated air, turbo codec and FFT. Every waveform leaves at the same PEP through tx's
// robust peak-control rule; the information block is wire's 480-bit robust data block.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "fec/codec.hpp"
#include "sim/random.hpp"

namespace bs {
namespace fec = ultra::fec;
namespace sim = ultra::sim;

using Complex = std::complex<float>;
inline constexpr double kFs = 48000.0;
inline constexpr std::size_t kInfoBits = 480;

enum class ChannelKind { Awgn, Good, Moderate, Poor };

struct Trial {
    double snr_db = 0.0;
    ChannelKind channel = ChannelKind::Awgn;
    std::uint64_t seed = 0;
    double dial_hz = 7.3;
    bool real_sync = false;  // timing and CFO from sync::ChirpDetector on a chirp before the frame
    bool want_clean = false;  // also deliver the noiseless reception (same fading): genie CSI
    double clock_ppm = 0.0;   // the receiving card runs this fast (sim::VirtualCard's resampler)
};

// What the receiver gets: its analytic signal and where it believes the frame starts.
struct Reception {
    std::vector<Complex> analytic;
    std::vector<Complex> clean;  // the same reception without noise, when Trial::want_clean
    double first = 0.0;   // the frame's first sample in `analytic` (genie or chirp)
    double cfo_hz = 0.0;  // the CFO to remove (genie or chirp)
    bool chirp_found = true;
    double true_first = 0.0;
    double true_cfo_hz = 0.0;
    double timing_error = 0.0;  // chirp's frame start minus the truth, samples
    double cfo_error_hz = 0.0;
};

// Sends `frame` (unit-level audio before peak control) after a dual chirp through the trial's
// channel, every sample within `peak` after tx's robust peak control.
Reception transmit(std::span<const float> frame, const Trial& trial, double* papr_db);

// A coded block and a decoder with a genie check (the real frame's CRC-32 has a 2^-32 miss).
struct Block {
    std::vector<std::uint8_t> info;      // kInfoBits / 8 bytes
    std::vector<std::uint8_t> air;       // packed
    std::vector<std::uint8_t> air_bits;  // one bit per element
};
Block makeBlock(const fec::Codec& codec, sim::Random& random);

struct DecodeResult {
    bool ok = false;
    int outer = 0;       // demod/decode passes
    int iterations = 0;  // turbo iterations, summed
};

// Decodes llrs; posterior (air_bits or empty) receives the decoder's a-posteriori LLRs.
bool decodeOnce(fec::Codec& codec, std::span<const float> llrs, const Block& block,
                std::span<float> posterior, int* iterations);

// Bit LLRs of groups of M hypotheses (metric: M per group, natural binary labels, MSB first),
// with an a-priori LLR per bit (prior may be empty), extrinsic: each bit's own prior removed.
void demapMary(std::span<const double> metric, int bits_per_group, std::span<const float> prior,
               std::span<float> llrs);

// BICM with iterative demapping: demap, decode, feed back the decoder's extrinsic, up to `passes`.
DecodeResult decodeMary(fec::Codec& codec, std::span<const double> metric, int bits_per_group,
                        const Block& block, int passes);

// One candidate waveform.
class Waveform {
   public:
    virtual ~Waveform() = default;
    virtual std::string name() const = 0;
    virtual std::size_t airBits() const = 0;
    virtual double airtimeS() const = 0;
    virtual std::vector<float> modulate(std::span<const std::uint8_t> air_bits) const = 0;
    virtual DecodeResult receive(const Reception& reception, fec::Codec& codec,
                                 const Block& block, const Trial& trial) const = 0;
};

struct WaveOptions {
    std::string kind;     // fsk16, css, mfsk, dsss
    int rate_den = 4;     // 16-FSK and DSSS: R1/rate_den with rate_num = 1
    int m = 64;           // css / mfsk alphabet
    double band_hz = 2000.0;
    int pilot_period = 16;  // css: every Pth symbol; dsss: every Pth slot
    int sf = 8;             // dsss chips per slot
    double frame_s = 10.24;  // css/dsss airtime
    int passes = 1;         // demod/decode passes (BICM-ID or DD channel re-estimation)
    bool genie_law = false;   // css: the true Rician line fraction (1 AWGN, 0 fading)
    bool genie_doppler = false;  // dsss: the true Doppler spread for the smoother
    bool drift = false;          // dsss: search and undo the sound-card clock drift
    double chip_rate = 1500.0;   // ref: chips/s of c(t), 0 unspread
    std::string est = "ref";     // ref: "ref" (as written) or "known" (data-aided oracle)
    std::string ref_proj = "plain";  // ref: "plain" (as written) or "oblique" (data-null)
};
std::unique_ptr<Waveform> makeWaveform(const WaveOptions& options);

std::unique_ptr<Waveform> makeFsk16(const WaveOptions& options);
std::unique_ptr<Waveform> makeCss(const WaveOptions& options);
std::unique_ptr<Waveform> makeDsss(const WaveOptions& options);
std::unique_ptr<Waveform> makeRef(const WaveOptions& options);

// The reference-phase arm's oblique projection, checked on its own modulator (ref_wave.cpp):
// prints one line per check, returns the failures.
int refSelfTest();

// A frame's energy after the transmitter's peak control (the rule `transmit` applies), each
// quantity on its own: a body PAPR is neither in-band distortion nor emissions.
struct EnergyReport {
    double body_s = 0.0;              // the modulated frame
    double keyed_s = 0.0;             // what is keyed: peak control's lead, the body, its tail
    double body_papr_db = 0.0;        // the body's envelope peak over its mean power
    double body_energy_peak_s = 0.0;  // the body's energy in seconds at the peak power
    double keyed_energy_peak_s = 0.0; // the whole keyed output's, the same unit
    double peak_db = 0.0;             // the keyed output's largest envelope over the target peak
    double occupied_lo_hz = 0.0;      // 99 % of the keyed output's power lies between these
    double occupied_hi_hz = 0.0;
    double outside_band_db = 0.0;     // power outside 300-2700 Hz over the total
};
EnergyReport measureEnergy(std::span<const float> frame);
void printEnergy(const std::string& name, const EnergyReport& e);

double dopplerSpreadHz(ChannelKind kind);
double pathDelayS(ChannelKind kind);

}  // namespace bs
