#pragma once

// MSK-DSSS, the coherent spread robust modem (docs/design/phy.md, Spread robust modem): BPSK coded
// bits, each spread over 8 MSK chips at 2000 chips/s centred on 1500 Hz, one slot in 8 a known
// pilot. MSK chips are offset-QPSK half-sine pulses, so the complex envelope is constant (the
// audio's analytic one ripples where MSK's spectrum reaches past 0 Hz: 1.25 dB peak over mean). The
// receiver acquires the paths, the residual CFO and the cards' drift on the pilots, combines up to
// three paths (RAKE) on a smoothed channel estimate, and reads the frame again with the decoder's
// soft output as evidence (decoder-aided passes).

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

// The band's centre: the chirp's 300-2700 Hz.
inline constexpr double kSpreadCentreHz = 1500.0;
// MSK's 99 % power band is 1.18 times its chip rate; the largest rate with whole samples a chip
// whose 99 % band fits the 2400 Hz of 300-2700 Hz: ceil(48000 x 1.18 / 2400) = 24 samples.
inline constexpr std::size_t kSpreadChipSamples = 24;
// Chips per coded bit. 2560 slots in 10.24 s: the code sends each of its rate-1/3 bits once and
// repeats 788, so a longer slot would trade repeats for nothing on AWGN, and a shorter one
// pass the code's 6x limit; 8 also puts 16 slots in 3 robust symbols.
inline constexpr std::size_t kSpreadSlotChips = 8;
inline constexpr std::size_t kSpreadSlotSamples = kSpreadSlotChips * kSpreadChipSamples;
// One slot in 8 is a pilot: 0.58 dB of the energy. At the AWGN floor (-16 dB) the acquisition
// statistic then stands about 10 standard deviations over noise; 1 in 16 halves its per-block SNR.
inline constexpr std::size_t kSpreadPilotPeriod = 8;
// The frame grows in blocks of 3 robust symbols (3072 samples): 16 slots, 14 of them data, so a
// frame is always a whole number of robust symbols.
inline constexpr std::size_t kSpreadBlockSlots = 16;
inline constexpr std::size_t kSpreadBlockAirBits =
    kSpreadBlockSlots - kSpreadBlockSlots / kSpreadPilotPeriod;
inline constexpr std::size_t kSpreadBlockSamples = kSpreadBlockSlots * kSpreadSlotSamples;
static_assert(kSpreadBlockSamples == 3 * kRobustSymbolSamples);

// The air bits of a frame in whole blocks: the fewest that hold min_air_bits.
std::size_t spreadAirBits(std::size_t min_air_bits);
// A frame's samples on the sender's clock (air_bits whole blocks).
std::size_t spreadFrameSamples(std::size_t air_bits);
// Slot k is a pilot (+1, spread like the data) when k is a multiple of the pilot period.
constexpr bool spreadPilotSlot(std::size_t slot) {
    return slot % kSpreadPilotPeriod == 0;
}

// Appends a frame of `air_bits` (whole blocks) of `air` (fec's codeword, MSB-first bytes; bit 0
// sends +1) at `amplitude`, the complex envelope's constant value. The chip train is cyclic: the
// last chip's second half lies under the first chip's first half, so the envelope is constant from
// the frame's first sample to its last.
void spreadModulate(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
                    std::vector<float>& audio);

// Where the receiver's channel estimate takes its evidence after the first pass: the pilots alone,
// the decoder's a-posteriori soft decisions, or its extrinsic ones (posterior less the bit's own
// channel reading). Measurement switches of the candidate: the measured winner stays, alone.
enum class SpreadEvidence : std::uint8_t { Pilots, Posterior, Extrinsic };

// What feeds the smoothing width's fit (cross-validated on the pilots, or re-fitted each pass on
// the soft decisions too) and what feeds the tracking (the smoother's observations) after the
// first pass.
struct SpreadFeedback {
    SpreadEvidence width = SpreadEvidence::Pilots;
    SpreadEvidence tracking = SpreadEvidence::Posterior;
};

// A frame to read: its first sample in the analytic span and the CFO (the chirp's), the stride
// (1024 at the cards' clock ratio, as RobustRead's), and how far each may be off: the frame's
// first path from `first` (the chirp's lock error; the design delay is added here), the CFO
// from cfo_hz, and the cards' ratio from stride / 1024.
struct SpreadRead {
    double first = 0.0;
    double cfo_hz = 0.0;
    double stride = static_cast<double>(kRobustSymbolSamples);
    double timing_span_samples = 0.0;
    double cfo_span_hz = 0.0;
    double drift_span_ppm = 0.0;
};

// What the acquisition found: the residual CFO it removed, the drift it read, the paths.
inline constexpr std::size_t kSpreadMaxPaths = 3;
struct SpreadAcquisition {
    double cfo_hz = 0.0;     // beyond SpreadRead::cfo_hz
    double drift_ppm = 0.0;  // beyond SpreadRead::stride
    std::size_t paths = 0;
    std::array<int, kSpreadMaxPaths> delays_samples{};  // from SpreadRead::first
    std::array<double, kSpreadMaxPaths> powers{};       // mean |gain|^2 over the frame
    double doppler_sigma_hz = 0.0;                      // the smoother's Gaussian Doppler fit
    bool significant = false;  // a path stood out of the noise law (else the strongest is read)
};

// The receiver's state for one frame size, built once and reused frame after frame.
class SpreadDemodulator {
   public:
    explicit SpreadDemodulator(std::size_t air_bits, SpreadFeedback feedback = {});
    ~SpreadDemodulator();
    SpreadDemodulator(SpreadDemodulator&&) noexcept;
    SpreadDemodulator& operator=(SpreadDemodulator&&) noexcept;
    SpreadDemodulator(const SpreadDemodulator&) = delete;
    SpreadDemodulator& operator=(const SpreadDemodulator&) = delete;

    // The first pass: acquisition, the pilots' channel estimate and the frame's soft bits
    // (positive: 0), llrs.size() its air bits. An unheard slot (digital silence) gives none.
    FrameQuality demodulate(const SpreadRead& read, std::span<const dsp::Complex> analytic,
                            std::span<float> llrs);
    // A later pass on the same frame: the decoder's a-posteriori LLR of every air bit (fec's
    // air_posterior) joins the pilots as evidence, and the frame's soft bits are read again.
    // False (llrs untouched) when no frame was read or the tracking reads the pilots alone.
    bool reread(std::span<const float> air_posterior, std::span<float> llrs);

    const SpreadAcquisition& acquisition() const;
    // The last pass's soft bits as hypothesis metrics (two per bit), for joining receptions.
    const SoftSymbols& symbols() const;

   private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace ultra::phy
