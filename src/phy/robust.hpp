#pragma once

// The robust waveform's modems as one table (docs/design/phy.md, The robust-modem table): each
// entry sizes, modulates and reads its frames, so rx and tx pick a modem by the frame's modulation
// and never branch on which one it is.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "dsp/fft.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

// Where a frame lies: its first symbol in the analytic span, the CFO to mix it down by, how DPSK
// treats the residual its own symbols show, and the symbol stride in the
// receiver's samples: the sender's 1024 at the session's clock ratio. Then how far each may be
// off, each a bound to search within: the frame's first path from `first` (the chirp's lock error,
// and the drift over a burst's earlier members), the CFO from cfo_hz (the chirp's phantom bound)
// and the clocks' ratio from stride / 1024, in ppm. A modem that does not search reads at the
// values given.
struct RobustFrameRead {
    double first = 0.0;
    double cfo_hz = 0.0;
    ResidualCfo residual = ResidualCfo::Significant;
    double stride = static_cast<double>(kRobustSymbolSamples);
    double timing_span_samples = 0.0;
    double cfo_span_hz = 0.0;
    double drift_span_ppm = 0.0;
};

// A later pass's soft bits from the decoder's evidence, on fec's scale (positive: 0): llrs holds
// the soft bits the decoder last read and air_posterior its a-posteriori LLRs on them; llrs becomes
// the next pass's soft bits. False, llrs untouched, when the frame has no use for them: the pass
// loop stops.
class Rereader {
   public:
    virtual ~Rereader() = default;
    virtual bool reread(std::span<const float> air_posterior, std::span<float> llrs) = 0;
};

// One frame size's receiver, built once and reused frame after frame: the soft bits of a frame
// (llrs.size() its air bits), later passes on the decoder's evidence, and the hypothesis metrics
// the last pass came from (copy combining).
class RobustReader : public Rereader {
   public:
    virtual FrameQuality read(const RobustFrameRead& frame, std::span<const dsp::Complex> analytic,
                              std::span<float> llrs) = 0;
    virtual const SoftSymbols& symbols() const = 0;
    // The samples past the frame's last one (first plus its samples at the stride) that a read at
    // `frame` takes: its search's reach. A read is a function of the frame's samples and these.
    virtual double tailSamples(const RobustFrameRead& frame) const = 0;
};

// A pass on hypothesis metrics (iterative demapping): every air bit's extrinsic information, its
// a-posteriori LLR less the soft bit the decoder read, damped by kExtrinsicScale, weighs each
// group's hypotheses (softBits with a prior). How DQPSK rereads its own symbols, and
// how rx rereads joined receptions. A group of one bit reads the same under any prior: such
// metrics have no use for a pass.
class SymbolReread final : public Rereader {
   public:
    // Reserved for `air_bits` soft bits: no pass on a frame that size allocates.
    explicit SymbolReread(std::size_t air_bits);
    // The metrics the passes read, which must outlive them.
    void bind(const SoftSymbols& symbols) { symbols_ = &symbols; }
    // The soft bits a pass takes without allocating.
    std::size_t reserved() const { return prior_.capacity(); }
    bool reread(std::span<const float> air_posterior, std::span<float> llrs) override;

   private:
    const SoftSymbols* symbols_ = nullptr;
    std::vector<float> prior_;
};

// Every input of tx's clip rule, SINR_k = 1 / (1 / (g_k P x) + D / P), for a modem whose envelope
// is not constant; the clip grid is tx's (docs/design/phy.md, The robust-modem table).
struct ShapedEnvelope {
    // The matched read, linear: the statistics the one-pass demodulator decides on, at the frame's
    // nominal timing and no CFO, matched_cells(air_bits) of them, read from the frame's real audio
    // (its first sample first). tx reads a clean frame and its controlled copy through it.
    std::size_t (*matched_cells)(std::size_t air_bits);
    void (*matched_read)(std::span<const float> audio, std::size_t air_bits,
                         std::span<dsp::Complex> cells);
    // Each cell's frequency, where tx takes the channel's gain.
    void (*cell_hz)(std::size_t air_bits, std::span<double> hz);
    // Information per coded bit of the one-pass demapper against a cell's SINR (linear).
    double (*bit_information)(double cell_sinr);
};

// What a frame's decode costs depend on. The costs themselves are each platform's measurement.
struct RobustDecodeShape {
    bool rereads;  // a pass can move its soft bits (else reread is always false)
    // Its read removes a residual CFO by RobustFrameRead::residual's rule, so a refused frame has a
    // second reading at the other rule (rx, Recovery). A modem whose symbols show none, or that
    // searches the CFO within cfo_span_hz itself, has no second reading.
    bool residual_rule;
};

struct RobustModem {
    Modulation modulation;
    std::size_t (*air_bits)(std::size_t min_air_bits);   // the fewest whole symbols' air bits
    std::size_t (*frame_samples)(std::size_t air_bits);  // whole robust symbols
    // The frame's audio, appended: the first `air_bits` of `air` (fec's codeword, MSB-first
    // bytes) at `amplitude`, each tone's or carrier's. The transmitter's frame before its peak
    // control, and the receiver's copy of a decoded frame (its timing).
    void (*modulate)(std::span<const std::uint8_t> air, std::size_t air_bits, double amplitude,
                     std::vector<float>& audio);
    // Where its signal lies: the span of its tones' or carriers' centres, or for a single carrier
    // its 99 % power band.
    double low_hz;
    double high_hz;
    // tx's clip rule's inputs; none for a constant envelope (clip ratio 1).
    std::optional<ShapedEnvelope> shaped;
    RobustDecodeShape decode;
    std::unique_ptr<RobustReader> (*make_reader)(std::size_t air_bits);
};

// The first `air_bits` of fec's codeword bytes (MSB first), one bit per element: what each
// modem's modulator sends.
std::vector<std::uint8_t> airBitsOf(std::span<const std::uint8_t> air, std::size_t air_bits);

// A band's family, one entry per robust modulation: DQPSK and spread wideband, spread alone at 500
// Hz.
std::span<const RobustModem> robustModems(Band band);
// `modulation`'s entry; it must be one of the band's.
const RobustModem& robustModem(Band band, Modulation modulation);
// The wideband entry, for the callers that do not carry a call's band yet.
inline const RobustModem& robustModem(Modulation modulation) {
    return robustModem(Band::Wide, modulation);
}

// Shorthands for a modulation's entry: its frame sizes and its modulator.
inline std::size_t robustAirBits(Modulation modulation, std::size_t min_air_bits) {
    return robustModem(modulation).air_bits(min_air_bits);
}
// The air bits of one symbol: the shortest frame's.
inline std::size_t robustBitsPerSymbol(Modulation modulation) {
    return robustAirBits(modulation, 1);
}
// The symbols a frame of `air_bits` puts on the air.
inline std::size_t robustSymbols(Modulation modulation, std::size_t air_bits) {
    return robustModem(modulation).frame_samples(air_bits) / kRobustSymbolSamples;
}
inline void robustModulate(Modulation modulation, std::span<const std::uint8_t> air,
                           std::size_t air_bits, double amplitude, std::vector<float>& audio) {
    robustModem(modulation).modulate(air, air_bits, amplitude, audio);
}

}  // namespace ultra::phy
