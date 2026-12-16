#pragma once

// The fast waveform's frame (docs/design/phy.md, OFDM): its geometries, its cells (an LTS pair,
// then data symbols with scattered pilots and known spare cells) and its modulator. One code for
// the wideband and the 500 Hz geometry.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/design_channel.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "phy/constellation.hpp"

namespace ultra::phy {

// The design channel's delay (ITU Poor: two equal paths 2 ms apart), the longest the modem is
// specified for: the CP is sized for it, and the chirp's phantom bound is taken at it.
inline constexpr double kDesignDelayS = kItuPoor.delay_s;
static_assert(kDesignDelayS == 0.002);
inline constexpr std::size_t kDesignDelaySamples =
    static_cast<std::size_t>(kDesignDelayS * kSampleRateHz);
static_assert(kDesignDelaySamples == 96);

// The carriers are contiguous, an odd count centred on kOfdmCentreHz.
struct OfdmGeometry {
    std::size_t fft_size;
    std::size_t cp_samples;
    std::size_t carriers;

    friend constexpr bool operator==(const OfdmGeometry&, const OfdmGeometry&) = default;
};

// Wideband allows 16 samples at each end of the design delay for timing and filter
// transients (docs/design/phy.md, Guard interval). The 500 Hz CP covers twice the delay.
inline constexpr std::size_t kWideGuardSamples = 16;
inline constexpr OfdmGeometry kWideOfdm{
    .fft_size = 1024, .cp_samples = kDesignDelaySamples + 2 * kWideGuardSamples, .carriers = 59};
inline constexpr OfdmGeometry kNarrowOfdm{.fft_size = 2048, .cp_samples = 192, .carriers = 21};
inline constexpr double kOfdmCentreHz = 1500.0;  // both channels' centre (SPEC)
inline constexpr std::size_t kLtsSymbols = 2;    // the pair: channel, noise and residual CFO

constexpr std::size_t symbolSamples(const OfdmGeometry& geometry) {
    return geometry.fft_size + geometry.cp_samples;
}

// At delay D the FFT can start 0..CP-D samples before the body. Take the whole-sample
// midpoint, also for experimental prefixes, unless the wideband clock study applies.
constexpr std::size_t centredAdvance(const OfdmGeometry& geometry) {
    return geometry.cp_samples > kDesignDelaySamples
               ? (geometry.cp_samples - kDesignDelaySamples) / 2
               : 0;
}

// Empirical wideband choice from the paired clock sweep (docs/design/phy.md, Guard
// interval). Revisit once the receiver estimates delay or tracks the sample clock.
inline constexpr std::size_t kWideNominalStrideAdvance = 24;
static_assert(kWideNominalStrideAdvance + kDesignDelaySamples <= kWideOfdm.cp_samples);

constexpr std::size_t defaultOfdmAdvance(const OfdmGeometry& geometry) {
    return geometry == kWideOfdm ? kWideNominalStrideAdvance : centredAdvance(geometry);
}

constexpr double carrierSpacingHz(const OfdmGeometry& geometry) {
    return kSampleRateHz / static_cast<double>(geometry.fft_size);
}

// Carrier i's bin in the symbol's FFT of the passband signal: 1500 Hz is exactly bin 32
// wideband and 64 at 500 Hz (1500 N / 48000, in integers).
constexpr std::size_t carrierBin(const OfdmGeometry& geometry, std::size_t carrier) {
    const std::size_t centre = static_cast<std::size_t>(kOfdmCentreHz) * geometry.fft_size /
                               static_cast<std::size_t>(kSampleRateHz);
    return centre - (geometry.carriers - 1) / 2 + carrier;
}

// A frame: its geometry, the modulation of its data cells, its pilot spacing d (carrier i of data
// symbol s is a pilot when (i - s) mod d is 0) and the codeword's air bits it carries.
struct OfdmShape {
    OfdmGeometry geometry;
    Modulation modulation;
    std::size_t pilot_spacing;
    std::size_t air_bits;
};

// A frame can be built: one of the two geometries (the LTS is a table for each), a coherent
// modulation (QPSK, 8PSK, 16/32/64QAM: the robust waveform's are not OFDM's), a pilot spacing of
// at least 2 (0 has no pilot grid, 1 makes every cell a pilot and leaves no room for data) and at
// least one air bit and at most kMaxOfdmAirBits.
bool isValid(const OfdmShape& shape);

// The modulator and its tables also support wide prefixes from the design delay to one FFT
// for offline comparisons. isValid and ofdmShape still require a production geometry.
bool canModulate(const OfdmShape& shape);

// The pilot spacing of a rung's frame on a geometry: 8 wideband and 6 at 500 Hz, the same on
// every rung. Measured on ITU Poor, and provisional until the finer measurement docs/design/phy.md
// lists. At 500 Hz a carrier's pilot comes back every 280 ms at 6 against 192 ms wideband
// at 8; at 500 Hz 4 and 6 measure alike and 8 (373 ms) loses. The
// receiver knows d from the rung and the geometry, so it is the wire's.
constexpr std::size_t pilotSpacing(const OfdmGeometry& geometry,
                                   [[maybe_unused]] const Rung& rung) {
    return geometry == kNarrowOfdm ? 6 : 8;
}

// An OFDM data member's data cells on every rung and geometry (docs/design/link.md, The OFDM
// burst): one turbo codeword, 1296 information bits at QPSK R1/4 to 11,664 at 64QAM R3/4. The air
// bits are these cells times the rung's bits per cell; the code is rx::ofdmDataCode's.
inline constexpr std::size_t kOfdmMemberCells = 2592;

// The most air bits one OFDM frame carries: 2^20. The largest frame a rung sends holds about
// 15,552 (2592 cells of 64QAM); the bound keeps a frame's sample count under 2^31 on every
// geometry and spacing (QPSK at 500 Hz and d = 2: ~50,000 symbols of 2240 samples).
inline constexpr std::size_t kMaxOfdmAirBits = std::size_t{1} << 20U;

// A rung's frame on a geometry, carrying `air_bits`: the one place link and phy take a frame's
// shape from. Checked in every build: nullopt unless `code` is an OFDM rung of the catalog,
// `geometry` is kWideOfdm or kNarrowOfdm exactly, and air_bits is 1..kMaxOfdmAirBits.
std::optional<OfdmShape> ofdmShape(const OfdmGeometry& geometry, RungCode code,
                                   std::size_t air_bits);

bool isPilot(const OfdmShape& shape, std::size_t data_symbol, std::size_t carrier);

// Data symbols after the LTS pair: the fewest whose data cells hold the air bits.
std::size_t dataSymbols(const OfdmShape& shape);

std::size_t frameSamples(const OfdmShape& shape);

// The known value of a cell that carries no air bit: a pilot is +-1, a spare cell (after the air
// bits, in the last data symbol) one of the constellation's points, both drawn from SplitMix64 on
// (symbol, carrier), so the receiver knows them all.
dsp::Complex knownCell(const Constellation& constellation, std::size_t data_symbol,
                       std::size_t carrier, bool pilot);

// The LTS's cells: unit modulus on every carrier, phases from a frozen table of 1/65536 turns.
// Both ends must hold the same cells on every platform, and an iterative float search need not
// converge alike everywhere, so the table is the wire's and the search is its derivation: Newman's
// phases refined by alternating projections (the envelope made constant, then every carrier's
// magnitude restored to 1) for the lowest crest. tests/phy/test_ofdm_frame.cpp runs the search
// and pins the table to it.
std::vector<dsp::Complex> ltsCells(const OfdmGeometry& geometry);

// The peak over the mean power of a symbol's envelope, read 4 times oversampled: the crest the
// LTS's phases minimise.
double envelopeCrest(const OfdmGeometry& geometry, std::span<const dsp::Complex> cells);

// Each data symbol's cells by role, symbol-major: a pilot, a spare cell (known, after the air
// bits) or the index of the data cell, in air-bit order.
inline constexpr std::int32_t kPilotCell = -1;
inline constexpr std::int32_t kSpareCell = -2;

std::vector<std::int32_t> cellRoles(const OfdmShape& shape);

// A frame's tables, built once per session configuration: its shape, its data cells'
// constellation, its LTS cells and its cells' roles.
struct OfdmTables {
    OfdmShape shape;
    Constellation constellation;
    std::vector<dsp::Complex> lts;
    std::vector<std::int32_t> roles;
};

OfdmTables ofdmTables(const OfdmShape& shape);

// Appends the frame to `audio`: the LTS pair, then the data symbols, each its CP and its FFT
// length, real passband at a mean power of rms^2 per sample (every geometry alike; tx sets the
// peak). air: fec's codeword, shape.air_bits MSB-first in air order; the data cells take them
// MSB-first in symbol-then-carrier order, a last partial cell's spare bits 0.
void ofdmModulate(const OfdmTables& tables, std::span<const std::uint8_t> air, double rms,
                  std::vector<float>& audio);

// Weighted overlap-add at each OFDM join. The transition occupies the preceding body's
// last 'before' samples and the new prefix's first 'after' samples.
struct OfdmTaper {
    std::size_t before = 0;
    std::size_t after = 0;
};

// Padded keeps the entire overlap for a separately rendered member. Trimmed keeps
// only samples inside the nominal symbol train.
enum class OfdmEnds { Padded, Trimmed };

// Apply once to whole CP + body symbols (including training) after peak control and
// before filtering. Padded takes [before scratch][symbols][after scratch], overwriting
// both margins. Trimmed takes just [symbols]. Silence outside the train. No allocation
// or change of stride. A zero taper leaves every sample bit-exact. Returns false without
// writing for a geometry outside canModulate, invalid ends, an empty or partial train,
// or a transition longer than a prefix. Delay and timing guard are the caller's budget.
bool taperOfdmEdges(const OfdmGeometry& geometry, OfdmTaper taper, std::span<float> samples,
                    OfdmEnds ends = OfdmEnds::Padded);

}  // namespace ultra::phy
