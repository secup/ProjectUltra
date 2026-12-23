#pragma once

// MSK-DSSS, the coherent spread robust modem (docs/design/phy.md, Spread robust modem): BPSK coded
// bits, each spread over MSK chips centred on 1500 Hz (8 at 2000 chips/s wideband, 2 at 375 at 500
// Hz), one slot in 8 a known pilot. MSK chips are offset-QPSK half-sine pulses, so the complex
// envelope is constant (the audio's analytic one ripples where MSK's spectrum reaches past 0
// Hz: 1.25 dB peak over mean). The receiver acquires the paths, the residual CFO and the cards'
// drift on the pilots, combines up to three paths (RAKE) on a smoothed channel estimate, and reads
// the frame again with the decoder's soft output as evidence (decoder-aided passes).

#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

#include "base/band.hpp"
#include "base/design_channel.hpp"
#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

// One slot in 8 is a pilot: 0.58 dB of the energy. At the AWGN floor (-16 dB) the acquisition
// statistic then stands about 10 standard deviations over noise; 1 in 16 halves its per-block SNR.
inline constexpr std::size_t kSpreadPilotPeriod = 8;
// The frame grows in blocks of 16 slots, 14 of them data: a whole number of robust symbols on
// either band.
inline constexpr std::size_t kSpreadBlockSlots = 16;
inline constexpr std::size_t kSpreadBlockAirBits =
    kSpreadBlockSlots - kSpreadBlockSlots / kSpreadPilotPeriod;

// A band's chips and slots; everything else follows from them.
struct SpreadGeometry {
    std::size_t chip_samples;
    std::size_t slot_chips;  // chips per coded bit

    // MSK's 99 % power band is 1.18 times its chip rate, about the channel's centre.
    constexpr double bandHz() const {
        return 1.18 * kSampleRateHz / static_cast<double>(chip_samples);
    }
    constexpr std::size_t slotSamples() const { return slot_chips * chip_samples; }
    constexpr double slotSeconds() const {
        return static_cast<double>(slotSamples()) / kSampleRateHz;
    }
    constexpr double pilotSeconds() const {
        return static_cast<double>(kSpreadPilotPeriod) * slotSeconds();
    }
    constexpr std::size_t blockSamples() const { return kSpreadBlockSlots * slotSamples(); }
    // A chip's half-sine spans two chips; a slot's reference spans its chips' pulses.
    constexpr std::size_t pulseSamples() const { return 2 * chip_samples; }
    constexpr std::size_t referenceSamples() const { return slotSamples() + chip_samples; }
    // One path per resolvable pulse across the design delay.
    constexpr std::size_t maxPaths() const { return 1 + kDesignDelaySamples / pulseSamples(); }
    // The pilots summed coherently per block: within half the design channel's coherence time,
    // 1 / (2 pi sigma_f) with ITU Poor's sigma_f = spread / 2 = 0.5 Hz: 0.159 s.
    constexpr std::size_t blockPilots() const {
        return static_cast<std::size_t>(
            1.0 / (4.0 * std::numbers::pi * (kItuPoor.spread_hz / 2.0)) / pilotSeconds());
    }
};
// Wideband: the largest chip rate with whole samples a chip whose 99 % band fits the chirp's
// 300-2700 Hz: ceil(48000 x 1.18 / 2400) = 24 samples, 320-2680 Hz. 8 chips a bit: 2560 slots in
// 10.24 s, in which the code sends each of its rate-1/3 bits once and repeats 788, so a longer
// slot would trade repeats for nothing on AWGN, and a shorter one pass the code's 6x limit.
inline constexpr SpreadGeometry kWideSpread{.chip_samples = 24, .slot_chips = 8};
// 500 Hz: 375 chips/s, 1279-1721 Hz, inside a 500 Hz filter. A bit's energy is its length's,
// whatever its chips: 2 long ones take 1.33 times the wideband's 8 and carry 1.2 dB more. 128
// samples, not the 114 the band allows: a block is then 4 whole robust symbols. The paths of the
// design channel no longer resolve (maxPaths 1).
inline constexpr SpreadGeometry kNarrowSpread{.chip_samples = 128, .slot_chips = 2};
static_assert(kWideSpread.blockSamples() == 3 * kRobustSymbolSamples);
static_assert(kNarrowSpread.blockSamples() == 4 * kRobustSymbolSamples);
static_assert(kWideSpread.maxPaths() == 3 && kNarrowSpread.maxPaths() == 1);
static_assert(kWideSpread.blockPilots() == 4 && kNarrowSpread.blockPilots() == 3);

// A band's geometry. Throws std::invalid_argument for a value outside the enum.
constexpr const SpreadGeometry& spreadOf(Band band) {
    switch (band) {
        case Band::Wide:
            return kWideSpread;
        case Band::Narrow:
            return kNarrowSpread;
    }
    throw std::invalid_argument("not a band");
}

// The air bits of a frame in whole blocks: the fewest that hold min_air_bits.
std::size_t spreadAirBits(std::size_t min_air_bits);
// A frame's samples on the sender's clock (air_bits whole blocks).
std::size_t spreadFrameSamples(const SpreadGeometry& geometry, std::size_t air_bits);
// Slot k is a pilot (+1, spread like the data) when k is a multiple of the pilot period.
constexpr bool spreadPilotSlot(std::size_t slot) {
    return slot % kSpreadPilotPeriod == 0;
}

// Appends a frame of `air_bits` (whole blocks) of `air` (fec's codeword, MSB-first bytes; bit 0
// sends +1) at `amplitude`, the complex envelope's constant value. The chip train is cyclic: the
// last chip's second half lies under the first chip's first half, so the envelope is constant from
// the frame's first sample to its last.
void spreadModulate(const SpreadGeometry& geometry, std::span<const std::uint8_t> air,
                    std::size_t air_bits, double amplitude, std::vector<float>& audio);

// The spread modem reads a RobustFrameRead (phy/robust.hpp): its place, stride and spans, the
// design delay added to the first path's here. It searches its residual CFO within cfo_span_hz
// itself, so `residual` has no part in it.

// The most paths any band resolves.
inline constexpr std::size_t kSpreadMaxPaths = kWideSpread.maxPaths();

// The receiver's state for one frame size, built once and reused frame after frame.
class SpreadDemodulator {
   public:
    SpreadDemodulator(const SpreadGeometry& geometry, std::size_t air_bits);
    ~SpreadDemodulator();
    SpreadDemodulator(SpreadDemodulator&&) noexcept;
    SpreadDemodulator& operator=(SpreadDemodulator&&) noexcept;
    SpreadDemodulator(const SpreadDemodulator&) = delete;
    SpreadDemodulator& operator=(const SpreadDemodulator&) = delete;

    // The first pass: acquisition, the pilots' channel estimate and the frame's soft bits
    // (positive: 0), llrs.size() its air bits. An unheard slot (digital silence) gives none.
    FrameQuality demodulate(const RobustFrameRead& read, std::span<const dsp::Complex> analytic,
                            std::span<float> llrs);
    // A later pass on the same frame: the decoder's a-posteriori LLR of every air bit (fec's
    // air_posterior), less the soft bit it decoded from (llrs: its extrinsic part), weighs each
    // data slot as evidence for the channel beside the pilots, and llrs becomes the frame's soft
    // bits read again. A function of the first pass and its two inputs. False (llrs untouched)
    // when no frame was read.
    bool reread(std::span<const float> air_posterior, std::span<float> llrs);
    // The samples past the frame's last one that a read at `read` takes: its paths' and its
    // drift's reach, and the delays beyond them it reads the noise on.
    double tailSamples(const RobustFrameRead& read) const;

    // The last pass's soft bits as hypothesis metrics (two per bit), for joining receptions.
    const SoftSymbols& symbols() const;

   private:
    struct State;
    std::unique_ptr<State> state_;
};

// The spread modem's entry in a band's robust-modem table (spread_modem.cpp).
RobustModem spreadModem(Band band);

}  // namespace ultra::phy
