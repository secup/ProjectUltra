#pragma once

// The rung catalog: every rung a session can run, by its physical parameters only - waveform,
// modulation and code rate. A rung's code is what the air carries (5 bits, wire);
// thresholds, anchors and measured operating points are rate's, never here.

#include <array>
#include <cstddef>
#include <cstdint>

namespace ultra {

// Spread (MSK-DSSS: BPSK bits over MSK chips, phy/spread.hpp) is the last, so kWaveformCount
// counts every waveform.
enum class Waveform : std::uint8_t { Fsk16, Dpsk, Ofdm, Spread };
inline constexpr std::size_t kWaveformCount = static_cast<std::size_t>(Waveform::Spread) + 1;

// Every modulation a frame uses. Dbpsk carries the robust waveform's control frames (the Connect)
// and is no data rung. Spread is the spread robust modem's, rungs 1 and 2's data modem (phy.md,
// The spread robust modem).
enum class Modulation : std::uint8_t {
    Fsk16,
    Dbpsk,
    Dqpsk,
    Qpsk,
    Psk8,
    Qam16,
    Qam32,
    Qam64,
    Spread
};

// Coded bits each modulation symbol carries (per carrier for the multi-carrier waveforms).
constexpr int bitsPerSymbol(Modulation modulation) {
    switch (modulation) {
        case Modulation::Fsk16:
        case Modulation::Qam16:
            return 4;
        case Modulation::Dqpsk:
        case Modulation::Qpsk:
            return 2;
        case Modulation::Dbpsk:
        case Modulation::Spread:
            return 1;
        case Modulation::Psk8:
            return 3;
        case Modulation::Qam32:
            return 5;
        case Modulation::Qam64:
            return 6;
    }
    return 0;
}

// A code rate as the exact fraction of information bits among coded bits.
struct CodeRate {
    std::uint8_t numerator;
    std::uint8_t denominator;
    constexpr double value() const { return static_cast<double>(numerator) / denominator; }
};

// A rung's code on the air: 0 is no rung, 1..31 a catalog entry.
struct RungCode {
    std::uint8_t value;
    friend constexpr bool operator==(RungCode, RungCode) = default;
};
inline constexpr RungCode kNoRung{0};
inline constexpr std::uint8_t kMaxRungCode = 31;

struct Rung {
    RungCode code;
    Waveform waveform;
    Modulation modulation;
    CodeRate rate;
};

// Codes are grouped by waveform, slowest first within one. Rungs 1 and 2 are the spread modem's,
// its 480-bit block in the spread blocks of a 10.24 s and a 5.12 s slot (16-FSK R1/4's and R1/2's
// airtime): 160 blocks of 14 air bits, 2240 (rate 3/14), and 80, 1120 (rate 3/7), two
// rate-matchings of one mother code. One modem at one spreading factor: a coded bit carries the
// same energy on either rung, in a frame of half the pilots on rung 2 (phy.md, Rung 2 on the
// spread modem).
inline constexpr std::array<Rung, 13> kRungs = {{
    {{1}, Waveform::Spread, Modulation::Spread, {3, 14}},
    {{2}, Waveform::Spread, Modulation::Spread, {3, 7}},
    {{3}, Waveform::Dpsk, Modulation::Dqpsk, {1, 4}},
    {{4}, Waveform::Ofdm, Modulation::Qpsk, {1, 4}},
    {{5}, Waveform::Ofdm, Modulation::Qpsk, {1, 2}},
    {{6}, Waveform::Ofdm, Modulation::Qpsk, {2, 3}},
    {{7}, Waveform::Ofdm, Modulation::Qpsk, {3, 4}},
    {{8}, Waveform::Ofdm, Modulation::Psk8, {2, 3}},
    {{9}, Waveform::Ofdm, Modulation::Qam16, {2, 3}},
    {{10}, Waveform::Ofdm, Modulation::Qam16, {3, 4}},
    {{11}, Waveform::Ofdm, Modulation::Qam32, {2, 3}},
    {{12}, Waveform::Ofdm, Modulation::Qam64, {2, 3}},
    {{13}, Waveform::Ofdm, Modulation::Qam64, {3, 4}},
}};

// The rung of a code; nullptr for kNoRung and for codes the catalog does not hold.
constexpr const Rung* rungOfCode(RungCode code) {
    for (const Rung& rung : kRungs) {
        if (rung.code == code) return &rung;
    }
    return nullptr;
}

// The waveforms a station receives on its robust rungs, one bit per Waveform (a Connect's waveform
// mask, wire.md): every non-OFDM rung's waveform, so the mask follows the catalog.
constexpr std::uint8_t robustWaveformMask() {
    unsigned mask = 0;
    for (const Rung& rung : kRungs)
        if (rung.waveform != Waveform::Ofdm) mask |= 1U << static_cast<unsigned>(rung.waveform);
    return static_cast<std::uint8_t>(mask);
}

// Information bits per modulation symbol: the rung's raw-rate factor (times symbols per second
// and carriers it is the rung's ceiling).
constexpr double infoBitsPerSymbol(const Rung& rung) {
    return bitsPerSymbol(rung.modulation) * rung.rate.value();
}

}  // namespace ultra
