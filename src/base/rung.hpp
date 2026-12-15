#pragma once

// The rung catalog: every rung a session can run, by its physical parameters only - waveform,
// modulation and code rate. A rung's code is what the air carries (5 bits, wire);
// thresholds, anchors and measured operating points are rate's, never here.

#include <array>
#include <cstddef>
#include <cstdint>

namespace ultra {

enum class Waveform : std::uint8_t { Fsk16, Dpsk, Ofdm };

// Every modulation a frame uses. Dbpsk carries the robust waveform's control frames (the Connect)
// and is no data rung. Spread is the spread robust modem's (MSK-DSSS: BPSK bits over MSK chips,
// phy/spread.hpp), a candidate no rung carries.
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

// Codes are grouped by waveform, slowest first within one.
inline constexpr std::array<Rung, 13> kRungs = {{
    {{1}, Waveform::Fsk16, Modulation::Fsk16, {1, 4}},
    {{2}, Waveform::Fsk16, Modulation::Fsk16, {1, 2}},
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

// Information bits per modulation symbol: the rung's raw-rate factor (times symbols per second
// and carriers it is the rung's ceiling).
constexpr double infoBitsPerSymbol(const Rung& rung) {
    return bitsPerSymbol(rung.modulation) * rung.rate.value();
}

}  // namespace ultra
