#pragma once

// The rung catalog: every rung a session can run, by its physical parameters only - waveform,
// modulation and code rate. A rung's code is what the air carries (5 bits, wire);
// thresholds, anchors and measured operating points are rate's, never here.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "base/band.hpp"

namespace ultra {

// The CONNECT mask uses these bit positions on the air. Bit zero is retired.
enum class Waveform : std::uint8_t { Dpsk = 1, Ofdm = 2, Spread = 3 };
inline constexpr std::size_t kWaveformMaskBits = static_cast<std::size_t>(Waveform::Spread) + 1;

// Spread carries call control and the first two data rungs. DQPSK carries rung three.
enum class Modulation : std::uint8_t { Dqpsk, Qpsk, Psk8, Qam16, Qam32, Qam64, Spread };

// Coded bits each modulation symbol carries (per carrier for the multi-carrier waveforms).
constexpr int bitsPerSymbol(Modulation modulation) {
    switch (modulation) {
        case Modulation::Qam16:
            return 4;
        case Modulation::Dqpsk:
        case Modulation::Qpsk:
            return 2;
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

// Whether a rung is OFDM; every other catalog rung is robust (spread and DQPSK). A code the
// catalog does not hold, kNoRung included, is neither.
constexpr bool isOfdm(const Rung& rung) {
    return rung.waveform == Waveform::Ofdm;
}
constexpr bool isOfdm(RungCode code) {
    const Rung* rung = rungOfCode(code);
    return rung != nullptr && isOfdm(*rung);
}
constexpr bool isRobust(RungCode code) {
    const Rung* rung = rungOfCode(code);
    return rung != nullptr && !isOfdm(*rung);
}

namespace detail {
template <bool kOfdm>
constexpr auto rungCodes() {
    constexpr auto kCount =
        std::ranges::count_if(kRungs, [](const Rung& rung) { return isOfdm(rung) == kOfdm; });
    std::array<RungCode, static_cast<std::size_t>(kCount)> codes{};
    std::size_t i = 0;
    for (const Rung& rung : kRungs)
        if (isOfdm(rung) == kOfdm) codes[i++] = rung.code;
    return codes;
}
}  // namespace detail

// The OFDM rungs' codes in catalog order, slowest first, and the robust rungs'. A table kept per
// OFDM rung (tx's powers, rate's anchors, a member's information per rung) is in kOfdmRungCodes'
// order, indexed by ofdmRungIndex.
inline constexpr auto kOfdmRungCodes = detail::rungCodes<true>();
inline constexpr auto kRobustRungCodes = detail::rungCodes<false>();

// Whether a call on `band` may run a rung: every one wideband; at 500 Hz not DQPSK's, whose
// carriers span 2 kHz (phy::robustModems holds the band's modems).
constexpr bool carries(Band band, const Rung& rung) {
    return band == Band::Wide || rung.waveform != Waveform::Dpsk;
}
constexpr bool carries(Band band, RungCode code) {
    const Rung* rung = rungOfCode(code);
    return rung != nullptr && carries(band, *rung);
}
// Whether `code` is a rung of the catalog that `band` has no modem for: a frame naming it on such a
// call is none of the call's.
constexpr bool lacks(Band band, RungCode code) {
    return rungOfCode(code) != nullptr && !carries(band, code);
}

// A band's robust rungs, slowest first; the last is the one an OFDM call crosses down to. Any rung
// a band lacks is the fastest of them.
constexpr std::span<const RungCode> robustRungsOf(Band band) {
    std::size_t held = 0;
    while (held < kRobustRungCodes.size() && carries(band, kRobustRungCodes[held]))
        ++held;
    return std::span(kRobustRungCodes).first(held);
}

// The next slower rung `band` carries; none below its slowest.
constexpr std::optional<RungCode> rungBelow(Band band, RungCode code) {
    std::optional<RungCode> below;
    for (const Rung& rung : kRungs)
        if (rung.code.value < code.value && carries(band, rung)) below = rung.code;
    return below;
}

// A code's index in kOfdmRungCodes; nullopt for any code that is not an OFDM rung.
constexpr std::optional<std::size_t> ofdmRungIndex(RungCode code) {
    for (std::size_t i = 0; i < kOfdmRungCodes.size(); ++i)
        if (kOfdmRungCodes[i] == code) return i;
    return std::nullopt;
}

// The waveforms of `codes`' rungs, one bit per Waveform (a Connect's waveform mask, wire.md).
constexpr std::uint8_t waveformMaskOf(std::span<const RungCode> codes) {
    unsigned mask = 0;
    for (const RungCode code : codes)
        mask |= 1U << static_cast<unsigned>(rungOfCode(code)->waveform);
    return static_cast<std::uint8_t>(mask);
}

// The waveforms a wideband station receives on its robust rungs, and those a station receives on
// every rung `band` carries (a Connect's: a call has no type, it crosses to OFDM). Both follow the
// catalog.
constexpr std::uint8_t robustWaveformMask() {
    return waveformMaskOf(kRobustRungCodes);
}
constexpr std::uint8_t catalogWaveformMask(Band band) {
    return static_cast<std::uint8_t>(waveformMaskOf(robustRungsOf(band)) |
                                     waveformMaskOf(kOfdmRungCodes));
}

// Whether `mask` (a Connect's) holds `code`'s waveform: false for a code outside the catalog.
constexpr bool maskHolds(std::uint8_t mask, RungCode code) {
    const Rung* rung = rungOfCode(code);
    return rung != nullptr && ((mask >> static_cast<unsigned>(rung->waveform)) & 1U) != 0;
}

// The most robust rung whose waveform `mask` holds; nullopt when it holds none.
constexpr std::optional<RungCode> mostRobustHeld(std::uint8_t mask) {
    for (const Rung& rung : kRungs)
        if (maskHolds(mask, rung.code)) return rung.code;
    return std::nullopt;
}

// Information bits per modulation symbol: the rung's raw-rate factor (times symbols per second
// and carriers it is the rung's ceiling).
constexpr double infoBitsPerSymbol(const Rung& rung) {
    return bitsPerSymbol(rung.modulation) * rung.rate.value();
}

}  // namespace ultra
