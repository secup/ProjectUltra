#pragma once

// rate's tables on the 500 Hz band (decode_odds.hpp says what each holds), from robust_fer and
// ofdm_fer frames behind a 1250-1750 Hz IF filter: 60 a point, channel SNR -16 to 22 dB by 2,
// seeds 26400001-60, the four channels pooled alike (docs/design/rate.md, The 500 Hz tables). A
// 500 Hz channel fades whole, so a frame's carrier SNR says less of its decode than wideband's:
// the OFDM curves are half as wide again. No DQPSK rung.

#include <array>

#include "rate/decode_odds.hpp"

namespace ultra::rate {

inline constexpr std::array<RobustCurves, 2> kNarrowRobustCurves = {{
    {{1}, {0.217, 0.023}, {0.48, 0.64}},  // spread R3/14
    {{2}, {0.430, 0.033}, {3.92, 0.90}},  // spread R3/7
}};

inline constexpr std::array<OfdmCarrierCurve, 10> kNarrowOfdmCarrierCurves = {{
    {RungCode{4}, {-0.93, 2.22}},
    {RungCode{5}, {3.19, 2.12}},
    {RungCode{6}, {5.34, 2.11}},
    {RungCode{7}, {7.96, 2.07}},
    {RungCode{8}, {9.16, 2.14}},
    {RungCode{9}, {11.27, 2.09}},
    {RungCode{10}, {12.44, 2.19}},
    {RungCode{11}, {14.14, 2.18}},
    {RungCode{12}, {15.69, 2.26}},
    {RungCode{13}, {18.25, 2.47}},
}};

inline constexpr std::array<CarrierShift, 10> kNarrowCarrierShiftDb = {{
    {ofdmScale(4), kSpreadScale, 8.20},
    {ofdmScale(5), kSpreadScale, 8.19},
    {ofdmScale(6), kSpreadScale, 8.37},
    {ofdmScale(7), kSpreadScale, 8.06},
    {ofdmScale(8), kSpreadScale, 8.51},
    {ofdmScale(9), kSpreadScale, 8.86},
    {ofdmScale(10), kSpreadScale, 8.84},
    {ofdmScale(11), kSpreadScale, 9.06},
    {ofdmScale(12), kSpreadScale, 9.12},
    {ofdmScale(13), kSpreadScale, 9.06},
}};

inline constexpr std::array<ChirpShift, 11> kNarrowChirpShiftDb = {{
    {kSpreadScale, 16.89},
    {ofdmScale(4), 5.83},
    {ofdmScale(5), 5.31},
    {ofdmScale(6), 4.50},
    {ofdmScale(7), 5.25},
    {ofdmScale(8), 3.83},
    {ofdmScale(9), 3.12},
    {ofdmScale(10), 2.42},
    {ofdmScale(11), 1.25},
    {ofdmScale(12), 0.56},
    {ofdmScale(13), -0.27},
}};

}  // namespace ultra::rate
