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

inline constexpr std::array<RungCurve, 10> kNarrowOfdmCarrierCurves = {{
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

// The curves below are not fitted on the source's own reading yet: each is the target's own, moved
// by the mean difference of the two readings, so its width is the target's.
inline constexpr std::array<CarriedCurve, 2> kNarrowInformationCurves = {{
    {RungCode{1}, RungCode{2}, {0.430, 0.033}},
    {RungCode{2}, RungCode{1}, {0.217, 0.023}},
}};

inline constexpr std::array<CarriedCurve, 20> kNarrowCarrierCurves = {{
    {RungCode{4}, RungCode{1}, {-7.72, 0.64}},  {RungCode{4}, RungCode{2}, {-4.28, 0.90}},
    {RungCode{5}, RungCode{1}, {-7.71, 0.64}},  {RungCode{5}, RungCode{2}, {-4.27, 0.90}},
    {RungCode{6}, RungCode{1}, {-7.89, 0.64}},  {RungCode{6}, RungCode{2}, {-4.45, 0.90}},
    {RungCode{7}, RungCode{1}, {-7.58, 0.64}},  {RungCode{7}, RungCode{2}, {-4.14, 0.90}},
    {RungCode{8}, RungCode{1}, {-8.03, 0.64}},  {RungCode{8}, RungCode{2}, {-4.59, 0.90}},
    {RungCode{9}, RungCode{1}, {-8.38, 0.64}},  {RungCode{9}, RungCode{2}, {-4.94, 0.90}},
    {RungCode{10}, RungCode{1}, {-8.36, 0.64}}, {RungCode{10}, RungCode{2}, {-4.92, 0.90}},
    {RungCode{11}, RungCode{1}, {-8.58, 0.64}}, {RungCode{11}, RungCode{2}, {-5.14, 0.90}},
    {RungCode{12}, RungCode{1}, {-8.64, 0.64}}, {RungCode{12}, RungCode{2}, {-5.20, 0.90}},
    {RungCode{13}, RungCode{1}, {-8.58, 0.64}}, {RungCode{13}, RungCode{2}, {-5.14, 0.90}},
}};

inline constexpr std::array<RungCurve, 12> kNarrowChirpCurves = {{
    {RungCode{1}, {-16.41, 0.64}},
    {RungCode{2}, {-12.97, 0.90}},
    {RungCode{4}, {-6.76, 2.22}},
    {RungCode{5}, {-2.12, 2.12}},
    {RungCode{6}, {0.84, 2.11}},
    {RungCode{7}, {2.71, 2.07}},
    {RungCode{8}, {5.33, 2.14}},
    {RungCode{9}, {8.15, 2.09}},
    {RungCode{10}, {10.02, 2.19}},
    {RungCode{11}, {12.89, 2.18}},
    {RungCode{12}, {15.13, 2.26}},
    {RungCode{13}, {18.52, 2.47}},
}};

}  // namespace ultra::rate
