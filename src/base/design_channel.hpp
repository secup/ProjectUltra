#pragma once

// The design channels (ITU-R F.1487): spec constants, not a model's. sim models them, phy sizes
// the CP for the longest, and tx's clip rule reads them; none of the three owns the numbers.

namespace ultra {

// Two paths of equal mean power, the second delay_s later, each with a Doppler frequency spread
// of spread_hz.
struct ItuChannel {
    double delay_s;
    double spread_hz;
};

inline constexpr ItuChannel kItuGood{.delay_s = 0.0005, .spread_hz = 0.1};
inline constexpr ItuChannel kItuModerate{.delay_s = 0.001, .spread_hz = 0.5};
inline constexpr ItuChannel kItuPoor{.delay_s = 0.002, .spread_hz = 1.0};

}  // namespace ultra
