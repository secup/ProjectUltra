#pragma once

// A portable random generator: xoshiro256** (Blackman and Vigna) seeded through base's
// splitmix64Next.
// Standard library distributions differ between implementations, so a seed would name a
// different channel on each platform; these draws are the same everywhere.

#include <array>
#include <complex>
#include <cstdint>
#include <string_view>

namespace ultra::sim {

class Random {
   public:
    explicit Random(std::uint64_t seed);

    // An independent stream named within this one. The same seed and name give the same stream,
    // whatever this stream has drawn, so adding a stream never shifts another.
    Random child(std::string_view name) const;

    std::uint64_t next();
    double uniform();                        // [0, 1), 53 random bits
    double gaussian();                       // zero mean, unit variance
    std::complex<double> complexGaussian();  // zero mean, unit power: each part variance 1/2

   private:
    std::uint64_t seed_;
    std::array<std::uint64_t, 4> state_;
    bool has_spare_ = false;
    double spare_ = 0.0;
};

}  // namespace ultra::sim
