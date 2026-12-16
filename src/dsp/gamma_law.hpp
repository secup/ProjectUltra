#pragma once

// The Gamma(shape, 1) law: the sum of `shape` unit exponentials, the energy of `shape` independent
// complex Gaussian samples of unit variance. A detector that sums noise energies sets its
// threshold from its tail (rx's ACK sync, phy's spread paths).

#include <cstddef>

namespace ultra::dsp {

// P(Gamma(shape, 1) > t) = e^-t sum_{i < shape} t^i / i! (shape >= 1).
double gammaTail(std::size_t shape, double t);

// The t that Gamma(shape, 1) exceeds with probability `tail` (0 < tail < 1).
double gammaTailQuantile(std::size_t shape, double tail);

}  // namespace ultra::dsp
