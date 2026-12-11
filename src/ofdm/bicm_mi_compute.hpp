#pragma once
// BICM mutual information of the coherent OFDM constellations, computed from the transmitter's own
// points and labels (ofdm_constellation::mapBits). Shared by the table generator
// (tools/gen_bicm_mi.cpp -> bicm_mi_table.hpp) and CTest BicmMiTable, which re-derives the table.
//   I(snr) = 1 - (1/m) (1/M) sum_s E_n[ sum_i log2( sum_x p(y|x) / sum_{x: b_i(x)=b_i(s)} p(y|x) ) ]
//   y = s + n, n ~ CN(0, N0), N0 = 1/snr (unit-energy constellations), p(y|x) ~ exp(-|y-x|^2/N0)
// The noise expectation is a product Gauss-Hermite rule; the likelihoods are exact (log-sum-exp).
#include <cmath>
#include <complex>
#include <vector>
#include "constellation_map.hpp"

namespace ultra {
namespace bicm_mi_compute {

// Gauss-Hermite nodes/weights for weight exp(-x^2): Newton iteration on the recurrence of the
// normalized Hermite polynomials from asymptotic initial guesses (not the Golub-Welsch eigenvalue
// method).
inline void gaussHermite(int n, std::vector<double>& x, std::vector<double>& w) {
    x.assign(n, 0.0);
    w.assign(n, 0.0);
    const double pim4 = 0.7511255444649425;  // pi^-1/4
    const int m = (n + 1) / 2;
    double z = 0.0, pp = 0.0;
    for (int i = 0; i < m; ++i) {
        if (i == 0) z = std::sqrt(2.0 * n + 1.0) - 1.85575 * std::pow(2.0 * n + 1.0, -0.16667);
        else if (i == 1) z -= 1.14 * std::pow(static_cast<double>(n), 0.426) / z;
        else if (i == 2) z = 1.86 * z - 0.86 * x[0];
        else if (i == 3) z = 1.91 * z - 0.91 * x[1];
        else z = 2.0 * z - x[i - 2];
        for (int its = 0; its < 100; ++its) {
            double p1 = pim4, p2 = 0.0;
            for (int j = 0; j < n; ++j) {
                const double p3 = p2;
                p2 = p1;
                p1 = z * std::sqrt(2.0 / (j + 1)) * p2 - std::sqrt(static_cast<double>(j) / (j + 1)) * p3;
            }
            pp = std::sqrt(2.0 * n) * p2;
            const double z1 = z;
            z = z1 - p1 / pp;
            if (std::fabs(z - z1) <= 1e-14) break;
        }
        x[i] = z;
        x[n - 1 - i] = -z;
        w[i] = 2.0 / (pp * pp);
        w[n - 1 - i] = w[i];
    }
}

struct Constellation {
    const char* name;
    int bits;
    std::vector<std::complex<double>> points;  // index = bit label
};

inline Constellation build(Modulation mod, const char* name, int bits) {
    Constellation c{name, bits, {}};
    for (uint32_t b = 0; b < (1u << bits); ++b) {
        const Complex p = ofdm_constellation::mapBits(b, mod);
        c.points.emplace_back(p.real(), p.imag());
    }
    return c;
}

inline double miPerBit(const Constellation& c, double snr_db, int nodes) {
    std::vector<double> gx, gw;
    gaussHermite(nodes, gx, gw);
    const double n0 = std::pow(10.0, -snr_db / 10.0);
    const double sigma = std::sqrt(n0 / 2.0);  // per-axis noise std
    const int M = static_cast<int>(c.points.size());
    const int m = c.bits;
    std::vector<double> metric(M);
    double loss = 0.0;  // E[ sum_i log2(...) ] averaged over symbols
    for (int s = 0; s < M; ++s) {
        double sym_loss = 0.0;
        for (int a = 0; a < nodes; ++a) {
            for (int b = 0; b < nodes; ++b) {
                const double wt = gw[a] * gw[b] / 3.14159265358979323846;  // (1/sqrt(pi))^2 per product node
                const std::complex<double> y =
                    c.points[s] + std::complex<double>(std::sqrt(2.0) * sigma * gx[a],
                                                       std::sqrt(2.0) * sigma * gx[b]);
                double mx = -1e300;
                for (int x = 0; x < M; ++x) {
                    metric[x] = -std::norm(y - c.points[x]) / n0;
                    if (metric[x] > mx) mx = metric[x];
                }
                double all = 0.0;
                for (int x = 0; x < M; ++x) all += std::exp(metric[x] - mx);
                double bits_term = 0.0;
                for (int i = 0; i < m; ++i) {
                    const int bit = (s >> i) & 1;
                    double same = 0.0;
                    for (int x = 0; x < M; ++x) {
                        if (((x >> i) & 1) == bit) same += std::exp(metric[x] - mx);
                    }
                    bits_term += std::log2(all / same);
                }
                sym_loss += wt * bits_term;
            }
        }
        loss += sym_loss / M;
    }
    const double mi = 1.0 - loss / m;
    return std::fmin(1.0, std::fmax(0.0, mi));
}


}  // namespace bicm_mi_compute
}  // namespace ultra
