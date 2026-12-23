#include "rate/first_burst.hpp"

#include <array>

#include "rate/connect_pick.hpp"

namespace ultra::rate {

namespace {

// The normal distribution's 5-point Gauss-Hermite rule: exact for polynomials to degree 9.
struct Node {
    double sigmas;
    double weight;
};
constexpr std::array<Node, 5> kNormal = {{{-2.8569700138728056, 0.011257411327720691},
                                          {-1.3556261799742659, 0.22207592200561266},
                                          {0.0, 0.53333333333333333},
                                          {1.3556261799742659, 0.22207592200561266},
                                          {2.8569700138728056, 0.011257411327720691}}};

}  // namespace

std::optional<double> firstBurstOdds(Band band, double signature_chirp_snr_db, RungCode rung) {
    double mean = 0.0;
    for (const Node& node : kNormal) {
        const std::optional<double> odds =
            connectOdds(band, signature_chirp_snr_db + node.sigmas * kReadingSpreadDb, rung);
        if (!odds) return std::nullopt;
        mean += node.weight * *odds;
    }
    return mean;
}

std::optional<RungCode> firstBurstCap(Band band, double signature_chirp_snr_db,
                                      const FirstBurstTimes& times) {
    if (times.setup <= 0 || times.member <= 0 || times.failed <= 0) return std::nullopt;
    std::optional<RungCode> cap;
    for (const Rung& rung : kRungs) {
        if (!isOfdm(rung.code)) continue;
        const std::optional<double> odds = firstBurstOdds(band, signature_chirp_snr_db, rung.code);
        const SampleTime saved = cap ? times.member : times.setup;
        if (!odds ||
            (1.0 - *odds) * static_cast<double>(times.failed) >= static_cast<double>(saved))
            break;
        cap = rung.code;
    }
    return cap;
}

}  // namespace ultra::rate
