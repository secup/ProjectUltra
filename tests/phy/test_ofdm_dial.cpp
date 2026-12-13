#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "ofdm_sent.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

using test::kLead;
using test::meanDb;
using test::send;
using test::Sent;
using test::sentCell;
using test::tablesFor;
using test::worstDb;

// Per carrier, over the interior symbols of `frames` noiseless frames through a flat path at a
// dial offset (read at that CFO, the window at the CP's centre): the mean |read - f sent|^2 /
// |f sent|^2, f the carrier's own least-squares factor (a fixed gain and phase is the channel's,
// which the estimate takes).
std::vector<double> dialError(const OfdmGeometry& g, double dial_hz, int frames) {
    const OfdmTables tables = tablesFor(g, Modulation::Qam16);
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    OfdmFrontEnd front_end(g);
    std::vector<double> error(g.carriers, 0.0);
    for (int seed = 1; seed <= frames; ++seed) {
        const Sent sent = send(tables, static_cast<std::uint64_t>(seed));
        const sim::PathConfig path{.gain = 1.0, .fading = {}, .dial_offset_hz = dial_hz};
        const test::Received received = test::throughChannel(
            sent.audio, path, 0.0, sim::Random(static_cast<std::uint64_t>(seed)));
        OfdmCells cells;
        front_end.read({.first = static_cast<double>(kLead) + received.delay,
                        .stride = static_cast<double>(symbolSamples(g)),
                        .cfo_hz = dial_hz,
                        .backoff = static_cast<double>(g.cp_samples) / 2.0},
                       received.analytic, symbols, cells);
        for (std::size_t c = 0; c < g.carriers; ++c) {
            std::complex<double> cross = 0.0;
            double power = 0.0;
            for (std::size_t s = 1; s + 1 < symbols; ++s) {
                const std::complex<double> x(sentCell(tables, sent.air, s, c));
                cross += std::complex<double>(cells.at(s, c)) * std::conj(x);
                power += std::norm(x);
            }
            const std::complex<double> f = cross / power;
            double e = 0.0;
            for (std::size_t s = 1; s + 1 < symbols; ++s) {
                const std::complex<double> x(sentCell(tables, sent.air, s, c));
                e += std::norm(std::complex<double>(cells.at(s, c)) - f * x) / std::norm(f * x);
            }
            error[c] += e / static_cast<double>((symbols - 2) * static_cast<std::size_t>(frames));
        }
    }
    return error;
}

}  // namespace

// A dial offset moves the band against 0 Hz in the receiver's real audio, so the read's error at
// a dial is the analytic filter's image and the audio's own fold across DC (every carrier's
// sidelobes below 0 Hz come back mirrored; a sharper analytic filter does not take them away:
// docs/design/phy.md, the image). Pinned at the measured levels, 8 frames, the window at the
// CP's centre:
// - wideband, a dial of 0 to +100 Hz: every carrier within 1.5 dB of its error at 0 Hz (measured
//   at most 1.0 dB);
// - wideband, -50 Hz: mean under -35 dB, the lowest carrier under -22 dB (-37.3 / -24.5);
// - wideband, -100 Hz (the band's lowest carrier at 41 Hz): mean under -26 dB, the lowest
//   carrier under -12 dB, the band's upper half under -37 dB (-28.3 / -14.5 / -39.6);
// - 500 Hz, far from DC, every dial: every carrier under -62 dB (worst -65.0).
ULTRA_TEST(aDialsImageAndFoldAreBounded) {
    const std::vector<double> wide_zero = dialError(kWideOfdm, 0.0, 8);
    for (const double dial : {7.3, 50.0, 100.0}) {
        const std::vector<double> wide = dialError(kWideOfdm, dial, 8);
        for (std::size_t c = 0; c < wide.size(); ++c)
            CHECK(wide[c] < wide_zero[c] * powerRatioFromDb(1.5));
    }
    const std::vector<double> minus_50 = dialError(kWideOfdm, -50.0, 8);
    CHECK(meanDb(minus_50) < -35.0 && worstDb(minus_50) < -22.0);
    const std::vector<double> minus_100 = dialError(kWideOfdm, -100.0, 8);
    CHECK(meanDb(minus_100) < -26.0 && worstDb(minus_100) < -12.0);
    CHECK(worstDb({minus_100.begin() + static_cast<std::ptrdiff_t>(minus_100.size() / 2),
                   minus_100.end()}) < -37.0);
    for (const double dial : {-100.0, -50.0, 0.0, 7.3, 50.0, 100.0})
        CHECK(worstDb(dialError(kNarrowOfdm, dial, 8)) < -62.0);
}

}  // namespace ultra::phy
