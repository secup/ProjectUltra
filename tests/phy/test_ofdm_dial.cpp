#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "ofdm_sent.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

using test::allFinite;
using test::kLead;
using test::meanDb;
using test::send;
using test::Sent;
using test::sentCell;
using test::tablesFor;
using test::worstDb;

constexpr double kTwoPi = 2.0 * std::numbers::pi;
// The receiver's analytic filter (sim::Receiver's chain, tests/phy/channel.hpp), and a sharper one
// to see whether its transition matters.
constexpr dsp::AnalyticDesign kRxAnalytic = test::kAnalytic;
constexpr dsp::AnalyticDesign kSharpAnalytic{.transition_hz = 20.0, .stopband_db = 60.0};

// The analytic signal by FFT over the whole (padded) block: the spectrum above 0 Hz doubled,
// below 0 Hz removed, no delay; the reference a finite filter approximates.
std::vector<dsp::Complex> idealAnalytic(std::span<const float> x) {
    const std::size_t n = x.size();
    std::vector<dsp::Complex> spectrum(n);
    for (std::size_t i = 0; i < n; ++i)
        spectrum[i] = dsp::Complex(x[i], 0.0F);
    const dsp::Fft fft(n);
    fft.forward(spectrum);
    for (std::size_t k = 1; k < n; ++k) {
        if (2 * k < n) spectrum[k] *= 2.0F;
        if (2 * k > n) spectrum[k] = {};
    }
    fft.inverse(spectrum);
    return spectrum;
}

// How the receiver's analytic signal is made from the shifted complex frame z: A takes z itself
// (no real audio: nothing folds, no filter), B the real part through the ideal analytic signal
// (the real projection and its fold alone), C the real part through the receiver's filter (the
// path the receiver has), D through a filter of a 20 Hz transition.
enum class Arm : std::uint8_t { Complex, Ideal, Receiver, Sharp };
// The transmitter's analytic signal: its filter, or the ideal one (no boundary tails).
enum class Tx : std::uint8_t { Filter, Ideal };

struct Made {
    std::vector<dsp::Complex> analytic;
    double delay;  // samples from a sent sample to its place in `analytic`
};

Made receive(const std::vector<float>& audio, double dial_hz, Tx tx, Arm arm) {
    Made made{.analytic = {}, .delay = 0.0};
    std::vector<dsp::Complex> sent(audio.size());
    if (tx == Tx::Filter) {
        dsp::AnalyticFilter filter(kRxAnalytic, kSampleRateHz);
        filter.process(audio, sent);
        made.delay += static_cast<double>(filter.delaySamples());
    } else {
        sent = idealAnalytic(audio);
    }
    std::vector<float> real(audio.size());
    for (std::size_t n = 0; n < sent.size(); ++n) {
        const double turns = std::fmod(dial_hz * static_cast<double>(n) / kSampleRateHz, 1.0);
        const std::complex<double> z =
            std::complex<double>(sent[n]) * std::polar(1.0, kTwoPi * turns);
        sent[n] = dsp::Complex(z);
        real[n] = static_cast<float>(z.real());
    }
    if (arm == Arm::Complex) {
        made.analytic = std::move(sent);
    } else if (arm == Arm::Ideal) {
        made.analytic = idealAnalytic(real);
    } else {
        dsp::AnalyticFilter filter(arm == Arm::Sharp ? kSharpAnalytic : kRxAnalytic, kSampleRateHz);
        made.analytic.resize(real.size());
        filter.process(real, made.analytic);
        made.delay += static_cast<double>(filter.delaySamples());
    }
    return made;
}

// Every sample the longest arm delays a frame by (two filters' delays, the sharp one's the
// longest), past kLead, rounded up to a multiple of 4096 so the ideal arm's FFT factors well.
std::size_t tailFor(std::size_t frame_samples) {
    const std::size_t delays = dsp::AnalyticFilter(kRxAnalytic, kSampleRateHz).delaySamples() +
                               dsp::AnalyticFilter(kSharpAnalytic, kSampleRateHz).delaySamples();
    const std::size_t total = kLead + frame_samples + kLead + delays;
    return kLead + delays + (4096 - total % 4096) % 4096;
}

// One carrier's error over the frame's interior symbols: |read - f sent|^2 / |f sent|^2, f its
// least-squares factor (a fixed gain and phase is the channel's, which the estimate takes); NaN
// when a symbol is unheard or the factor is not positive and finite, so the caller's finiteness
// check fails rather than a summary skipping it.
double carrierError(const OfdmTables& tables, const Sent& sent, const OfdmCells& cells,
                    std::size_t c) {
    const std::size_t symbols = cells.symbols();
    std::complex<double> cross = 0.0;
    double power = 0.0;
    for (std::size_t s = 1; s + 1 < symbols; ++s) {
        if (cells.heard[s] == 0) return std::numeric_limits<double>::quiet_NaN();
        const std::complex<double> x(sentCell(tables, sent.air, s, c));
        cross += std::complex<double>(cells.at(s, c)) * std::conj(x);
        power += std::norm(x);
    }
    const std::complex<double> f = cross / power;
    if (!(std::norm(f) > 0.0) || !std::isfinite(std::norm(f)))
        return std::numeric_limits<double>::quiet_NaN();
    double e = 0.0;
    for (std::size_t s = 1; s + 1 < symbols; ++s) {
        const std::complex<double> x(sentCell(tables, sent.air, s, c));
        e += std::norm(std::complex<double>(cells.at(s, c)) - f * x) / std::norm(f * x);
    }
    return e / static_cast<double>(symbols - 2);
}

// Per carrier, the mean error over `frames` noiseless 16QAM frames at a dial offset, read at that
// CFO with the window at the CP's centre.
std::vector<double> dialError(const OfdmGeometry& g, double dial_hz, int frames, Tx tx = Tx::Filter,
                              Arm arm = Arm::Receiver) {
    const OfdmTables tables = tablesFor(g, Modulation::Qam16);
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    OfdmFrontEnd front_end(g);
    std::vector<double> error(g.carriers, 0.0);
    for (int seed = 1; seed <= frames; ++seed) {
        const Sent sent =
            send(tables, static_cast<std::uint64_t>(seed), tailFor(symbols * symbolSamples(g)));
        const Made made = receive(sent.audio, dial_hz, tx, arm);
        OfdmCells cells;
        front_end.read({.first = static_cast<double>(kLead) + made.delay,
                        .stride = static_cast<double>(symbolSamples(g)),
                        .cfo_hz = dial_hz,
                        .backoff = static_cast<double>(g.cp_samples) / 2.0},
                       made.analytic, symbols, cells);
        for (std::size_t c = 0; c < g.carriers; ++c)
            error[c] += carrierError(tables, sent, cells, c) / static_cast<double>(frames);
    }
    return error;
}

}  // namespace

namespace {

// A steady tone through the receiver's analytic filter: the real audio cos(2 pi f n / fs) for 2 s,
// the output fitted jointly to a e^(j w n) + b e^(-j w n) over its steady part (the filter's
// transients dropped): |b| / |a|, its image against the wanted tone, and the same ratio from the
// filter's taps, |H(-f)| / |H(f)|.
struct Image {
    double measured;
    double taps;
};

Image toneImage(const dsp::AnalyticDesign& design, double f_hz) {
    const auto samples = static_cast<std::size_t>(2.0 * kSampleRateHz);
    std::vector<float> audio(samples);
    const double w = kTwoPi * f_hz / kSampleRateHz;
    for (std::size_t n = 0; n < samples; ++n)
        audio[n] = static_cast<float>(std::cos(w * static_cast<double>(n)));
    dsp::AnalyticFilter filter(design, kSampleRateHz);
    std::vector<dsp::Complex> out(samples);
    filter.process(audio, out);
    // Normal equations of the joint fit: |u|^2 = |v|^2 = 1, u = e^(j w n), v = e^(-j w n).
    std::complex<double> uv = 0.0;
    std::complex<double> uy = 0.0;
    std::complex<double> vy = 0.0;
    double count = 0.0;
    for (std::size_t n = 2 * filter.delaySamples(); n < samples; ++n) {
        const double phase = w * static_cast<double>(n);
        const std::complex<double> u = std::polar(1.0, phase);
        const std::complex<double> y(out[n]);
        uv += std::conj(u) * std::conj(u);
        uy += std::conj(u) * y;
        vy += u * y;
        count += 1.0;
    }
    const std::complex<double> det = count * count - uv * std::conj(uv);
    const std::complex<double> a = (count * uy - uv * vy) / det;
    const std::complex<double> b = (count * vy - std::conj(uv) * uy) / det;
    const std::vector<dsp::Complex> taps = dsp::analyticTaps(design, kSampleRateHz);
    std::complex<double> plus = 0.0;
    std::complex<double> minus = 0.0;
    for (std::size_t k = 0; k < taps.size(); ++k) {
        const double phase = w * static_cast<double>(k);
        plus += std::complex<double>(taps[k]) * std::polar(1.0, -phase);
        minus += std::complex<double>(taps[k]) * std::polar(1.0, phase);
    }
    return {.measured = std::abs(b) / std::abs(a), .taps = std::abs(minus) / std::abs(plus)};
}

}  // namespace

// The receiver's analytic filter alone, on steady tones where the band's edges sit at a dial of
// -100 to +100 Hz (wideband 40.625, 90.625, 140.625 and 240.625 Hz, the top at 3006.25; 500 Hz
// 1165.625 and 1834.375): each tone's image is the one its taps give (within 1 % of the ratio,
// so the filter runs as designed), and at 100 Hz and above, where the design promises it, under
// -60 dB. Below 100 Hz the taps' own ratio is all there is (measured -37 dB at 90.6 Hz, -16 dB at
// 40.6). Not a test of a frame: a periodic OFDM window at 0 Hz CFO can put an image exactly on
// the orthogonal bins below 0 Hz, where no frame reads it.
ULTRA_TEST(theReceiversImageOfASteadyToneIsItsTaps) {
    for (const double f : {40.625, 90.625, 140.625, 240.625, 1165.625, 1834.375, 3006.25}) {
        const Image image = toneImage(kRxAnalytic, f);
        std::printf("tone %.3f Hz: image %.1f dB, from the taps %.1f dB\n", f,
                    20.0 * std::log10(image.measured), 20.0 * std::log10(image.taps));
        CHECK(std::abs(image.measured / image.taps - 1.0) < 0.01);
        if (f >= kRxAnalytic.transition_hz)
            CHECK(image.measured < std::pow(10.0, -kRxAnalytic.stopband_db / 20.0));
    }
}

namespace {

// Each carrier's error at a dial against the zero dial's, in dB (positive: worse).
std::vector<double> riseDb(const std::vector<double>& error, const std::vector<double>& zero) {
    std::vector<double> rise(error.size());
    for (std::size_t c = 0; c < error.size(); ++c)
        rise[c] = 10.0 * std::log10(error[c] / zero[c]);
    return rise;
}

double maxAbs(const std::vector<double>& values) {
    double worst = 0.0;
    for (const double v : values)
        worst = std::max(worst, std::abs(v));
    return worst;
}

// The 30 wideband carriers above 1500 Hz (k = +1 to +30: index 29 on, since the 29 below come
// first), far from 0 Hz at every dial.
std::vector<double> upperHalf(const std::vector<double>& error) {
    return {error.begin() + 29, error.end()};
}

}  // namespace

// The receiver's error at a dial, through its own two-filter path, 8 frames, the window at the
// CP's centre. The limits are regression margins over the measured levels (docs/design/phy.md,
// the image, has them as SNR losses), not acceptance thresholds:
// - at 0 Hz, wideband: mean under -38 dB, the lowest carrier under -27, the upper half under -44
//   (measured -39.8 / -28.7 / -45.5): the transmitted audio's own fold (its symbols' spectrum
//   below 0 Hz, mirrored in a real signal), which no receiver takes away;
// - wideband, a dial of +7.3 to +100 Hz: every carrier within 1.5 dB of its error at 0 Hz
//   (measured at most 1.0 dB), so the band moving up costs nothing;
// - wideband, -50 Hz: mean under -35 dB, the lowest carrier under -22 dB (-37.3 / -24.2);
// - wideband, -100 Hz (the lowest carrier's centre at 40.625 Hz): mean under -26 dB, the lowest
//   carrier under -12 dB, the upper half under -37 dB (-28.9 / -14.8 / -39.5);
// - 500 Hz, far from 0 Hz, every dial: every carrier under -62 dB (worst -63.4, at -100 Hz).
// Every scored symbol is heard and every carrier's error finite.
ULTRA_TEST(aDialsErrorIsBounded) {
    const std::vector<double> wide_zero = dialError(kWideOfdm, 0.0, 8);
    CHECK(allFinite(wide_zero));
    CHECK(meanDb(wide_zero) < -38.0 && worstDb(wide_zero) < -27.0 &&
          worstDb(upperHalf(wide_zero)) < -44.0);
    for (const double dial : {7.3, 50.0, 100.0}) {
        const std::vector<double> wide = dialError(kWideOfdm, dial, 8);
        CHECK(allFinite(wide));
        for (const double rise : riseDb(wide, wide_zero))
            CHECK(rise < 1.5);
    }
    const std::vector<double> minus_50 = dialError(kWideOfdm, -50.0, 8);
    CHECK(allFinite(minus_50));
    CHECK(meanDb(minus_50) < -35.0 && worstDb(minus_50) < -22.0);
    const std::vector<double> minus_100 = dialError(kWideOfdm, -100.0, 8);
    CHECK(allFinite(minus_100));
    CHECK(meanDb(minus_100) < -26.0 && worstDb(minus_100) < -12.0 &&
          worstDb(upperHalf(minus_100)) < -37.0);
    for (const double dial : {-100.0, -50.0, 0.0, 7.3, 50.0, 100.0}) {
        const std::vector<double> narrow = dialError(kNarrowOfdm, dial, 8);
        CHECK(allFinite(narrow) && worstDb(narrow) < -62.0);
    }
}

// Where the error at -100 Hz comes from, on the same shifted frames (wideband, 4 frames, each
// carrier's error against the same arm's at 0 Hz):
// - the complex path (no real audio, no filter) reads every carrier as at 0 Hz, within 0.2 dB: a
//   shift read at its own CFO folds nothing;
// - its real part through the ideal analytic signal (the fold alone) raises the lowest carrier by
//   at least 10 dB (measured 13.5);
// - the receiver's filter adds under 2 dB to that on any carrier (measured 0.4 on the lowest;
//   1.4 with an ideal transmitter, whose audio keeps more of its spectrum near 0 Hz);
// - a filter of a 20 Hz transition comes within 0.5 dB of the ideal analytic signal (measured
//   0.3): a sharper filter takes away the filter's part and leaves the fold.
// The arm C here is the receiver's chain the other tests use (tests/phy/channel.hpp).
ULTRA_TEST(aNegativeDialsErrorIsTheRealAudiosFold) {
    for (const Tx tx : {Tx::Filter, Tx::Ideal}) {
        const std::vector<double> zero = dialError(kWideOfdm, 0.0, 4, tx, Arm::Complex);
        const std::vector<double> complex = dialError(kWideOfdm, -100.0, 4, tx, Arm::Complex);
        const std::vector<double> ideal = dialError(kWideOfdm, -100.0, 4, tx, Arm::Ideal);
        const std::vector<double> receiver = dialError(kWideOfdm, -100.0, 4, tx, Arm::Receiver);
        const std::vector<double> sharp = dialError(kWideOfdm, -100.0, 4, tx, Arm::Sharp);
        CHECK(allFinite(zero) && allFinite(complex) && allFinite(ideal) && allFinite(receiver) &&
              allFinite(sharp));
        CHECK(maxAbs(riseDb(complex, zero)) < 0.2);
        const double fold = riseDb(ideal, zero)[0];
        CHECK(fold > 10.0);
        const std::vector<double> filter_part = riseDb(receiver, ideal);
        CHECK(*std::max_element(filter_part.begin(), filter_part.end()) < 2.0);
        const std::vector<double> sharp_part = riseDb(sharp, ideal);
        CHECK(maxAbs(sharp_part) < 0.5);
        std::printf(
            "-100 Hz, %s transmitter, lowest carrier: fold +%.1f dB, receiver's filter "
            "%+.1f, 20 Hz filter %+.1f\n",
            tx == Tx::Filter ? "filtered" : "ideal", fold, filter_part[0], sharp_part[0]);
    }
}

// Arm C is the chain tests/phy/channel.hpp gives the receiver: the same samples and delay.
ULTRA_TEST(theReceiverArmIsTheTestChannel) {
    const OfdmTables tables = tablesFor(kWideOfdm, Modulation::Qam16);
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    const Sent sent = send(tables, 3, tailFor(symbols * symbolSamples(kWideOfdm)));
    const Made made = receive(sent.audio, -100.0, Tx::Filter, Arm::Receiver);
    const sim::PathConfig path{.gain = 1.0, .fading = {}, .dial_offset_hz = -100.0};
    const test::Received received = test::throughChannel(sent.audio, path, 0.0, sim::Random(3));
    CHECK(received.delay == made.delay);
    CHECK(received.analytic.size() == made.analytic.size());
    double worst = 0.0;
    for (std::size_t n = 0; n < made.analytic.size(); ++n)
        worst =
            std::max(worst, static_cast<double>(std::abs(made.analytic[n] - received.analytic[n])));
    CHECK(worst < 1e-5 * test::kRms);
}

}  // namespace ultra::phy
