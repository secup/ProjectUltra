#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/sweep_leakage.hpp"

// A dual chirp with part of one sweep erased - a fade, a hard cut, a VOX radio's attack - is
// found in its own order or not at all: an edge's cross-response is never taken for a sweep of
// the other order (docs/design/sync.md, Cross-response).

namespace ultra::sync {

namespace {

constexpr double kAmplitude = 0.5;
constexpr std::uint64_t kFirstSeed = 67601;

enum class Erase : std::uint8_t {
    Tail,    // the sweep keeps its first share
    Head,    // the sweep keeps its last share
    Prefix,  // the transmission's start is lost up to the second sweep's last share (VOX attack)
};

struct Row {
    const ChirpGeometry* geometry;
    ChirpOrder order;
    int sweep;  // 0 or 1: which sweep Tail and Head cut
    Erase erase;
    int percent;  // the share kept, percent
};

// Where the chirp starts: two sweeps into the capture, every geometry in its own times.
SampleTime chirpStart(const ChirpGeometry& geometry) {
    return 2 * sweepSamples(geometry);
}

// The capture: silence, the chirp, then silence until every pair it can form has been decided
// from the stream alone (reportLag), never by finish().
std::vector<float> capture(const Row& row) {
    const ChirpGeometry& geometry = *row.geometry;
    const SampleTime start = chirpStart(geometry);
    const SampleTime sweep = sweepSamples(geometry);
    const SampleTime kept = sweep * row.percent / 100;
    std::vector<float> audio(
        static_cast<std::size_t>(start + ChirpDetector(geometry, 1.0).reportLag() + 1), 0.0f);
    const std::vector<float> chirp = dualChirp(geometry, kAmplitude, row.order);
    std::ranges::copy(chirp, audio.begin() + start);
    SampleTime from = start + row.sweep * sweepSpacingSamples(geometry);
    SampleTime to = from + sweep;
    if (row.erase == Erase::Tail) from += kept;
    if (row.erase == Erase::Head) to -= kept;
    if (row.erase == Erase::Prefix) {
        from = start;
        to = start + sweepSpacingSamples(geometry) + sweep - kept;
    }
    std::fill(audio.begin() + from, audio.begin() + to, 0.0f);
    return audio;
}

// What the row must give: no chirp while the cut sweep keeps under 5 % (shorter than its coherent
// length, it tells no direction) or only one sweep is left; otherwise the chirp, once.
std::size_t expected(const Row& row) {
    return row.erase == Erase::Prefix || row.percent < 5 ? 0 : 1;
}

std::size_t inOrder(const std::vector<ChirpDetection>& found, ChirpOrder order) {
    std::size_t count = 0;
    for (const ChirpDetection& detection : found)
        count += detection.order == order ? 1 : 0;
    return count;
}

// Digital silence around the chirp, one sample per push, as a capture that ends there: the
// report comes from the stream itself, never in the other order, and finish() adds nothing.
void checkNoiseless(const Row& row) {
    const std::vector<float> audio = capture(row);
    ChirpDetector detector(*row.geometry, 1.0);
    std::vector<ChirpDetection> found;
    for (std::size_t n = 0; n < audio.size(); ++n)
        detector.push(std::span(audio).subspan(n, 1), found);
    CHECK(inOrder(found, row.order) == expected(row));
    CHECK(found.size() == inOrder(found, row.order));
    const std::size_t streamed = found.size();
    detector.finish(found);
    CHECK(found.size() == streamed);
}

// Under band noise, in one push and then finish(): never the other order, and at most the chirp.
// At 26 dB in band the chirp is found wherever it is in silence.
void checkNoisy(const Row& row, double sigma, std::uint64_t seed, bool found_as_in_silence) {
    std::vector<float> audio = capture(row);
    sim::ReceiverConfig config;
    config.noise_sigma = sigma;
    sim::Receiver receiver(config, sim::Random(seed));
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    ChirpDetector detector(*row.geometry, 1.0);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    detector.finish(found);
    CHECK(found.size() == inOrder(found, row.order));
    CHECK(found_as_in_silence ? found.size() == expected(row) : found.size() <= 1);
}

// Every cut of every sweep for one geometry and order: Codex's grid, kept shares 0-100 % (a
// sanitizer build walks the same cuts at four shares).
void checkGrid(const ChirpGeometry& geometry, ChirpOrder order, std::uint64_t seed) {
    const std::vector<int> percents = test::kSanitizerSized
                                          ? std::vector<int>{0, 5, 50, 100}
                                          : std::vector<int>{0, 1, 5, 10, 25, 50, 75, 90, 99, 100};
    for (const int percent : percents) {
        std::vector<Row> rows{{&geometry, order, 0, Erase::Prefix, percent}};
        for (const int sweep : {0, 1})
            for (const Erase erase : {Erase::Tail, Erase::Head})
                rows.push_back({&geometry, order, sweep, erase, percent});
        for (const Row& row : rows) {
            checkNoiseless(row);
            checkNoisy(row, 0.05, seed, true);
            checkNoisy(row, 0.2, seed + 1, false);
            seed += 2;
        }
    }
}

}  // namespace

// kCornuChord is the longest chord of the Cornu spiral: integral_0^s e^(i pi x^2) dx by Simpson's
// rule on a fine grid, every chord between two of its points.
ULTRA_TEST(theCornuChordIsTheSpiralsLongest) {
    constexpr double kStep = 0.002;
    constexpr int kHalf = 1500;  // s in -3..3: the spiral's arms beyond hold shorter chords
    std::vector<std::complex<double>> spiral{0.0};
    const auto turn = [](double x) { return std::polar(1.0, std::numbers::pi * x * x); };
    for (int n = -kHalf; n < kHalf; ++n) {
        const double x = n * kStep;
        spiral.push_back(spiral.back() +
                         kStep / 6.0 * (turn(x) + 4.0 * turn(x + kStep / 2.0) + turn(x + kStep)));
    }
    double longest = 0.0;
    for (std::size_t a = 0; a < spiral.size(); ++a)
        for (std::size_t b = a + 1; b < spiral.size(); ++b)
            longest = std::max(longest, std::norm(spiral[b] - spiral[a]));
    CHECK_NEAR(longest, kCornuChord, 1e-4);
}

ULTRA_TEST(aCutWideUpDownChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kWideChirp, ChirpOrder::UpDown, kFirstSeed);
}

ULTRA_TEST(aCutWideDownUpChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kWideChirp, ChirpOrder::DownUp, kFirstSeed + 100);
}

ULTRA_TEST(aCutNarrowUpDownChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kNarrowChirp, ChirpOrder::UpDown, kFirstSeed);
}

ULTRA_TEST(aCutNarrowDownUpChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kNarrowChirp, ChirpOrder::DownUp, kFirstSeed + 100);
}

}  // namespace ultra::sync
