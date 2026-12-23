#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "chirp_air.hpp"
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
// A share of a sweep in coherent lengths (sweep_leakage.hpp): 5 % of the sweep is 2.4 L_c
// wideband, 1.6 at 500 Hz and 1.2 on the Short sweep. Under one L_c a share tells no direction and
// gives no chirp; from kTellsItsPlace (5 % at 500 Hz, the shortest the grid proved) it gives its
// chirp once; between, it may or may not.
constexpr double kTellsNothing = 1.0;
constexpr double kTellsItsPlace = 1.6;

double coherentLengths(const ChirpGeometry& geometry, int percent) {
    return static_cast<double>(sweepSamples(geometry)) * percent / 100.0 /
           coherentSamples(geometry);
}

// The share the large-offset rows keep: 5 %, 1.2-2.4 coherent lengths.
constexpr int kOffsetShare = 5;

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

// What the row must give, the fewest and the most chirps: none while only one sweep is left or the
// cut one keeps under a coherent length; the chirp once from kTellsItsPlace; between, either.
struct Count {
    std::size_t least;
    std::size_t most;
};

Count expected(const Row& row) {
    const double kept = coherentLengths(*row.geometry, row.percent);
    if (row.erase == Erase::Prefix || kept < kTellsNothing) return {.least = 0, .most = 0};
    return {.least = kept >= kTellsItsPlace ? 1U : 0U, .most = 1};
}

bool within(std::size_t count, Count expected) {
    return count >= expected.least && count <= expected.most;
}

std::size_t inOrder(const std::vector<ChirpDetection>& found, ChirpOrder order) {
    std::size_t count = 0;
    for (const ChirpDetection& detection : found)
        count += detection.order == order ? 1 : 0;
    return count;
}

// Digital silence around the chirp, one sample per push, as a capture that ends there: the
// report comes from the stream itself, never in the other order, and finish() adds nothing.
void checkNoiseless(const Row& row, std::optional<SampleTime> bound) {
    const std::vector<float> audio = capture(row);
    ChirpDetector detector(*row.geometry, 1.0, bound);
    std::vector<ChirpDetection> found;
    for (std::size_t n = 0; n < audio.size(); ++n)
        detector.push(std::span(audio).subspan(n, 1), found);
    CHECK(within(inOrder(found, row.order), expected(row)));
    CHECK(found.size() == inOrder(found, row.order));
    const std::size_t streamed = found.size();
    detector.finish(found);
    CHECK(found.size() == streamed);
}

// Under band noise, in one push and then finish(): never the other order, and at most the chirp.
// At 26 dB in band the chirp is found wherever it is in silence.
void checkNoisy(const Row& row, double sigma, std::uint64_t seed, bool found_as_in_silence,
                std::optional<SampleTime> bound) {
    std::vector<float> audio = capture(row);
    sim::ReceiverConfig config;
    config.noise_sigma = sigma;
    sim::Receiver receiver(config, sim::Random(seed));
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    ChirpDetector detector(*row.geometry, 1.0, bound);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    detector.finish(found);
    CHECK(found.size() == inOrder(found, row.order));
    CHECK(found_as_in_silence ? within(found.size(), expected(row)) : found.size() <= 1);
}

// Every cut of every sweep for one geometry and order: kept shares 0-100 % (a sanitizer build walks
// the same cuts at four shares).
void checkGrid(const ChirpGeometry& geometry, ChirpOrder order, std::uint64_t seed) {
    const std::vector<int> percents = ::ultra::test::kSanitizerSized
                                          ? std::vector<int>{0, 5, 50, 100}
                                          : std::vector<int>{0, 1, 5, 10, 25, 50, 75, 90, 99, 100};
    for (const int percent : percents) {
        std::vector<Row> rows{{&geometry, order, 0, Erase::Prefix, percent}};
        for (const int sweep : {0, 1})
            for (const Erase erase : {Erase::Tail, Erase::Head})
                rows.push_back({&geometry, order, sweep, erase, percent});
        for (const Row& row : rows) {
            for (const auto& bound : test::reportBounds(geometry)) {
                checkNoiseless(row, bound);
                checkNoisy(row, 0.05, seed, true, bound);
                checkNoisy(row, 0.2, seed + 1, false, bound);
            }
            seed += 2;
        }
    }
}

// A large CFO moves the two sweeps' matched peaks towards each other by up to 2 kMaxChirpCfoHz
// fs / k: at 500 Hz past the gap, so the stronger sweep's own window reaches into its partner.
enum class Cut : std::uint8_t {
    LateKeyUp,  // the first sweep keeps its last share: the transmitter keyed up late
    TailLoss,   // the second sweep keeps its first share: the transmission's tail lost
};

struct Offset {
    const ChirpGeometry* geometry;
    ChirpOrder order;
    double cfo_hz;  // the received signal is this far up
    Cut cut;
    int percent;  // the share the cut sweep keeps, percent
};

// The chirp received cfo_hz up: each sweep's analytic signal turned from the first sweep's start,
// the real part, the cut erased; silence until reportLag and two spacings after the chirp.
std::vector<float> offsetCapture(const Offset& row) {
    const ChirpGeometry& geometry = *row.geometry;
    const SampleTime start = chirpStart(geometry);
    const SampleTime sweep = sweepSamples(geometry);
    const SampleTime spacing = sweepSpacingSamples(geometry);
    std::vector<float> audio(
        static_cast<std::size_t>(start + ChirpDetector(geometry, 1.0).reportLag() + 2 * spacing),
        0.0f);
    for (const SampleTime second : {0, 1}) {
        const bool up = (row.order == ChirpOrder::UpDown) == (second == 0);
        const std::vector<dsp::Complex> samples = chirpSweep(geometry, up);
        for (SampleTime n = 0; n < sweep; ++n) {
            const SampleTime at = second * spacing + n;
            const std::complex<double> turned =
                std::complex<double>(samples[static_cast<std::size_t>(n)]) *
                std::polar(1.0, 2.0 * std::numbers::pi * row.cfo_hz * static_cast<double>(at) /
                                    kSampleRateHz);
            audio[static_cast<std::size_t>(start + at)] =
                static_cast<float>(kAmplitude * turned.real());
        }
    }
    const SampleTime kept = sweep * row.percent / 100;
    const SampleTime from = row.cut == Cut::LateKeyUp ? start : start + spacing + kept;
    const SampleTime to =
        row.cut == Cut::LateKeyUp ? start + sweep - kept : start + spacing + sweep;
    std::fill(audio.begin() + from, audio.begin() + to, 0.0f);
    return audio;
}

// What a capture must give: between least and most chirps, at its start within a hertz's shift
// and its CFO within 0.5 Hz when exact.
struct Expected {
    std::size_t least;
    std::size_t most;
    bool exact;
};

// The kept share's frequencies after the offset: both cuts keep an UpDown chirp's top and a
// DownUp chirp's bottom.
struct Span {
    double low;
    double high;
};

Span keptHz(const Offset& row) {
    const ChirpGeometry& geometry = *row.geometry;
    const double width = (geometry.high_hz - geometry.low_hz) * row.percent / 100.0;
    const double low = row.order == ChirpOrder::UpDown ? geometry.high_hz - width : geometry.low_hz;
    return {.low = low + row.cfo_hz, .high = low + width + row.cfo_hz};
}

// The cut sweep's own S * TB: TB times its share of the sweep, alone in its window; the sign of
// offset that keeps the share in the band moves the two peaks |cfo| fs / k towards each other
// each, and past the gap the other sweep's content in the window adds energy and no correlation.
double keptStrength(const Offset& row, double time_bandwidth) {
    const ChirpGeometry& geometry = *row.geometry;
    const auto sweep = static_cast<double>(sweepSamples(geometry));
    const double kept = sweep * row.percent / 100.0;
    const double gap = static_cast<double>(sweepSpacingSamples(geometry)) - sweep;
    const bool closer = (row.order == ChirpOrder::UpDown) == (row.cfo_hz < 0.0);
    const double shift = std::abs(row.cfo_hz) * kSampleRateHz / geometry.sweepRateHzPerS();
    const double other = closer ? std::max(shift - gap, 0.0) : 0.0;
    return time_bandwidth * kept / sweep * kept / (kept + other);
}

// Whether most of the kept share is the sweep's ramp: each cut keeps one sweep end, and its ramp
// against the template's, shifted by the CFO, pulls the matched peak off the share's place (the
// Short sweep's 10 ms ramp is 8 % of it: a 9 % share 50 Hz in is read 11 samples late, 4.6 Hz
// off). A 5 % share of the wideband or 500 Hz sweep holds its ramp and as much again.
bool rampBound(const Offset& row) {
    const ChirpGeometry& geometry = *row.geometry;
    const double kept = static_cast<double>(sweepSamples(geometry)) * row.percent / 100.0;
    return kept < 2.0 * geometry.ramp_s * kSampleRateHz;
}

// A whole chirp is found, exactly: both sweeps lose the same band end. A share wholly in the band
// gives it when its own statistic clears the threshold, and may when not; exactly, unless most of
// it is the sweep's ramp (rampBound); a share wholly
// out of the band leaves one sweep and no chirp; one the band's edge cuts may give the chirp,
// timed off by the band filter's edge.
Expected expectation(const Offset& row, double threshold, double time_bandwidth) {
    const ChirpGeometry& geometry = *row.geometry;
    const Span kept = keptHz(row);
    if (row.percent == 100) return {.least = 1, .most = 1, .exact = true};
    if (row.percent == 0 || kept.high <= geometry.low_hz || kept.low >= geometry.high_hz)
        return {.least = 0, .most = 0, .exact = true};
    if (kept.low < geometry.low_hz || kept.high > geometry.high_hz)
        return {.least = 0, .most = 1, .exact = false};
    return {.least = keptStrength(row, time_bandwidth) >= threshold ? 1U : 0U,
            .most = 1,
            .exact = !rampBound(row)};
}

// The push patterns a receiver may use: the whole capture, odd blocks, one sample at a time.
constexpr std::array<std::size_t, 3> kPushSizes{0, 127, 1};

// Every push pattern gives what the capture must, in the chirp's order, from the stream itself:
// finish() adds nothing.
void checkOffset(const Offset& row, const Expected& expected, std::optional<SampleTime> bound) {
    const std::vector<float> audio = offsetCapture(row);
    // A hertz of CFO moves a peak fs / k samples.
    const double hertz = kSampleRateHz / row.geometry->sweepRateHzPerS();
    for (const std::size_t size : kPushSizes) {
        ChirpDetector detector(*row.geometry, 1.0, bound);
        std::vector<ChirpDetection> found;
        const std::size_t step = size == 0 ? audio.size() : size;
        for (std::size_t n = 0; n < audio.size(); n += step)
            detector.push(std::span(audio).subspan(n, std::min(step, audio.size() - n)), found);
        CHECK(found.size() == inOrder(found, row.order));
        CHECK(found.size() >= expected.least && found.size() <= expected.most);
        for (const ChirpDetection& detection : found) {
            if (!expected.exact) continue;
            const double start = static_cast<double>(detection.start - chirpStart(*row.geometry));
            CHECK(std::abs(start + detection.start_fraction) <= hertz);
            CHECK_NEAR(detection.cfo_hz, row.cfo_hz, 0.5);
        }
        const std::size_t streamed = found.size();
        detector.finish(found);
        CHECK(found.size() == streamed);
    }
}

// Both orders, both cuts and both signs of each offset to kMaxChirpCfoHz, kOffsetShare; and at the
// sign that keeps the share in the band, the controls: nothing kept, 10 %, whole.
void checkOffsets(const ChirpGeometry& geometry) {
    const double threshold = ChirpDetector(geometry, 1.0).threshold();
    const double time_bandwidth = ChirpCorrelator(geometry).timeBandwidth();
    const std::vector<double> offsets =
        ::ultra::test::kSanitizerSized
            ? std::vector<double>{50.0, 70.0, kMaxChirpCfoHz}
            : std::vector<double>{50.0, 60.0, 70.0, 85.0, kMaxChirpCfoHz};
    for (const ChirpOrder order : {ChirpOrder::UpDown, ChirpOrder::DownUp})
        for (const Cut cut : {Cut::LateKeyUp, Cut::TailLoss}) {
            std::vector<Offset> rows;
            for (const double offset : offsets)
                for (const double sign : {-1.0, 1.0})
                    rows.push_back({&geometry, order, sign * offset, cut, kOffsetShare});
            // The sign that keeps the share in the band: down for the top, up for the bottom.
            const double inward = order == ChirpOrder::UpDown ? -70.0 : 70.0;
            for (const int percent : {0, 10, 100})
                rows.push_back({&geometry, order, inward, cut, percent});
            for (const Offset& row : rows)
                for (const auto& bound : test::reportBounds(geometry))
                    checkOffset(row, expectation(row, threshold, time_bandwidth), bound);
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

ULTRA_TEST(aCutShortUpDownChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kWideShortChirp, ChirpOrder::UpDown, kFirstSeed);
}

ULTRA_TEST(aCutShortDownUpChirpIsNeverReadInTheOtherOrder) {
    checkGrid(kWideShortChirp, ChirpOrder::DownUp, kFirstSeed + 100);
}

ULTRA_TEST(aCutWideChirpAtALargeOffsetIsFoundInItsOrder) {
    checkOffsets(kWideChirp);
}

ULTRA_TEST(aCutNarrowChirpAtALargeOffsetIsFoundInItsOrder) {
    checkOffsets(kNarrowChirp);
}

ULTRA_TEST(aCutShortChirpAtALargeOffsetIsFoundInItsOrder) {
    checkOffsets(kWideShortChirp);
}

}  // namespace ultra::sync
