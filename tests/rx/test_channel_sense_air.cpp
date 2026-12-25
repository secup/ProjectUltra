// How weak a signal rx::ChannelSense hears, and how soon (docs/design/rx.md, Is the frequency in
// use): each mode over the simulated air at levels 3 dB apart, met from the middle and from its
// start.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "base/sample_time.hpp"
#include "channel_listen.hpp"
#include "channel_signals.hpp"
#include "check.hpp"
#include "rx/channel_sense.hpp"

namespace {

using namespace ultra;
using namespace ultra::rx;
using namespace ultra::rx::channel_test;

constexpr double kLeadS = 0.5;
constexpr double kNoiseBeforeS = 4.0;
constexpr std::uint64_t kFirstSeed = 81701;
constexpr std::uint64_t kSeeds = 16;
constexpr std::uint64_t kOffsetSeeds = 20;

// The seconds of `audio` pushed until the sensor reads Busy.
std::optional<double> busyAfter(ChannelSense& sense, std::span<const float> audio) {
    for (std::size_t at = 0; at + kPiece <= audio.size(); at += kPiece) {
        sense.push(audio.subspan(at, kPiece), true);
        if (sense.reading().use == ChannelUse::Busy)
            return static_cast<double>(at + kPiece) / kSampleRateHz;
    }
    return std::nullopt;
}

struct Cell {
    int middle = 0;             // trials heard in the shortest listening, begun in the signal
    int start = 0;              // trials whose start was heard after the noise alone
    std::vector<double> delay;  // from the signal's start to Busy
};

// Where a listening begins that finds the signal already running: anywhere that leaves it the
// shortest listening, or, in a signal too short for that, in its second quarter, to hear the rest.
std::size_t insideOf(std::size_t length, sim::Random& random) {
    const auto shortest = static_cast<std::size_t>(ChannelSense::listeningSamples());
    const std::size_t first = length / 4;
    const std::size_t last = std::max(length / 2, length - std::min(length, shortest));
    return first + static_cast<std::size_t>(random.uniform() * static_cast<double>(last - first));
}

Cell measure(Band band, const std::vector<std::vector<float>>& sent, double snr_db,
             std::optional<sim::FadingProfile> fading) {
    Cell cell;
    for (std::size_t trial = 0; trial < sent.size(); ++trial) {
        const std::uint64_t seed = kFirstSeed + trial;
        const auto heard = rx::test::overTheAir(
            sent[trial], {.snr_db = snr_db, .fading = fading, .dial_offset_hz = 7.3, .seed = seed});
        const std::size_t begin = samplesOf(kLeadS) + heard.delay;
        const std::size_t length = sent[trial].size() - samplesOf(kLeadS);
        const auto signal = std::span<const float>(heard.audio).subspan(begin, length);
        sim::Random random(seed + kOffsetSeeds);
        const auto rest = signal.subspan(insideOf(length, random));
        ChannelSense cold(band);
        const auto shortest = static_cast<std::size_t>(ChannelSense::listeningSamples());
        cell.middle +=
            busyAfter(cold, rest.first(std::min(rest.size(), shortest))).has_value() ? 1 : 0;
        ChannelSense waiting(band);
        // The signal begins anywhere in the sensor's block.
        listen(waiting, noise(kNoiseBeforeS + 0.2 * random.uniform(), seed));
        if (const auto after = busyAfter(waiting, signal.first(std::min(length, samplesOf(4.0))))) {
            ++cell.start;
            cell.delay.push_back(*after);
        }
    }
    std::ranges::sort(cell.delay);
    return cell;
}

// The lowest SNR, 3 dB steps, from which 15 of 16 are heard: rx.md's table. kDeaf: not up to 15 dB.
constexpr int kDeaf = 99;
struct Levels {
    int middle;
    int start;
};
using ModeLevels = std::array<Levels, kModes.size()>;
constexpr ModeLevels kWideAwgn{{{-12, -12},
                                {-6, -9},
                                {6, 3},
                                {-6, -9},
                                {-9, -9},
                                {-9, -12},
                                {9, 3},
                                {kDeaf, 12},
                                {3, -3},
                                {-6, -6},
                                {-3, -3},
                                {3, 0}}};
constexpr ModeLevels kWideGood{{{-3, -6},
                                {0, 0},
                                {kDeaf, 6},
                                {3, 0},
                                {0, -3},
                                {0, -6},
                                {kDeaf, 9},
                                {kDeaf, 15},
                                {6, 0},
                                {-3, -3},
                                {6, 3},
                                {9, 6}}};
constexpr ModeLevels kNarrowAwgn{{{-9, -12},
                                  {-3, -6},
                                  {kDeaf, 12},
                                  {-6, -9},
                                  {-9, -9},
                                  {-9, -12},
                                  {9, 6},
                                  {kDeaf, 15},
                                  {-3, -6},
                                  {-9, -9},
                                  {-6, -6},
                                  {0, -3}}};
constexpr ModeLevels kNarrowGood{{{3, -6},
                                  {6, 0},
                                  {kDeaf, 15},
                                  {6, -3},
                                  {3, -6},
                                  {3, -6},
                                  {kDeaf, 12},
                                  {kDeaf, kDeaf},
                                  {6, -3},
                                  {-3, -6},
                                  {6, 0},
                                  {12, 3}}};

void checkLevels(Band band, std::optional<sim::FadingProfile> fading, const ModeLevels& levels) {
    if (!ultra::test::kMeasuringBuild) return;
    for (std::size_t mode = 0; mode < kModes.size(); ++mode) {
        std::vector<std::vector<float>> sent;
        for (std::uint64_t seed = 0; seed < kSeeds; ++seed) {
            auto& audio = sent.emplace_back(samplesOf(kLeadS));
            const auto signal = signalOf(kModes[mode].mode, band, 8.0, kFirstSeed + seed);
            audio.insert(audio.end(), signal.begin(), signal.end());
        }
        const auto [middle, start] = levels[mode];
        for (const int snr_db : std::set{middle, start}) {
            if (snr_db == kDeaf) continue;
            const Cell cell = measure(band, sent, snr_db, fading);
            std::printf("%-16s %3d dB: of 16 from the middle %2d, from the start %2d",
                        std::string(kModes[mode].name).c_str(), snr_db, cell.middle, cell.start);
            if (!cell.delay.empty())
                std::printf(" after %.2f s, 90 %% %.2f s", cell.delay[cell.delay.size() / 2],
                            cell.delay[cell.delay.size() * 9 / 10]);
            std::printf("\n");
            if (snr_db == middle) CHECK(cell.middle >= 15);
            if (snr_db == start) CHECK(cell.start >= 15);
        }
    }
}

ULTRA_TEST(channelSenseLevelsWideAwgn) {
    checkLevels(Band::Wide, std::nullopt, kWideAwgn);
}

ULTRA_TEST(channelSenseLevelsWideGood) {
    checkLevels(Band::Wide, sim::kItuGood, kWideGood);
}

ULTRA_TEST(channelSenseLevelsNarrowAwgn) {
    checkLevels(Band::Narrow, std::nullopt, kNarrowAwgn);
}

ULTRA_TEST(channelSenseLevelsNarrowGood) {
    checkLevels(Band::Narrow, sim::kItuGood, kNarrowGood);
}

// How long Busy outlasts a signal's end, through the set's filter and AGC: a call sent again has to
// find the frequency clear 2.55 s after an answer it missed. Inside our own signals it never
// clears.
ULTRA_TEST(channelSenseClearTimes) {
    if (!ultra::test::kMeasuringBuild) return;
    for (const Band band : kBands)
        for (const double snr_db : {6.0, 12.0, 20.0})
            for (const ModeRow& row : kModes) {
                const auto signal = signalOf(row.mode, band, 60.0, kFirstSeed + 100);
                const double length = static_cast<double>(signal.size()) / kSampleRateHz;
                auto audio = noise(length + 16.0, kFirstSeed + 101);
                add(audio, signal, 10.0, snr_db);
                audio = throughAgc(audio, band, 1.0);
                ChannelSense sense(band);
                const std::span<const float> all(audio);
                listen(sense, all.first(samplesOf(10.0)));
                const Heard inside = listen(sense, all.subspan(samplesOf(10.0), signal.size()));
                const double after =
                    listen(sense, all.subspan(samplesOf(10.0) + signal.size())).last_busy;
                std::printf("%-6s %2.0f dB %-16s busy %.2f s after it\n",
                            band == Band::Wide ? "wide" : "500 Hz", snr_db,
                            std::string(row.name).c_str(), after);
                CHECK(after < 2.55);
                if (row.mode >= Mode::Ack) CHECK(inside.busy_runs == 1);
            }
}

// The chance that a first transmission keys into a signal that began long before: at a moment of
// the operator's choosing the sensor has read clear for clearSamples(). A signal never heard
// counts.
double keysInto(Band band, Mode mode, double snr_db, std::optional<sim::FadingProfile> fading) {
    int moments = 0;
    int keyed = 0;
    for (std::uint64_t seed = kFirstSeed + 40; seed < kFirstSeed + 40 + kSeeds; ++seed) {
        const auto signal = signalOf(mode, band, 60.0, seed);
        const auto heard = rx::test::overTheAir(
            signal, {.snr_db = snr_db, .fading = fading, .dial_offset_hz = 7.3, .seed = seed});
        ChannelSense sense(band);
        const std::span<const float> audio(heard.audio);
        for (std::size_t at = heard.delay; at + kPiece <= signal.size(); at += kPiece) {
            sense.push(audio.subspan(at, kPiece), true);
            if (at < samplesOf(16.0)) continue;
            ++moments;
            keyed += sense.reading().clear_for >= ChannelSense::clearSamples(band) ? 1 : 0;
        }
    }
    return static_cast<double>(keyed) / moments;
}

ULTRA_TEST(channelSenseKeysIntoRunningSignals) {
    if (!ultra::test::kMeasuringBuild) return;
    struct Row {
        Band band;
        Mode mode;
        double snr_db;
        std::optional<sim::FadingProfile> fading;
        double most;  // rx.md's figure, rounded up
    };
    for (const Row& row : {Row{Band::Wide, Mode::Voice, 3.0, std::nullopt, 0.01},
                           Row{Band::Wide, Mode::Voice, 9.0, sim::kItuGood, 0.01},
                           Row{Band::Wide, Mode::Morse, -9.0, std::nullopt, 0.01},
                           Row{Band::Narrow, Mode::Voice, 12.0, std::nullopt, 0.01},
                           Row{Band::Narrow, Mode::Morse, -6.0, std::nullopt, 0.01},
                           Row{Band::Narrow, Mode::Hump500, 12.0, std::nullopt, 0.01}}) {
        const double chance = keysInto(row.band, row.mode, row.snr_db, row.fading);
        std::printf("%s %.0f dB: keys into it %.4f\n", row.band == Band::Wide ? "wide" : "500 Hz",
                    row.snr_db, chance);
        CHECK(chance <= row.most);
    }
}

ULTRA_TEST(channelSenseHoursOfNoise) {
    if (!ultra::test::kMeasuringBuild) return;
    constexpr double kHours = 2.0;
    for (const Band band : kBands) {
        ChannelSense sense(band);
        int runs = 0;
        for (std::uint64_t minute = 0; minute < static_cast<std::uint64_t>(60.0 * kHours); ++minute)
            runs += listen(sense, noise(60.0, kFirstSeed + 110 + minute)).busy_runs;
        std::printf("busy %d times in %.0f hours of noise\n", runs, kHours);
        CHECK(runs <= 7);  // two are allowed; more than seven has chance 0.001
    }
}

}  // namespace
