// rx::ChannelSense: what it leaves alone (noise of any level, a filter's shape, an AGC, crashes, a
// receiver's own birdies), what it hears, and what it says after this station transmitted.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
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

constexpr bool kMeasuring = ultra::test::kMeasuringBuild;
constexpr std::ptrdiff_t kFilterStart = 4800;  // samples of silence a filter begins with, at most

const char* nameOf(Band band) {
    return band == Band::Wide ? "wide" : "500 Hz";
}

struct Quiet {
    const char* name;
    std::vector<float> audio;
};

// What a frequency nobody uses sounds like.
std::vector<Quiet> quietBands(Band band, double seconds, std::uint64_t seed) {
    std::vector<Quiet> all;
    all.push_back({"white noise", noise(seconds, seed)});
    all.push_back({"IF filter", throughIf(noise(seconds, seed + 1), ifFilterOf(band))});
    all.push_back(
        {"IF filter, 6 dB tilt", throughIf(noise(seconds, seed + 2), ifFilterOf(band, 6.0))});
    auto swinging = noise(seconds, seed + 3);
    for (std::size_t n = 0; n < swinging.size(); ++n)  // at most 0.9 dB a second
        swinging[n] *= static_cast<float>(amplitudeRatioFromDb(
            6.0 * std::sin(kTau * static_cast<double>(n) / kSampleRateHz / 40.0)));
    all.push_back({"12 dB swing in 20 s", swinging});
    auto crashes = noise(seconds, seed + 4);
    addCrashes(crashes, seed + 5);
    all.push_back({"static crashes", crashes});
    all.push_back({"crashes, AGC 0.3 s", throughAgc(crashes, band, 0.3)});
    all.push_back({"crashes, AGC 1 s", throughAgc(crashes, band, 1.0)});
    all.push_back({"crashes, AGC 3 s", throughAgc(crashes, band, 3.0)});
    return all;
}

ULTRA_TEST(channelSenseLeavesAQuietBandAlone) {
    const double seconds = kMeasuring ? 600.0 : 15.0;
    for (const Band band : kBands)
        for (const Quiet& quiet : quietBands(band, seconds, 81501)) {
            ChannelSense sense(band);
            const Heard heard = listen(sense, quiet.audio);
            if (kMeasuring)
                std::printf("%-6s %-20s busy %d times, %.1f s of %.0f\n", nameOf(band), quiet.name,
                            heard.busy_runs, heard.busy_s, seconds);
            // One crash in some hundreds passes for a signal, for one block, however long the run.
            CHECK(heard.busy_runs <= 1 && heard.busy_s < 0.2);
            CHECK(sense.reading().use == ChannelUse::Clear);
        }
}

// Every signal is heard from its start and, begun to listen in its middle, within the shortest
// listening, at a level it is copied at.
ULTRA_TEST(channelSenseHearsEveryMode) {
    for (const Band band : kBands)
        for (const ModeRow& row : kModes) {
            const bool flat =
                row.mode == Mode::FlatWide || (row.mode == Mode::Hump500 && band != Band::Wide);
            const bool spread_out = row.mode == Mode::Voice || row.mode == Mode::Hump500;
            const double snr_db = spread_out || flat ? 18.0 : 9.0;
            const auto signal = signalOf(row.mode, band, 4.0, 81511);
            auto audio = noise(8.0, 81512);
            add(audio, signal, 3.0, snr_db);
            ChannelSense sense(band);
            CHECK(listen(sense, std::span(audio).first(samplesOf(2.9))).busy_runs == 0);
            CHECK(listen(sense, std::span(audio).subspan(samplesOf(2.9))).busy_runs > 0);
            // A flat signal of no known structure shows only when it starts.
            if (flat) continue;
            ChannelSense late(band);
            const auto length = std::min(
                signal.size(), static_cast<std::size_t>(ChannelSense::listeningSamples()) + kPiece);
            CHECK(listen(late, std::span(audio).subspan(samplesOf(3.0), length)).busy_runs > 0);
        }
}

// This modem's own signals, from a station whose dial is 50 Hz off.
ULTRA_TEST(channelSenseHearsOurOwnOffFrequency) {
    for (const Band band : kBands)
        for (const Mode mode : {Mode::Ack, Mode::Chirp, Mode::Spread, Mode::Ofdm})
            for (const double offset_hz : {-50.0, 50.0}) {
                auto audio = std::vector<float>(samplesOf(2.0));
                const auto signal = signalOf(mode, band, 3.0, 81531);
                audio.insert(audio.end(), signal.begin(), signal.end());
                const auto heard = rx::test::overTheAir(
                    audio, {.snr_db = 6.0, .dial_offset_hz = offset_hz, .seed = 81532});
                ChannelSense sense(band);
                CHECK(listen(sense, heard.audio).busy_runs > 0);
            }
}

ULTRA_TEST(channelSenseReadsNoLevel) {
    for (const Band band : kBands) {
        auto audio = noise(8.0, 81513);
        add(audio, signalOf(Mode::Spread, band, 2.0, 81514), 3.0, 6.0);
        std::array<Heard, 3> heard;
        constexpr std::array kGainsDb{-40.0, 0.0, 10.0};
        for (std::size_t i = 0; i < kGainsDb.size(); ++i) {
            auto scaled = audio;
            for (float& x : scaled)
                x *= static_cast<float>(amplitudeRatioFromDb(kGainsDb[i]));
            ChannelSense sense(band);
            heard[i] = listen(sense, scaled);
        }
        CHECK(heard[1].busy_runs > 0);
        CHECK(heard[0].busy_s == heard[1].busy_s && heard[2].busy_s == heard[1].busy_s);
    }
}

// A line without a break or a change for a minute is the receiver's own; it does not hide another.
ULTRA_TEST(channelSenseForgivesTheReceiversOwnBirdie) {
    for (const Band band : kBands) {
        auto audio = noise(80.0, 81515);
        add(audio, carrier(80.0, 1405.0), 0.0, 0.0);
        add(audio, carrier(3.0, 1620.0), 74.0, 0.0);
        ChannelSense sense(band);
        const std::span<const float> all(audio);
        const Heard first = listen(sense, all.first(samplesOf(55.0)));
        CHECK(first.last_busy > 54.9);
        CHECK(sense.reading().signal && sense.reading().signal->frequency_hz);
        if (sense.reading().signal && sense.reading().signal->frequency_hz)
            CHECK_NEAR(*sense.reading().signal->frequency_hz, 1405.0, 24.0);
        listen(sense, all.subspan(samplesOf(55.0), samplesOf(10.0)));
        CHECK(listen(sense, all.subspan(samplesOf(65.0), samplesOf(9.0))).busy_runs == 0);
        CHECK(sense.reading().use == ChannelUse::Clear);
        CHECK(listen(sense, all.subspan(samplesOf(74.0), samplesOf(3.0))).busy_runs == 1);
    }
}

// What is wholly beside our 500 Hz leaves it clear however strong; a voice that reaches into it is
// heard where the receiver passes both sides.
ULTRA_TEST(channelSenseAsksWhetherItReachesIntoOurBand) {
    const auto speech = voice(20.0, 81651);
    const std::vector<std::vector<float>> beside{
        morse(20.0, 81652, 700.0), morse(20.0, 81653, 2300.0),
        tones(20.0, 81654, {.low_hz = 900.0, .spacing_hz = 170.0, .count = 2, .baud = 45.45}),
        filtered(speech, 300.0, 1050.0, 100.0), filtered(speech, 1950.0, 2700.0, 100.0)};
    for (const double snr_db : {10.0, 20.0, 30.0})
        for (const auto& signal : beside) {
            auto audio = noise(20.0, 81655);
            add(audio, signal, 0.0, snr_db);
            ChannelSense sense(Band::Narrow);
            CHECK(listen(sense, audio).busy_runs == 0);
        }
    auto edge = noise(20.0, 81655);
    add(edge, filtered(speech, 300.0, 1400.0, 100.0), 0.0, 30.0);
    ChannelSense at_edge(Band::Narrow);
    CHECK(listen(at_edge, edge).busy_runs > 0);
    auto audio = noise(20.0, 81656);
    add(audio, speech, 0.0, 15.0);
    ChannelSense sense(Band::Narrow);
    CHECK(listen(sense, audio).longest_clear < ChannelSense::clearSamples(Band::Narrow));
}

// A voice of half a minute, 9 dB under the level at which it is just usable, never reads clear for
// as long as a call waits.
ULTRA_TEST(channelSenseHoldsACallThroughAVoice) {
    auto audio = noise(30.0, 81657);
    add(audio, voice(30.0, 81658), 0.0, 3.0);
    ChannelSense sense(Band::Wide);
    CHECK(listen(sense, audio).longest_clear < ChannelSense::clearSamples(Band::Wide));
}

// The receiver's own hump, 400 Hz wide, alone and with a birdie beside it, while the AGC moves the
// whole band by 6 dB: Clear after its minute, and a station is still heard.
ULTRA_TEST(channelSenseForgivesTheReceiversOwnHump) {
    for (const double hump_db : {14.0, 20.0})
        for (const bool birdie : {false, true}) {
            auto audio = noise(84.0, 81541);
            add(audio, flatNoise(84.0, 81542, 1000.0, 1400.0), 0.0, hump_db);
            if (birdie) add(audio, carrier(84.0, 2005.0), 0.0, 0.0);
            for (std::size_t n = 0; n < audio.size(); ++n)
                audio[n] *= static_cast<float>(amplitudeRatioFromDb(
                    3.0 * std::sin(kTau * static_cast<double>(n) / kSampleRateHz / 30.0)));
            add(audio, carrier(3.0, 1720.0), 80.0, 6.0);
            ChannelSense sense(Band::Wide);
            const std::span<const float> all(audio);
            CHECK(listen(sense, all.first(samplesOf(50.0))).last_busy > 49.9);
            listen(sense, all.subspan(samplesOf(50.0), samplesOf(15.0)));
            CHECK(listen(sense, all.subspan(samplesOf(65.0), samplesOf(15.0))).busy_runs == 0);
            CHECK(sense.reading().use == ChannelUse::Clear);
            CHECK(listen(sense, all.subspan(samplesOf(80.0), samplesOf(3.0))).busy_runs == 1);
        }
}

// A birdie so weak that it is over the threshold only now and then is the receiver's all the same.
ULTRA_TEST(channelSenseForgivesAWeakBirdie) {
    for (const Band band : kBands)
        for (const double snr_db : {-12.0, -11.0, -10.0}) {
            auto audio = noise(120.0, 81543);
            add(audio, carrier(120.0, 1405.0), 0.0, snr_db);
            ChannelSense sense(band);
            const std::span<const float> all(audio);
            listen(sense, all.first(samplesOf(75.0)));
            CHECK(listen(sense, all.subspan(samplesOf(75.0))).busy_runs <= 1);
        }
}

ULTRA_TEST(channelSenseDoesNotGetUsedToKeying) {
    for (const Band band : kBands) {
        auto audio = noise(90.0, 81516);
        add(audio, morse(90.0, 81517, 1405.0), 0.0, 6.0);
        ChannelSense sense(band);
        listen(sense, std::span<const float>(audio).first(samplesOf(70.0)));
        const Heard later = listen(sense, std::span<const float>(audio).subspan(samplesOf(70.0)));
        CHECK(later.busy_s > 18.0);
    }
}

// This station's own transmission: Unknown at once, Clear one shortest listening later though the
// AGC comes back from 30 dB down, and what started under the transmission is still found.
ULTRA_TEST(channelSenseAfterAKeyDown) {
    const std::vector<float> keyed(samplesOf(3.0));
    for (const Band band : kBands)
        for (const double release_s : {0.3, 1.0, 3.0}) {
            ChannelSense sense(band);
            listen(sense, throughIf(noise(14.0, 81518), ifFilterOf(band)));
            CHECK(sense.reading().use == ChannelUse::Clear);
            sense.push(keyed, false);
            CHECK(sense.reading().use == ChannelUse::Unknown);
            auto after = throughIf(noise(12.0, 81519), ifFilterOf(band));
            after.erase(after.begin(), after.begin() + kFilterStart);
            for (std::size_t n = 0; n < after.size(); ++n) {
                const double down_db =
                    30.0 - 8.7 * static_cast<double>(n) / kSampleRateHz / release_s;
                after[n] *= static_cast<float>(amplitudeRatioFromDb(-std::max(0.0, down_db)));
            }
            const auto listening =
                static_cast<std::size_t>(ChannelSense::listeningSamples()) + kPiece;
            CHECK(listen(sense, std::span(after).first(listening)).busy_runs == 0);
            CHECK(sense.reading().use == ChannelUse::Clear);
            CHECK(listen(sense, std::span(after).subspan(listening)).busy_runs == 0);
        }
    ChannelSense sense(Band::Wide);
    listen(sense, noise(6.0, 81520));
    sense.push(keyed, false);
    auto audio = noise(1.5, 81521);
    add(audio, signalOf(Mode::FlatWide, Band::Wide, 1.5, 81522), 0.0, 18.0);
    CHECK(listen(sense, audio).busy_runs > 0);
}

ULTRA_TEST(channelSenseHearsNothingInDigitalSilence) {
    ChannelSense sense(Band::Wide);
    const std::vector<float> silence(samplesOf(3.0));
    listen(sense, silence);
    CHECK(sense.reading().use == ChannelUse::Unknown);
    listen(sense, noise(2.0, 81523));
    CHECK(sense.reading().use == ChannelUse::Clear);
    listen(sense, silence);
    CHECK(sense.reading().use == ChannelUse::Unknown);
}

}  // namespace
