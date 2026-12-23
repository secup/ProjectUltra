// The tone ACK's timing (docs/design/rx.md, Tone ACK): on the whole word's energy, so the ACK's
// own data cannot outweigh a sync the channel faded, and past the window's last start by the
// channel's delay; on noise alone, no more decodes than the early bound allows, no more blocks
// offered than where the search picks nothing, and no acceptance; at the AWGN floor, the ACK
// found where its sync alone is lost in the noise.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "ack_air.hpp"
#include "air.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ack_tone.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/acceptance.hpp"
#include "rx/ack_receiver.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "wire/ack_word.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::kAckWindow;
using test::SentAck;

constexpr auto kSymbol = static_cast<std::size_t>(phy::kRobustSymbolSamples);
constexpr std::uint32_t kPairKey = 0x00A5C3E1;

// The ACK's sync `fade_db` under its data: a fade over the sync's 256 ms that the data escapes.
void fadeSync(SentAck& sent, double fade_db) {
    const auto gain = static_cast<float>(std::pow(10.0, -fade_db / 20.0));
    for (std::size_t n = 0; n < phy::kAckSyncSymbols * kSymbol; ++n)
        sent.audio[sent.start + n] *= gain;
}

double timingError(const AckEvent& event, const SentAck& sent, const Heard& heard) {
    return std::abs(static_cast<double>(event.start) -
                    static_cast<double>(sent.start + heard.delay));
}

// The blocks a window's decodes offer the check on `heard`, the window `width` samples wide.
std::size_t blocksOffered(const Heard& heard, std::size_t width) {
    std::size_t offered = 0;
    const Acceptance counts = [&offered](std::span<const std::uint8_t>, const fec::CodeSpec& code) {
        CHECK(code == test::kAckCode);
        ++offered;
        return false;
    };
    test::receiveAck(heard, counts, 0, Air{}.dial_offset_hz, width);
    return offered;
}

// An ACK at a uniform place in its window, from `seed`.
SentAck ackAtRandom(std::uint64_t seed) {
    sim::Random random(seed);
    return test::ackAt(static_cast<std::size_t>(random.uniform() * kAckWindow), seed);
}

}  // namespace

// The sync 20 dB under the data (10 dB, AWGN): the data's own symbols on Costas tones outweigh it
// at starts whole symbols late, and the ACK still decodes at its own start, whole and in
// sound-card pieces, the same event. Early in the window, where the most late starts compete.
ULTRA_TEST(anAckWhoseSyncFadedUnderItsDataDecodes) {
    for (std::size_t i = 0; i < 3; ++i) {
        SentAck sent = test::ackAt(i * (kAckWindow / 4), 57401 + i);
        fadeSync(sent, 20.0);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 57401 + i});
        const std::vector<AckEvent> whole = test::receive(sent, heard);
        const std::vector<AckEvent> pieces = test::receive(sent, heard, 480);
        CHECK(whole.size() == 1 && pieces.size() == 1);
        if (whole.size() != 1 || pieces.size() != 1) continue;
        CHECK(whole[0].decoded && whole[0].info == sent.infos[0]);
        CHECK(timingError(whole[0], sent, heard) <= 16.0);
        CHECK(pieces[0].decoded == whole[0].decoded && pieces[0].start == whole[0].start);
        CHECK(pieces[0].early == whole[0].early && pieces[0].attempts == whole[0].attempts);
    }
}

// An ACK at the window's last start, through ITU Moderate's two paths 1 ms apart at 15 dB: the
// channel delays the heard word, so its best-aligned start lies past the window's last, and a
// start a whole symbol early, aligned as well, must not outweigh it. Each of 10 decodes, timed
// within a search step (128 samples), whole and in sound-card pieces.
ULTRA_TEST(anAckAtTheWindowsLastStartDecodesThroughADelayedChannel) {
    for (std::uint64_t seed = 57470; seed < 57480; ++seed) {
        const SentAck sent = test::ackAt(kAckWindow, seed);
        const Heard heard = test::overTheAir(
            sent.audio, Air{.snr_db = 15.0, .fading = sim::kItuModerate, .seed = seed});
        const std::vector<AckEvent> whole = test::receive(sent, heard);
        const std::vector<AckEvent> pieces = test::receive(sent, heard, 480);
        CHECK(whole.size() == 1 && pieces.size() == 1);
        if (whole.size() != 1 || pieces.size() != 1) continue;
        CHECK(whole[0].decoded && whole[0].info == sent.infos[0]);
        CHECK(timingError(whole[0], sent, heard) <= 128.0);
        CHECK(pieces[0].decoded == whole[0].decoded && pieces[0].start == whole[0].start);
    }
}

// The word sets the timing and the event is the same whatever the pushes' sizes (1, 480 and 4096
// samples, and all at once): an ACK whose sync is 20 dB under its data, a quarter into its window
// at 10 dB (AWGN); at the window's last start through ITU Moderate at 15 dB, where its best word
// lies past the window's last start; and heard at the end of the word timing's reach past it (256
// samples, AWGN 10 dB), where its best word is the last start weighed. A decision reads every word
// up to the word timing's reach past its sync, within the window's, and waits for the last of them
// with no slack: one that came sooner would decide on fewer words, or on unread samples, in short
// pushes.
ULTRA_TEST(theWordsTimingIsTheSameWhateverThePushes) {
    const std::array<std::size_t, 3> offsets{kAckWindow / 4, kAckWindow, kAckWindow + 256};
    const std::array<Air, 3> airs{Air{.snr_db = 10.0, .seed = 57481},
                                  Air{.snr_db = 15.0, .fading = sim::kItuModerate, .seed = 57482},
                                  Air{.snr_db = 10.0, .seed = 57483}};
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        SentAck sent = test::ackAt(offsets[i], airs[i].seed);
        fadeSync(sent, 20.0);
        const Heard heard = test::overTheAir(sent.audio, airs[i]);
        const std::vector<AckEvent> whole = test::receive(sent, heard);
        CHECK(whole.size() == 1);
        if (whole.size() != 1) continue;
        CHECK(whole[0].decoded && timingError(whole[0], sent, heard) <= 128.0);
        for (const std::size_t chunk : {std::size_t{1}, std::size_t{480}, std::size_t{4096}}) {
            const std::vector<AckEvent> pieces = test::receive(sent, heard, chunk);
            CHECK(pieces.size() == 1);
            if (pieces.size() != 1) continue;
            CHECK(pieces[0].decoded == whole[0].decoded && pieces[0].start == whole[0].start);
            CHECK(pieces[0].early == whole[0].early && pieces[0].attempts == whole[0].attempts);
        }
    }
}

// ITU Poor at 15 dB: the channel decorrelates within the ACK (1 Hz Doppler), so a fade over the
// sync under strong data is common; every one of 40 ACKs at uniform places decodes.
ULTRA_TEST(acksOverPoorFadingDecodes) {
    std::size_t decoded = 0;
    for (std::uint64_t seed = 57401; seed < 57441; ++seed) {
        const SentAck sent = ackAtRandom(seed);
        const Heard heard = test::overTheAir(
            sent.audio, Air{.snr_db = 15.0, .fading = sim::kItuPoor, .seed = seed});
        const std::vector<AckEvent> events = test::receive(sent, heard);
        decoded += events.size() == 1 && events[0].decoded ? 1 : 0;
    }
    std::printf("ITU Poor 15 dB: %zu of 40 decoded\n", decoded);
    CHECK(decoded == 40);
}

// Under wire's check: a mismatched call's ACK (sealed under another call's key), its sync faded
// under its data, is refused, found at its own start, and decoded once: an early decode at a later
// sync names the same word and is not run again. Noise alone over 100 windows accepts nothing, and
// decodes once a window plus at most the early bound's share (0.05: noise alone clears the bound
// at a start with probability 0.05 / starts, rx.md), in sound-card pieces.
ULTRA_TEST(aMismatchedCallOrNoiseAcceptsNothing) {
    const std::uint32_t call_key = wire::ackKey(kPairKey, 1);
    const wire::AckWord word{.type = wire::AckType::Ack,
                             .group = 3,
                             .frame_mask = 0,
                             .rung = kNoRung,
                             .drive = wire::DriveAdvice::Hold,
                             .move_epoch = 0};
    const std::array<std::uint8_t, wire::kAckBlockBytes> other =
        wire::sealAck(word, wire::ackKey(kPairKey, 2));
    SentAck sent = test::ackOf({other.begin(), other.end()}, 0);
    fadeSync(sent, 20.0);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 57450});
    const std::vector<AckEvent> refused = test::receiveAck(heard, test::ackUnder(call_key), 480);
    CHECK(refused.size() == 1);
    if (refused.size() == 1) {
        CHECK(!refused[0].decoded && refused[0].attempts == 1);
        CHECK(timingError(refused[0], sent, heard) <= 16.0);
    }
    constexpr std::size_t kWindows = 100;
    std::fill(sent.audio.begin(), sent.audio.end(), 0.0F);
    std::size_t accepted = 0;
    std::size_t decodes = 0;
    for (std::uint64_t w = 0; w < kWindows; ++w) {
        const Heard noise = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 57460 + w});
        const std::vector<AckEvent> events =
            test::receiveAck(noise, test::ackUnder(call_key), 4800);
        CHECK(events.size() == 1);
        if (events.size() != 1) continue;
        accepted += events[0].decoded ? 1 : 0;
        decodes += events[0].attempts;
    }
    std::printf("noise windows %zu: accepted %zu, decodes %zu\n", kWindows, accepted, decodes);
    CHECK(accepted == 0);
    CHECK(static_cast<double>(decodes) <= 1.05 * static_cast<double>(kWindows));
}

// Noise alone offers the check no more blocks from a window searched whole than from a window of
// one start, where the search picks no data but the word timing's 256 samples either side. The best
// word of a whole window of noise is where its data look most like symbols, and the decoder offers
// more blocks there (rx.md), so on noise alone the timing must not be the word's. Both windows
// decide early with the same chance (0.05), so their means compare as they are: over 200 windows,
// paired by noise, within two standard errors of the difference.
ULTRA_TEST(noiseAloneOffersNoMoreBlocksThanWhereNothingIsPicked) {
    constexpr std::size_t kWindows = 200;
    const std::vector<float> silence(test::ackAt(0, 1).audio.size(), 0.0F);
    double sum = 0.0;
    double squares = 0.0;
    std::size_t whole = 0;
    std::size_t one = 0;
    for (std::uint64_t w = 0; w < kWindows; ++w) {
        const Heard noise = test::overTheAir(silence, Air{.snr_db = 10.0, .seed = 57401 + w});
        const std::size_t searched = blocksOffered(noise, kAckWindow);
        const std::size_t single = blocksOffered(noise, 0);
        const double excess = static_cast<double>(searched) - static_cast<double>(single);
        sum += excess;
        squares += excess * excess;
        whole += searched;
        one += single;
    }
    const double n = static_cast<double>(kWindows);
    const double mean = sum / n;
    const double error = std::sqrt((squares / n - mean * mean) / (n - 1.0));
    std::printf(
        "noise: %.2f blocks a window searched whole, %.2f at one start; difference %.2f, "
        "standard error %.2f\n",
        static_cast<double>(whole) / n, static_cast<double>(one) / n, mean, error);
    CHECK(mean <= 2.0 * error);
}

// The AWGN floor: at -14 dB each of 40 ACKs is timed within half a symbol, where a receiver timed
// on its sync alone puts 6 of these whole symbols off; at -12 dB at least 36 of 40 decode. Over
// 4,000 ACKs 34 are not timed and 3,337 not decoded at -14 dB, none and 137 at -12 dB.
ULTRA_TEST(theFloorKeepsItsTimingAndItsDecodes) {
    constexpr std::uint64_t kFirst = 57681;
    std::size_t timed = 0;
    std::size_t decoded = 0;
    for (std::uint64_t seed = kFirst; seed < kFirst + 40; ++seed) {
        const SentAck sent = ackAtRandom(seed);
        const Heard weak = test::overTheAir(sent.audio, Air{.snr_db = -14.0, .seed = seed});
        const std::vector<AckEvent> lost = test::receive(sent, weak);
        timed += lost.size() == 1 && timingError(lost[0], sent, weak) <= 0.5 * kSymbol ? 1 : 0;
        const Heard floor = test::overTheAir(sent.audio, Air{.snr_db = -12.0, .seed = seed});
        const std::vector<AckEvent> events = test::receive(sent, floor);
        decoded += events.size() == 1 && events[0].decoded ? 1 : 0;
    }
    std::printf("floor: -14 dB timed %zu of 40, -12 dB decoded %zu of 40\n", timed, decoded);
    CHECK(timed == 40);
    CHECK(decoded >= 36);
}

}  // namespace ultra::rx
