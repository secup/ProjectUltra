// The tone ACK on the air: its length, its peak, and a round trip from the word to the word.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "tx/ack_tx.hpp"
#include "tx/band_filter.hpp"
#include "tx/peak_control.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr std::uint32_t kKey = 0x5EA1ED42U;

constexpr wire::AckWord kWord{.type = wire::AckType::Ack,
                              .group = 37,
                              .frame_mask = 0x0B04,
                              .rung = RungCode{2},
                              .drive = wire::DriveAdvice::Down,
                              .move_epoch = 3,
                              .next_short = true};

std::vector<dsp::Complex> analyticOf(std::vector<float> audio, std::size_t& delay) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    delay = filter.delaySamples();
    audio.resize(audio.size() + delay, 0.0F);
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    return analytic;
}

// The word a receiver that knows where the sync starts reads, under `key`.
std::optional<wire::AckWord> readBack(const std::vector<float>& audio, fec::CodeSpec code,
                                      std::uint32_t key, Band band = Band::Wide) {
    std::size_t delay = 0;
    const std::vector<dsp::Complex> analytic = analyticOf(audio, delay);
    const phy::ToneBank& bank = phy::toneBankOf(band);
    const phy::SymbolGrid grid{
        .first = static_cast<double>(kAckLeadSamples + delay +
                                     phy::kAckSyncSymbols * bank.symbol_samples),
        .stride = static_cast<double>(bank.symbol_samples),
        .count = code.air_bits / 4};
    std::vector<float> llrs(code.air_bits);
    phy::Fsk16Demodulator(bank).demodulate(analytic, grid, 0.0, llrs);
    std::array<std::uint8_t, wire::kAckBlockBytes> block{};
    const fec::DecodeOutcome out = fec::Codec(code).decode(llrs, {wire::ackAccepts, &key}, block);
    if (out.stop != fec::DecodeStop::Accepted) return std::nullopt;
    return wire::openAck(block);
}

}  // namespace

// The tone ACK has its own constant envelope, independent of the robust data modem table.
ULTRA_TEST(theToneAckKeepsItsBandAndUnityClip) {
    constexpr fec::CodeSpec kFullCode{.info_bits = 56, .air_bits = 240};
    std::vector<std::uint8_t> air(kFullCode.air_bits / 8);
    const auto block = wire::sealAck(kWord, kKey);
    fec::Codec(kFullCode).encode(block, air);
    std::vector<float> tones;
    phy::ackModulate(phy::airBitsOf(air, kFullCode.air_bits), 1.0, tones, Band::Wide);
    constexpr PeakControl kControl{
        .low_hz = 300.0, .high_hz = 2700.0, .clip_ratio = 1.0, .iterations = 4};
    CHECK(renderAck(Band::Wide, kWord, kKey, ackShapeFor(Band::Wide, kNoRung), kPeak) ==
          controlPeak(tones, kControl, kPeak).samples);
}

// Recorded full ACK across the lead, sync, word and tail.
// Allow the float FFT's platform rounding, as for robust PHY soft bits.
ULTRA_TEST(theToneAckKeepsItsRecordedSamples) {
    const auto audio = renderAck(Band::Wide, kWord, kKey, ackShapeFor(Band::Wide, kNoRung), kPeak);
    CHECK(audio.size() == 75776);
    if (audio.size() != 75776) return;
    constexpr double kTolerance = 1e-5;
    CHECK_NEAR(audio[943], -0.01272512693, kTolerance);
    CHECK_NEAR(audio[1131], -0.2284748703, kTolerance);
    CHECK_NEAR(audio[5439], 0.2911955416, kTolerance);
    CHECK_NEAR(audio[13312], 0.419773221, kTolerance);
    CHECK_NEAR(audio[13731], -0.07796242088, kTolerance);
    CHECK_NEAR(audio[32105], 0.4747440219, kTolerance);
    CHECK_NEAR(audio[58411], 0.1496711671, kTolerance);
    CHECK_NEAR(audio[74613], 0.01017933711, kTolerance);
    CHECK_NEAR(audio[74752], 0.2178352922, kTolerance);
    CHECK_NEAR(audio[75147], -0.0004885454546, kTolerance);
}

ULTRA_TEST(everyAcknowledgedRungTakesTheFullAck) {
    // Include kNoRung, unused wire codes and values outside the five-bit field.
    for (unsigned label = 0; label < 256; ++label) {
        const auto& shape = ackShapeFor(Band::Wide, RungCode{static_cast<std::uint8_t>(label)});
        CHECK(shape.code.info_bits == 56);
        CHECK(shape.code.air_bits == 240);
        CHECK(shape.rendered_samples == 75776);
        CHECK(shape.sync_to_end == 74752);
    }
}

ULTRA_TEST(anAcksLengthIsItsLeadInSymbolsAndTail) {
    const auto& candidate = shortAckShape(Band::Wide);
    CHECK(candidate.code.info_bits == 56);
    CHECK(candidate.code.air_bits == 120);
    // The same 12 sync tones, then 30 coded tones, plus the two 1024-sample ends.
    CHECK(candidate.rendered_samples == 42 * 1024 + 2048);
    CHECK(candidate.sync_to_end == 42 * 1024 + 1024);
    for (const auto& shape : {ackShapeFor(Band::Wide, kNoRung), candidate}) {
        const auto audio = renderAck(Band::Wide, kWord, kKey, shape, kPeak);
        CHECK(static_cast<SampleTime>(audio.size()) == shape.rendered_samples);
        CHECK(ackSyncOfAudioStart(0) + shape.sync_to_end == shape.rendered_samples);
    }
}

ULTRA_TEST(theSyncAndTheEndFollowFromTheAudiosStart) {
    // The receiver times the sync. Link bounds the audio. Audio keyed at a sample s puts its
    // sync at s + the lead and its end at s + the rendered length.
    constexpr SampleTime kAudioStart = 72960;  // the latest a link window [0, 72,960] allows
    constexpr SampleTime kSync = ackSyncOfAudioStart(kAudioStart);
    // A compile-time fact: MSVC 19.44 refuses a constant CHECK (C4127).
    static_assert(kSync == 73984);
    const auto& shape = ackShapeFor(Band::Wide, kNoRung);
    CHECK(kSync + shape.sync_to_end == kAudioStart + shape.rendered_samples);
    // The rendered audio's sync really starts there: its first lead-in samples are quieter than
    // its sync's first symbol.
    const std::vector<float> audio = renderAck(Band::Wide, kWord, kKey, shape, kPeak);
    double lead = 0.0;
    double first = 0.0;
    for (std::size_t n = 0; n < kAckLeadSamples / 2; ++n)
        lead = std::max(lead, std::abs(static_cast<double>(audio[n])));
    for (std::size_t n = kAckLeadSamples; n < kAckLeadSamples + 1024; ++n)
        first = std::max(first, std::abs(static_cast<double>(audio[n])));
    CHECK(lead < 0.1 * first);
}

ULTRA_TEST(anAckLeavesAtThePeak) {
    for (const auto& shape : {ackShapeFor(Band::Wide, kNoRung), shortAckShape(Band::Wide)}) {
        std::size_t delay = 0;
        double largest = 0.0;
        for (const dsp::Complex& z :
             analyticOf(renderAck(Band::Wide, kWord, kKey, shape, kPeak), delay))
            largest = std::max(largest, static_cast<double>(std::abs(z)));
        CHECK(std::abs(largest - kPeak) < 0.01 * kPeak);
    }
}

ULTRA_TEST(anAckRoundTripsToItsWordUnderItsKey) {
    for (const auto& shape : {ackShapeFor(Band::Wide, kNoRung), shortAckShape(Band::Wide)}) {
        const auto audio = renderAck(Band::Wide, kWord, kKey, shape, kPeak);
        const auto word = readBack(audio, shape.code, kKey);
        CHECK(word.has_value() && *word == kWord);
        CHECK(!readBack(audio, shape.code, kKey ^ 0x1U).has_value());
    }
}

// On the 500 Hz band the same coded word goes on tones twice as long: its length, its peak, its
// neighbours under the mask, and the word read back.
ULTRA_TEST(aNarrowAckIsTheSameWordOnItsBandsTones) {
    for (const auto& [shape, symbols] :
         {std::pair{ackShapeFor(Band::Narrow, kNoRung), 72}, {shortAckShape(Band::Narrow), 42}}) {
        CHECK(shape.sync_to_end == symbols * 2048 + 1024);
        const auto audio = renderAck(Band::Narrow, kWord, kKey, shape, kPeak);
        CHECK(static_cast<SampleTime>(audio.size()) == shape.rendered_samples);
        std::size_t delay = 0;
        double largest = 0.0;
        for (const dsp::Complex& z : analyticOf(audio, delay))
            largest = std::max(largest, static_cast<double>(std::abs(z)));
        CHECK(std::abs(largest - kPeak) < 0.01 * kPeak);
        CHECK(keepsMaskMargin(adjacentChannelDbc(audio, phy::kNarrowOfdm)));
        const auto word = readBack(audio, shape.code, kKey, Band::Narrow);
        CHECK(word.has_value() && *word == kWord);
    }
}

}  // namespace ultra::tx
