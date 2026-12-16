// The tone ACK on the air: its length, its peak, and a round trip from the word to the word.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "tx/ack_tx.hpp"
#include "tx/peak_control.hpp"
#include "wire/ack_word.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr std::uint32_t kKey = 0x5EA1ED42U;

constexpr wire::AckWord kWord{.type = wire::AckType::Ack,
                              .group = 37,
                              .frame_mask = 0x0B05,
                              .rung = RungCode{2},
                              .drive = wire::DriveAdvice::Down,
                              .move_epoch = 3};

std::vector<dsp::Complex> analyticOf(std::vector<float> audio, std::size_t& delay) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    delay = filter.delaySamples();
    audio.resize(audio.size() + delay, 0.0F);
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    return analytic;
}

// The word a receiver that knows where the sync starts reads, under `key`.
std::optional<wire::AckWord> readBack(const std::vector<float>& audio, std::uint32_t key) {
    std::size_t delay = 0;
    const std::vector<dsp::Complex> analytic = analyticOf(audio, delay);
    const phy::SymbolGrid grid{
        .first = static_cast<double>(kAckLeadSamples + delay +
                                     phy::kAckSyncSymbols * phy::kRobustSymbolSamples),
        .stride = static_cast<double>(phy::kRobustSymbolSamples),
        .count = kAckCode.air_bits / 4};
    std::vector<float> llrs(kAckCode.air_bits);
    phy::Fsk16Demodulator().demodulate(analytic, grid, 0.0, llrs);
    std::array<std::uint8_t, wire::kAckBlockBytes> block{};
    const fec::DecodeOutcome out =
        fec::Codec(kAckCode).decode(llrs, {wire::ackAccepts, &key}, block);
    if (out.stop != fec::DecodeStop::Accepted) return std::nullopt;
    return wire::openAck(block);
}

}  // namespace

// The tone ACK has its own constant envelope, independent of the robust data modem table.
ULTRA_TEST(theToneAckKeepsItsBandAndUnityClip) {
    std::vector<std::uint8_t> air(kAckCode.air_bits / 8);
    const auto block = wire::sealAck(kWord, kKey);
    fec::Codec(kAckCode).encode(block, air);
    std::vector<float> tones;
    phy::ackModulate(phy::airBitsOf(air, kAckCode.air_bits), 1.0, tones);
    constexpr PeakControl kControl{
        .low_hz = 300.0, .high_hz = 2700.0, .clip_ratio = 1.0, .iterations = 4};
    CHECK(renderAck(kWord, kKey, kPeak) == controlPeak(tones, kControl, kPeak).samples);
}

// Samples of renderAck at cde692b5 (MSVC Release), across the lead, sync, word and tail.
// Allow the float FFT's platform rounding, as for robust PHY soft bits.
ULTRA_TEST(theToneAckKeepsItsRecordedSamples) {
    const auto audio = renderAck(kWord, kKey, kPeak);
    CHECK(audio.size() == 75776);
    if (audio.size() != 75776) return;
    constexpr double kTolerance = 1e-5;
    CHECK_NEAR(audio[943], -0.01278324239, kTolerance);
    CHECK_NEAR(audio[1131], -0.2286414206, kTolerance);
    CHECK_NEAR(audio[5439], 0.2911602259, kTolerance);
    CHECK_NEAR(audio[13312], 0.4196759164, kTolerance);
    CHECK_NEAR(audio[13731], -0.07794265449, kTolerance);
    CHECK_NEAR(audio[32105], 0.4747509658, kTolerance);
    CHECK_NEAR(audio[58411], 0.1496473104, kTolerance);
    CHECK_NEAR(audio[74613], 0.01007645577, kTolerance);
    CHECK_NEAR(audio[74752], 0.2181555033, kTolerance);
    CHECK_NEAR(audio[75147], -0.0006986862281, kTolerance);
}

ULTRA_TEST(anAcksLengthIsItsLeadInSymbolsAndTail) {
    const std::vector<float> audio = renderAck(kWord, kKey, kPeak);
    CHECK(static_cast<SampleTime>(audio.size()) == renderedAckSamples());
    CHECK(renderedAckSamples() == 73728 + 2048);  // 72 symbols of 1024, the lead-in and tail
    CHECK(kAckCode.info_bits == 56 && kAckCode.air_bits == 240);
}

ULTRA_TEST(theSyncAndTheEndFollowFromTheAudiosStart) {
    // Codex on #131: rx times the sync, link bounds the audio. Audio keyed at a sample s puts its
    // sync at s + the lead and its end at s + the rendered length.
    constexpr SampleTime kAudioStart = 72960;  // the latest a link window [0, 72,960] allows
    constexpr SampleTime kSync = ackSyncOfAudioStart(kAudioStart);
    // A compile-time fact: MSVC 19.44 refuses a constant CHECK (C4127).
    static_assert(kSync == 73984);
    CHECK(ackEndOfSync(kSync) == kAudioStart + renderedAckSamples());
    CHECK(ackEndOfSync(kSync) - kSync == 74752);
    // The rendered audio's sync really starts there: its first lead-in samples are quieter than
    // its sync's first symbol.
    const std::vector<float> audio = renderAck(kWord, kKey, kPeak);
    double lead = 0.0;
    double first = 0.0;
    for (std::size_t n = 0; n < kAckLeadSamples / 2; ++n)
        lead = std::max(lead, std::abs(static_cast<double>(audio[n])));
    for (std::size_t n = kAckLeadSamples; n < kAckLeadSamples + 1024; ++n)
        first = std::max(first, std::abs(static_cast<double>(audio[n])));
    CHECK(lead < 0.1 * first);
}

ULTRA_TEST(anAckLeavesAtThePeak) {
    std::size_t delay = 0;
    double largest = 0.0;
    for (const dsp::Complex& z : analyticOf(renderAck(kWord, kKey, kPeak), delay))
        largest = std::max(largest, static_cast<double>(std::abs(z)));
    CHECK(std::abs(largest - kPeak) < 0.01 * kPeak);
}

ULTRA_TEST(anAckRoundTripsToItsWordUnderItsKey) {
    const std::vector<float> audio = renderAck(kWord, kKey, kPeak);
    const std::optional<wire::AckWord> word = readBack(audio, kKey);
    CHECK(word.has_value() && *word == kWord);
    CHECK(!readBack(audio, kKey ^ 0x1U).has_value());  // another call's key refuses it
}

}  // namespace ultra::tx
