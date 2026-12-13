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
#include "phy/symbol_grid.hpp"
#include "tx/ack_tx.hpp"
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

ULTRA_TEST(anAcksLengthIsItsLeadInSymbolsAndTail) {
    const std::vector<float> audio = renderAck(kWord, kKey, kPeak);
    CHECK(static_cast<SampleTime>(audio.size()) == renderedAckSamples());
    CHECK(renderedAckSamples() == 73728 + 2048);  // 72 symbols of 1024, the lead-in and tail
    CHECK(kAckCode.info_bits == 56 && kAckCode.air_bits == 240);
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
