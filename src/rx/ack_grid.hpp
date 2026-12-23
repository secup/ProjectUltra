#pragma once

// The tone ACK search's grid and a symbol's energy in the word: shared by AckReceiver's search
// (ack_receiver.cpp) and its reads of the stream (ack_receiver_read.cpp).

#include <algorithm>
#include <cstddef>
#include <span>

#include "base/sample_time.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"

namespace ultra::rx::ack_grid {

inline constexpr auto kTones = static_cast<std::size_t>(phy::kFsk16Tones);
// The search steps an eighth of a symbol: the sync's energy is down at most ~0.5 dB half a step
// off, and the word timing refines it.
inline constexpr std::size_t kPerSymbol = 8;
inline constexpr std::size_t kSyncSpan =
    (phy::kAckSyncSymbols - 1) * kPerSymbol;  // positions past a start
// The word timing reaches two search steps either side of the best word's start: past a start that
// covers the channel's delay spread (2 ms design: 96 samples) and half a step.
inline constexpr std::size_t kRefineSteps = 2;

// The steps in samples, a band's symbol setting them: wideband 128, 16 and 256.
struct Steps {
    SampleTime symbol;
    SampleTime search;
    SampleTime refine;       // the word timing's
    SampleTime refine_span;  // its reach
};

constexpr Steps stepsOf(const phy::ToneBank& bank) {
    const auto symbol = static_cast<SampleTime>(bank.symbol_samples);
    const SampleTime search = symbol / static_cast<SampleTime>(kPerSymbol);
    return {.symbol = symbol,
            .search = search,
            .refine = search / 8,
            .refine_span = static_cast<SampleTime>(kRefineSteps) * search};
}

// A symbol's energy in the word: a sync symbol's on its own tone; a data symbol's on its strongest,
// its bits unknown until decoded (the likelihood's max over the 16 tones it may be).
inline double symbolEnergy(std::size_t symbol, std::span<const double> energies,
                           std::span<const int> sync_tones) {
    return symbol < sync_tones.size() ? energies[static_cast<std::size_t>(sync_tones[symbol])]
                                      : *std::max_element(energies.begin(), energies.end());
}

}  // namespace ultra::rx::ack_grid
