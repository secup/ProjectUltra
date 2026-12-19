// AckReceiver's reads of the stream: a decode at a timing, the timing's refinement, one symbol's
// tones, and the history they read from (the search itself is ack_receiver.cpp's).

#include <algorithm>
#include <cassert>
#include <complex>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "phy/ack_tone.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/ack_grid.hpp"
#include "rx/ack_receiver.hpp"

namespace ultra::rx {

using ack_grid::kRefineSpan;
using ack_grid::kRefineStep;
using ack_grid::kSymbol;
using ack_grid::kTones;
using ack_grid::symbolEnergy;
using ack_grid::toneBin;

// The word at `start`, refined on the whole word up to `latest` (the latest start whose word has
// arrived) and decoded under the window's acceptance.
AckEvent AckReceiver::decodeAt(const AckWindow& window, SampleTime start, SampleTime latest,
                               double sync) {
    AckEvent event{.start = refine(start, latest),
                   .sync = sync,
                   .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                   .outcome = {fec::DecodeStop::NoEnergy, 0, 0.5F}};
    const phy::SymbolGrid grid{
        .first = static_cast<double>(
            indexOf(event.start + static_cast<SampleTime>(phy::kAckSyncSymbols) * kSymbol)),
        .stride = static_cast<double>(kSymbol),
        .count = code_.air_bits / static_cast<std::size_t>(phy::kFsk16BitsPerSymbol)};
    const phy::FrameQuality quality = demodulator_.demodulate(history_, grid, window.cfo_hz, llrs_);
    event.carrier_snr_db = phy::carrierSnrDb(quality.signal_per_bin, quality.noise_per_bin);
    std::vector<std::uint8_t> info(fec::infoBytes(code_));
    event.outcome = CheckedDecoder{codecs_[codec_], window.accepts}.decode(llrs_, info);
    event.decoded = event.outcome.stop == fec::DecodeStop::Accepted;
    if (event.decoded) {
        event.info = std::move(info);
        event.end = event.start + static_cast<SampleTime>(phy::ackSamples(code_.air_bits));
    }
    return event;
}

// The timing within two search steps of `start`, and not past `latest`, that holds the most of the
// word's energy (symbolEnergy), in 16-sample steps.
SampleTime AckReceiver::refine(SampleTime start, SampleTime latest) {
    double best_energy = -1.0;
    SampleTime best = start;
    for (SampleTime d = -kRefineSpan; d <= kRefineSpan && start + d <= latest; d += kRefineStep) {
        double energy = 0.0;
        for (std::size_t k = 0; k < word_symbols_; ++k) {
            readSymbol(start + d + static_cast<SampleTime>(k) * kSymbol, energies_, false);
            energy += symbolEnergy(k, energies_, sync_tones_);
        }
        if (energy > best_energy) {
            best_energy = energy;
            best = start + d;
        }
    }
    return best;
}

// One symbol from stream sample `at`, mixed by the window's -CFO: its tones' energies, and (for the
// search's noise) the bins between neighbouring tones into gaps_, unless the symbol is digital
// silence (the only absolute test: every sample exactly zero).
void AckReceiver::readSymbol(SampleTime at, std::span<double> energies, bool keep_gaps) {
    const std::size_t first = indexOf(at);
    assert(first + work_.size() <= history_.size());
    bool silent = true;
    for (std::size_t n = 0; n < work_.size(); ++n) {
        silent = silent && history_[first + n] == dsp::Complex(0.0F, 0.0F);
        work_[n] = history_[first + n] * mixer_[n];
    }
    fft_.forward(work_);
    keep_gaps = keep_gaps && !silent;
    for (std::size_t tone = 0; tone < kTones; ++tone) {
        const std::size_t bin = toneBin(tone);
        energies[tone] = std::norm(std::complex<double>(work_[bin]));
        for (std::size_t gap = 1; keep_gaps && tone + 1 < kTones && gap < toneBin(1) - toneBin(0);
             ++gap)
            gaps_.push_back(std::norm(std::complex<double>(work_[bin + gap])));
    }
}

std::size_t AckReceiver::indexOf(SampleTime stream_sample) const {
    const SampleTime index =
        stream_sample + static_cast<SampleTime>(analytic_.delaySamples()) - history_start_;
    assert(index >= 0);
    return static_cast<std::size_t>(index);
}

// Keeps what a pending window may read (from its search's earliest refined start, which a late
// interval is after) or, idle, what a window opened kIdleHistory back may: the refinement reads
// kRefineSpan before its first search step. Drops a second or more at a time.
void AckReceiver::trimHistory() {
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    SampleTime keep_from = stream_end_ - kIdleHistory - kRefineSpan;
    if (window_) keep_from = std::min(keep_from, scan_.from - kRefineSpan);
    const SampleTime drop = keep_from + delay - history_start_;
    if (drop < static_cast<SampleTime>(kSampleRateHz)) return;
    history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(drop));
    history_start_ += drop;
}

}  // namespace ultra::rx
