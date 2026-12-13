#include "rx/ack_receiver.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <utility>

#include "base/units.hpp"
#include "phy/ack_tone.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::rx {

namespace {

constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};
constexpr auto kSymbol = static_cast<SampleTime>(phy::kRobustSymbolSamples);
constexpr auto kTones = static_cast<std::size_t>(phy::kFsk16Tones);
// The search steps an eighth of a symbol: the sync's energy is down at most ~0.5 dB half a step
// off, and the word timing refines it.
constexpr SampleTime kSearchStep = kSymbol / 8;
// The word timing: 16-sample steps, two search steps either side of the sync's best.
constexpr SampleTime kRefineStep = 16;
constexpr SampleTime kRefineSpan = 2 * kSearchStep;

std::size_t toneBin(std::size_t tone) {
    return static_cast<std::size_t>(phy::kFsk16FirstBin) +
           static_cast<std::size_t>(phy::kFsk16SpacingBins) * tone;
}

bool callAcceptance(std::span<const std::uint8_t> info, const void* context) {
    return (*static_cast<const Acceptance*>(context))(info);
}

double carrierSnrDb(const phy::FrameQuality& quality) {
    if (quality.noise_per_bin <= 0.0) return -std::numeric_limits<double>::infinity();
    return dbFromPowerRatio(std::max(0.0, quality.signal_per_bin) / quality.noise_per_bin);
}

}  // namespace

AckReceiver::AckReceiver(fec::CodeSpec code)
    : code_(code),
      codec_(code),
      analytic_(kAnalytic, kSampleRateHz),
      fft_(phy::kRobustSymbolSamples),
      mixer_(phy::kRobustSymbolSamples),
      work_(phy::kRobustSymbolSamples),
      energies_(kTones),
      llrs_(code.air_bits) {
    assert(code.air_bits % static_cast<std::size_t>(phy::kFsk16BitsPerSymbol) == 0);
}

void AckReceiver::expect(AckWindow window) {
    assert(window.from <= window.to);
    window_ = std::move(window);
}

SampleTime AckReceiver::decisionLag() const {
    return static_cast<SampleTime>(analytic_.delaySamples()) + kRefineSpan;
}

void AckReceiver::push(std::span<const float> audio, std::vector<AckEvent>& events) {
    block_.resize(audio.size());
    analytic_.process(audio, block_);
    history_.insert(history_.end(), block_.begin(), block_.end());
    stream_end_ += static_cast<SampleTime>(audio.size());
    const auto ack = static_cast<SampleTime>(phy::ackSamples(code_.air_bits));
    if (window_ && stream_end_ >= window_->to + ack + decisionLag()) {
        events.push_back(decide(*window_));
        window_.reset();
    }
    trimHistory();
}

// The best sync in the window, refined on the whole word, then the word decoded there. The search
// always decodes its best timing: the block's check, not a threshold, decides (docs/design/rx.md).
AckEvent AckReceiver::decide(const AckWindow& window) {
    const SampleTime oldest = history_start_ - static_cast<SampleTime>(analytic_.delaySamples());
    const SampleTime from = std::max(window.from, oldest + kRefineSpan);
    const SampleTime to = std::max(from, window.to);
    for (std::size_t n = 0; n < mixer_.size(); ++n) {
        const double phase =
            -2.0 * std::numbers::pi * window.cfo_hz * static_cast<double>(n) / kSampleRateHz;
        mixer_[n] =
            dsp::Complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    AckEvent event{.decoded = false,
                   .info = {},
                   .start = from,
                   .sync = 0.0,
                   .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                   .outcome = {fec::DecodeStop::NoEnergy, 0, 0.5F}};
    if (!searchSync(from, to, event)) return event;  // digital silence: nothing heard
    event.start = refine(event.start);
    const phy::SymbolGrid grid{
        .first = static_cast<double>(
            indexOf(event.start + static_cast<SampleTime>(phy::kAckSyncSymbols) * kSymbol)),
        .stride = static_cast<double>(kSymbol),
        .count = code_.air_bits / static_cast<std::size_t>(phy::kFsk16BitsPerSymbol)};
    const phy::FrameQuality quality = demodulator_.demodulate(history_, grid, window.cfo_hz, llrs_);
    event.carrier_snr_db = carrierSnrDb(quality);
    std::vector<std::uint8_t> info(code_.info_bits / 8);
    event.outcome =
        codec_.decode(llrs_, {.accepts = callAcceptance, .context = &window.accepts}, info);
    event.decoded = event.outcome.stop == fec::DecodeStop::Accepted;
    if (event.decoded) event.info = std::move(info);
    return event;
}

// The best start from `from` to `to` by the Costas tones' energy, into `event.start`, and its sync
// statistic: that energy over the noise per bin, the median of the noise bins read over the window
// (over ln 2: the median of an exponential law). The start does not depend on the noise (one
// scale for the window), so a noise estimate that is unavailable never hides an ACK. Positions in
// digital silence (every bin exactly zero: a muted input, the peer keyed late) are no noise
// samples and leave the median; with none but those the window is empty: false. A window whose
// only sound is noiseless has an infinite statistic.
bool AckReceiver::searchSync(SampleTime from, SampleTime to, AckEvent& event) {
    constexpr auto kPerSymbol = static_cast<std::size_t>(kSymbol / kSearchStep);
    const auto steps = static_cast<std::size_t>((to - from) / kSearchStep) + 1;
    const std::size_t positions = steps + (phy::kAckSyncSymbols - 1) * kPerSymbol;
    std::vector<double> energies(positions * kTones);
    gaps_.clear();
    for (std::size_t j = 0; j < positions; ++j)
        readSymbol(from + static_cast<SampleTime>(j) * kSearchStep,
                   std::span(energies).subspan(j * kTones, kTones), true);
    if (gaps_.empty()) return false;
    const std::array<int, phy::kAckSyncSymbols> tones = phy::ackSyncTones();
    double best_sum = -1.0;
    for (std::size_t j = 0; j < steps; ++j) {
        double sum = 0.0;
        for (std::size_t k = 0; k < tones.size(); ++k)
            sum += energies[(j + k * kPerSymbol) * kTones + static_cast<std::size_t>(tones[k])];
        if (sum > best_sum) {
            best_sum = sum;
            event.start = from + static_cast<SampleTime>(j) * kSearchStep;
        }
    }
    const auto middle = gaps_.begin() + static_cast<std::ptrdiff_t>(gaps_.size() / 2);
    std::nth_element(gaps_.begin(), middle, gaps_.end());
    const double noise = *middle / std::numbers::ln2;
    event.sync = noise > 0.0 ? best_sum / noise : std::numeric_limits<double>::infinity();
    return true;
}

// The timing that holds the most of the word's energy: each sync symbol's own tone, each data
// symbol's strongest. The sync alone times the word poorly near the floor (12 symbols of 72).
SampleTime AckReceiver::refine(SampleTime start) {
    const std::array<int, phy::kAckSyncSymbols> tones = phy::ackSyncTones();
    const std::size_t symbols =
        tones.size() + code_.air_bits / static_cast<std::size_t>(phy::kFsk16BitsPerSymbol);
    double best_energy = -1.0;
    SampleTime best = start;
    for (SampleTime d = -kRefineSpan; d <= kRefineSpan; d += kRefineStep) {
        double energy = 0.0;
        for (std::size_t k = 0; k < symbols; ++k) {
            readSymbol(start + d + static_cast<SampleTime>(k) * kSymbol, energies_, false);
            energy += k < tones.size() ? energies_[static_cast<std::size_t>(tones[k])]
                                       : *std::max_element(energies_.begin(), energies_.end());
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

// Keeps what a pending window may read (from its earliest refined start) or, idle, what a window
// opened kIdleHistory back may: the refinement reads kRefineSpan before its first search step.
// Drops a second or more at a time.
void AckReceiver::trimHistory() {
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    SampleTime keep_from = stream_end_ - kIdleHistory - kRefineSpan;
    if (window_) keep_from = std::min(keep_from, window_->from - kRefineSpan);
    const SampleTime drop = keep_from + delay - history_start_;
    if (drop < static_cast<SampleTime>(kSampleRateHz)) return;
    history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(drop));
    history_start_ += drop;
}

}  // namespace ultra::rx
