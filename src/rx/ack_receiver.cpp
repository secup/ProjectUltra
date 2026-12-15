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
#include "rx/analytic_design.hpp"

namespace ultra::rx {

namespace {

constexpr auto kSymbol = static_cast<SampleTime>(phy::kRobustSymbolSamples);
constexpr auto kTones = static_cast<std::size_t>(phy::kFsk16Tones);
// The search steps an eighth of a symbol: the sync's energy is down at most ~0.5 dB half a step
// off, and the word timing refines it.
constexpr SampleTime kSearchStep = kSymbol / 8;
constexpr auto kPerSymbol = static_cast<std::size_t>(kSymbol / kSearchStep);
constexpr std::size_t kSyncSpan =
    (phy::kAckSyncSymbols - 1) * kPerSymbol;  // positions past a start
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

// The chance that a window of noise alone decides early at all: then it decodes twice at most
// where it decoded once, so the check's false accepts on noise rise by at most this share.
constexpr double kEarlyChance = 0.05;

// P(Gamma(k, 1) > t) = e^-t sum_{i<k} t^i / i!: the sync statistic's tail on noise alone.
double gammaTail(std::size_t k, double t) {
    double term = std::exp(-t);
    double sum = term;
    for (std::size_t i = 1; i < k; ++i) {
        term *= t / static_cast<double>(i);
        sum += term;
    }
    return sum;
}

// The statistic noise alone exceeds at one start with probability kEarlyChance / starts, so at any
// of the window's starts with probability at most kEarlyChance (Bonferroni: neighbouring starts
// overlap, and the window's maximum behaves as fewer independent ones; rx.md).
double earlyBound(std::size_t starts) {
    const double tail = kEarlyChance / static_cast<double>(std::max<std::size_t>(starts, 1));
    double low = 0.0;
    double high = 1000.0;
    for (int i = 0; i < 64; ++i) {
        const double middle = 0.5 * (low + high);
        (gammaTail(phy::kAckSyncSymbols, middle) > tail ? low : high) = middle;
    }
    return high;
}

double carrierSnrDb(const phy::FrameQuality& quality) {
    if (quality.noise_per_bin <= 0.0) return -std::numeric_limits<double>::infinity();
    return dbFromPowerRatio(std::max(0.0, quality.signal_per_bin) / quality.noise_per_bin);
}

}  // namespace

AckReceiver::AckReceiver(fec::CodeSpec code)
    : code_(code),
      codec_(code),
      analytic_(kReceiverAnalytic, kSampleRateHz),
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
    for (std::size_t n = 0; n < mixer_.size(); ++n) {
        const double phase =
            -2.0 * std::numbers::pi * window_->cfo_hz * static_cast<double>(n) / kSampleRateHz;
        mixer_[n] =
            dsp::Complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    // The history kept bounds the first start: the window is searched whole if opened within
    // kIdleHistory, and from the oldest sample the word timing can read otherwise.
    const SampleTime oldest = history_start_ - static_cast<SampleTime>(analytic_.delaySamples());
    scan_ = {};
    scan_.from = std::max(window_->from, oldest + kRefineSpan);
    const SampleTime to = std::max(scan_.from, window_->to);
    scan_.starts = static_cast<std::size_t>((to - scan_.from) / kSearchStep) + 1;
    scan_.positions = scan_.starts + kSyncSpan;
    scan_.energies.assign(scan_.positions * kTones, 0.0);
    scan_.bound = earlyBound(scan_.starts);
    gaps_.clear();
}

SampleTime AckReceiver::decisionLag() const {
    return static_cast<SampleTime>(analytic_.delaySamples()) + kRefineSpan;
}

void AckReceiver::push(std::span<const float> audio, std::vector<AckEvent>& events) {
    block_.resize(audio.size());
    analytic_.process(audio, block_);
    history_.insert(history_.end(), block_.begin(), block_.end());
    stream_end_ += static_cast<SampleTime>(audio.size());
    if (window_) {
        const AckWindow& window = *window_;
        readArrived();
        std::optional<AckEvent> event = advance(window);
        const auto ack = static_cast<SampleTime>(phy::ackSamples(code_.air_bits));
        if (!event && stream_end_ >= window.to + ack + decisionLag()) event = decide(window);
        if (event) {
            events.push_back(std::move(*event));
            window_.reset();
        }
    }
    trimHistory();
}

SampleTime AckReceiver::startOf(std::size_t start) const {
    return scan_.from + static_cast<SampleTime>(start) * kSearchStep;
}

// Reads every search position whose symbol has arrived, keeping its noise bins in position order.
void AckReceiver::readArrived() {
    Scan& s = scan_;
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    while (s.read < s.positions && startOf(s.read) + delay + kSymbol <= stream_end_) {
        readSymbol(startOf(s.read), std::span(s.energies).subspan(s.read * kTones, kTones), true);
        s.gap_end.push_back(gaps_.size());
        ++s.read;
    }
}

// The starts in the order the stream completes their syncs, each pending start's word decoded at
// the sample it ends (plus the lag), before any start the stream completes later: the same
// decisions whatever the pushes' sizes. An early decode the check refuses is kept, and only a
// later, higher maximum above the bound is decoded early again.
std::optional<AckEvent> AckReceiver::advance(const AckWindow& window) {
    Scan& s = scan_;
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    while (s.summed < s.starts && s.summed + kSyncSpan < s.read) {
        const SampleTime arrives =
            startOf(s.summed) + static_cast<SampleTime>(phy::kAckSyncSymbols) * kSymbol + delay;
        if (std::optional<AckEvent> event = attemptBy(window, arrives)) return event;
        sum(s.summed++);
    }
    return attemptBy(window, stream_end_);
}

// The pending start's early decode, if its word has ended, plus the lag, by `now`.
std::optional<AckEvent> AckReceiver::attemptBy(const AckWindow& window, SampleTime now) {
    Scan& s = scan_;
    const auto ack = static_cast<SampleTime>(phy::ackSamples(code_.air_bits));
    if (!s.pending || startOf(*s.pending) + ack + decisionLag() > now) return std::nullopt;
    const std::size_t start = *s.pending;
    s.pending.reset();
    AckEvent event =
        decodeAt(window, startOf(start), statistic(s.best_sum, s.gap_end[start + kSyncSpan]));
    event.early = true;
    event.attempts = ++s.attempts;
    if (event.decoded) return event;
    s.refused = std::move(event);
    s.refused_start = start;
    return std::nullopt;
}

// A start's sync energy; a new maximum pends if its statistic, on the noise read through its sync,
// clears the bound.
void AckReceiver::sum(std::size_t start) {
    Scan& s = scan_;
    const std::array<int, phy::kAckSyncSymbols> tones = phy::ackSyncTones();
    double sum = 0.0;
    for (std::size_t k = 0; k < tones.size(); ++k)
        sum += s.energies[(start + k * kPerSymbol) * kTones + static_cast<std::size_t>(tones[k])];
    if (!(sum > s.best_sum)) return;
    s.best_sum = sum;
    s.best = start;
    if (statistic(sum, s.gap_end[start + kSyncSpan]) > s.bound)
        s.pending = start;
    else
        s.pending.reset();
}

// The sync energy over the noise per bin: the median of the first `gaps` noise bins over ln 2
// (the median of an exponential law). Infinite with no noise read (digital silence) but energy.
double AckReceiver::statistic(double sum, std::size_t gaps) const {
    if (gaps == 0) return sum > 0.0 ? std::numeric_limits<double>::infinity() : 0.0;
    median_.assign(gaps_.begin(), gaps_.begin() + static_cast<std::ptrdiff_t>(gaps));
    const auto middle = median_.begin() + static_cast<std::ptrdiff_t>(gaps / 2);
    std::nth_element(median_.begin(), middle, median_.end());
    const double noise = *middle / std::numbers::ln2;
    return noise > 0.0 ? sum / noise : std::numeric_limits<double>::infinity();
}

// At the window's latest: the best start of the whole window, refined on the whole word and
// decoded there, unless it is the one an early decode was refused at. The search always decodes
// its best timing: the block's check, not a threshold, decides (docs/design/rx.md).
AckEvent AckReceiver::decide(const AckWindow& window) {
    Scan& s = scan_;
    while (s.summed < s.starts && s.summed + kSyncSpan < s.read)
        sum(s.summed++);
    if (gaps_.empty()) {  // digital silence: nothing heard
        return {.start = s.from,
                .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                .outcome = {fec::DecodeStop::NoEnergy, 0, 0.5F},
                .attempts = s.attempts};
    }
    const double sync = statistic(s.best_sum, gaps_.size());
    if (s.refused && s.refused_start == s.best) {
        AckEvent event = std::move(*s.refused);
        event.sync = sync;
        event.early = false;
        return event;
    }
    AckEvent event = decodeAt(window, startOf(s.best), sync);
    event.attempts = ++s.attempts;
    return event;
}

// The word at the sync's start `start`, refined on the whole word and decoded under the window's
// acceptance.
AckEvent AckReceiver::decodeAt(const AckWindow& window, SampleTime start, double sync) {
    AckEvent event{.start = refine(start),
                   .sync = sync,
                   .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                   .outcome = {fec::DecodeStop::NoEnergy, 0, 0.5F}};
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
