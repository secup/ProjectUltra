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
#include "rx/ack_grid.hpp"
#include "rx/analytic_design.hpp"

namespace ultra::rx {

namespace {

using ack_grid::kPerSymbol;
using ack_grid::kRefineSteps;
using ack_grid::kSyncSpan;
using ack_grid::kTones;
using ack_grid::symbolEnergy;

// Whether two starts are one timing: within the word timing's reach of each other, the refinement
// reads the same timings, so a decode refused at one is not run again at the other.
bool oneTiming(std::size_t a, std::size_t b) {
    return (a > b ? a - b : b - a) <= kRefineSteps;
}

// The chance that noise alone, anywhere in a window, clears a level: the sync's, which then decodes
// early, at most twice where it decoded once, so the check's false accepts on noise rise by at
// most this share; the word's, which then sets the timing (AckReceiver::timing).
constexpr double kNoiseChance = 0.05;

// The level noise alone exceeds at one start with probability kNoiseChance / starts, so at any of
// the window's starts with probability at most kNoiseChance (Bonferroni: neighbouring starts
// overlap, and the window's maximum behaves as fewer independent ones; rx.md).
double windowLevel(const ToneWordLaw& law, std::size_t starts) {
    return noiseLevel(law, kNoiseChance / static_cast<double>(std::max<std::size_t>(starts, 1)));
}

}  // namespace

AckReceiver::AckReceiver(Band band)
    : band_(band),
      bank_(phy::toneBankOf(band)),
      steps_(ack_grid::stepsOf(bank_)),
      sync_law_{.known = phy::kAckSyncSymbols, .unknown = 0, .tones = kTones},
      sync_tones_(phy::ackSyncTones()),
      analytic_(kReceiverAnalytic, kSampleRateHz),
      fft_(bank_.symbol_samples),
      demodulator_(bank_),
      mixer_(bank_.symbol_samples),
      work_(bank_.symbol_samples),
      energies_(kTones) {}

// The search's starts from `from`, every search step, to the word timing's reach past `to`.
std::size_t AckReceiver::startsOver(SampleTime from, SampleTime to) const {
    return static_cast<std::size_t>((std::max(from, to) + steps_.refine_span - from) /
                                    steps_.search) +
           1;
}

// A window's shape: its word's length and the word's law on noise, and the code's decoder, built
// the first time the code is met (windows of a call alternate between at most two shapes).
void AckReceiver::takeShape(fec::CodeSpec code) {
    assert(code.air_bits > 0 &&
           code.air_bits % static_cast<std::size_t>(phy::kFsk16BitsPerSymbol) == 0);
    const auto met = std::ranges::find_if(
        codecs_, [&](const fec::Codec& codec) { return codec.spec() == code; });
    codec_ = static_cast<std::size_t>(met - codecs_.begin());
    if (met == codecs_.end()) codecs_.emplace_back(code);
    code_ = code;
    word_symbols_ =
        phy::kAckSyncSymbols + code.air_bits / static_cast<std::size_t>(phy::kFsk16BitsPerSymbol);
    word_span_ = (word_symbols_ - 1) * kPerSymbol;
    word_law_ = {.known = phy::kAckSyncSymbols,
                 .unknown = word_symbols_ - phy::kAckSyncSymbols,
                 .tones = kTones};
    llrs_.assign(code.air_bits, 0.0F);
}

void AckReceiver::expect(AckWindow window) {
    assert(window.from <= window.to);
    assert(!window.late ||
           (window.from < window.late->from && window.late->from <= window.late->to));
    takeShape(window.code);
    window_ = std::move(window);
    for (std::size_t n = 0; n < mixer_.size(); ++n) {
        const double phase =
            -2.0 * std::numbers::pi * window_->cfo_hz * static_cast<double>(n) / kSampleRateHz;
        mixer_[n] =
            dsp::Complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
    }
    late_ = window_->late;
    late_after_ = std::numeric_limits<SampleTime>::max();
    SampleTime to = window_->to;
    std::size_t late_starts = 0;
    if (late_) {
        late_after_ = to + steps_.refine_span;  // the first interval's last start
        // Intervals whose starts meet are one search: no start searched twice, none between them.
        if (late_->from <= late_after_ + steps_.search) {
            to = std::max(to, late_->to);
            late_.reset();
        } else {
            late_starts = startsOver(late_->from, late_->to);
        }
    }
    openScan(window_->from, to, late_starts, 0);
}

// The search of the starts from `from` to `to` and the word timing's reach past it, its bounds
// counting `other` starts the window searches in its other interval (both are one window: noise
// alone clears them anywhere in either with probability at most kNoiseChance).
void AckReceiver::openScan(SampleTime from, SampleTime to, std::size_t other,
                           std::size_t attempts) {
    // The history kept bounds the first start: the window is searched whole if opened within
    // kIdleHistory, and from the oldest sample the word timing can read otherwise.
    const SampleTime oldest = history_start_ - static_cast<SampleTime>(analytic_.delaySamples());
    scan_ = {};
    scan_.attempts = attempts;
    scan_.from = std::max(from, oldest + steps_.refine_span);
    // The starts run past the last by the word timing's reach, which the decision lag holds: the
    // channel delays the heard word, and an ACK at `to` is best aligned past it.
    scan_.last = std::max(scan_.from, to) + steps_.refine_span;
    scan_.starts = startsOver(scan_.from, to);
    scan_.positions = scan_.starts + word_span_;
    scan_.sync_positions = scan_.starts + kSyncSpan;
    scan_.energies.assign(scan_.positions * kTones, 0.0);
    scan_.words.reserve(scan_.starts);
    scan_.bound = windowLevel(sync_law_, scan_.starts + other);
    scan_.word_bound = windowLevel(word_law_, scan_.starts + other);
    gaps_.clear();
}

SampleTime AckReceiver::decisionLag() const {
    return static_cast<SampleTime>(analytic_.delaySamples()) + steps_.refine_span;
}

void AckReceiver::push(std::span<const float> audio, std::vector<AckEvent>& events) {
    block_.resize(audio.size());
    analytic_.process(audio, block_);
    history_.insert(history_.end(), block_.begin(), block_.end());
    stream_end_ += static_cast<SampleTime>(audio.size());
    while (window_) {
        std::optional<AckEvent> event = search(*window_);
        if (!event) break;
        if (!event->decoded && late_) {  // nothing in the first interval: the late one's turn
            const std::size_t first = scan_.starts;
            openScan(late_->from, late_->to, first, scan_.attempts);
            late_.reset();
            late_after_ = std::numeric_limits<SampleTime>::lowest();
            continue;
        }
        event->late = event->start > late_after_;
        events.push_back(std::move(*event));
        window_.reset();
    }
    trimHistory();
}

// The current search's decision by the stream's end: early, or at its latest ACK's end (its last
// start's, less the word timing's reach) plus decisionLag().
std::optional<AckEvent> AckReceiver::search(const AckWindow& window) {
    readArrived();
    std::optional<AckEvent> event = advance(window);
    const auto ack = static_cast<SampleTime>(phy::ackSamples(code_.air_bits, band_));
    if (!event && stream_end_ >= scan_.last - steps_.refine_span + ack + decisionLag())
        event = decide(window);
    return event;
}

SampleTime AckReceiver::startOf(std::size_t start) const {
    return scan_.from + static_cast<SampleTime>(start) * steps_.search;
}

// Reads every search position whose symbol has arrived, keeping the noise bins of the sync's
// positions in position order, then weighs every start whose word has arrived.
void AckReceiver::readArrived() {
    Scan& s = scan_;
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    while (s.read < s.positions && startOf(s.read) + delay + steps_.symbol <= stream_end_) {
        readSymbol(startOf(s.read), std::span(s.energies).subspan(s.read * kTones, kTones),
                   s.read < s.sync_positions);
        s.gap_end.push_back(gaps_.size());
        ++s.read;
    }
    while (s.words.size() < s.starts && s.words.size() + word_span_ < s.read)
        s.words.push_back(wordEnergy(s.words.size()));
}

// The starts in the order the stream completes their syncs, each pending sync's decode at the
// sample its word ends (plus the lag), before any start the stream completes later: the same
// decisions whatever the pushes' sizes. An early decode the check refuses is kept; only a later,
// higher sync above the bound decodes early again, and only at a different word.
std::optional<AckEvent> AckReceiver::advance(const AckWindow& window) {
    Scan& s = scan_;
    const auto delay = static_cast<SampleTime>(analytic_.delaySamples());
    while (s.summed < s.starts && s.summed + kSyncSpan < s.read) {
        const SampleTime arrives = startOf(s.summed) +
                                   static_cast<SampleTime>(phy::kAckSyncSymbols) * steps_.symbol +
                                   delay;
        if (std::optional<AckEvent> event = attemptBy(window, arrives)) return event;
        sum(s.summed++);
    }
    return attemptBy(window, stream_end_);
}

// The pending sync's early decode by `now`, once the word of the last start it weighs has been
// read: at the timing among the starts up to the sync and the word timing's reach past it, within
// the window's (an ACK whose own data outscored its sync starts before it), unless that timing was
// refused. Within the window that is the sync's word end plus decisionLag(); a sync in the reach
// past the window's last start weighs the starts up to the last, and decides by the window's
// latest decision, so the same whatever the pushes' sizes.
std::optional<AckEvent> AckReceiver::attemptBy(const AckWindow& window, SampleTime now) {
    Scan& s = scan_;
    if (!s.pending) return std::nullopt;
    const std::size_t sync_start = *s.pending;
    const std::size_t last = std::min(sync_start + kRefineSteps, s.starts - 1);
    const auto word_end = startOf(last) +
                          static_cast<SampleTime>(phy::ackSamples(code_.air_bits, band_)) +
                          static_cast<SampleTime>(analytic_.delaySamples());
    if (word_end > now) return std::nullopt;
    s.pending.reset();
    const std::size_t gaps = s.gap_end[sync_start + kSyncSpan];
    const std::size_t start = timing(last, sync_start, gaps);
    if (s.refused && oneTiming(start, s.refused_start)) return std::nullopt;
    AckEvent event = decodeAt(window, startOf(start), startOf(last), statistic(s.best_sum, gaps));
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
    double sum = 0.0;
    for (std::size_t k = 0; k < sync_tones_.size(); ++k)
        sum += s.energies[(start + k * kPerSymbol) * kTones +
                          static_cast<std::size_t>(sync_tones_[k])];
    if (!(sum > s.best_sum)) return;
    s.best_sum = sum;
    s.best_sync = start;
    if (statistic(sum, s.gap_end[start + kSyncSpan]) > s.bound)
        s.pending = start;
    else
        s.pending.reset();
}

// The word's energy at a start whose word has been read: every symbol's (symbolEnergy). Read from
// the ACK's own start it holds each of the ACK's symbols; from a start whole symbols off, it reads
// none of them better and loses those it reads off their tone or outside the word, so the ACK's own
// data cannot outweigh its start, however the channel weighs sync and data (rx.md, Tone ACK).
double AckReceiver::wordEnergy(std::size_t start) const {
    double energy = 0.0;
    for (std::size_t k = 0; k < word_symbols_; ++k)
        energy += symbolEnergy(
            k, std::span(scan_.energies).subspan((start + k * kPerSymbol) * kTones, kTones),
            sync_tones_);
    return energy;
}

// Where to decode among the starts up to `last`: at the best word (the most energy, the first on
// a tie) if its energy, over the noise read through `gaps`, clears what noise alone makes in the
// window, else at `sync_start`. Noise alone's best word is where its data look most like symbols,
// and the decoder offers the check more blocks there than on data the search did not pick
// (docs/design/rx.md, Tone ACK), so a word sets the timing only where it is evidenced. Every start
// up to `last` has its word in: each decision waits for the word at `last` (attemptBy; decide by
// the window's latest start's), so the timing is the same whatever the pushes' sizes.
std::size_t AckReceiver::timing(std::size_t last, std::size_t sync_start, std::size_t gaps) const {
    const std::vector<double>& words = scan_.words;
    assert(last < words.size());
    std::size_t best = 0;
    for (std::size_t start = 1; start <= last; ++start)
        if (words[start] > words[best]) best = start;
    return statistic(words[best], gaps) > scan_.word_bound ? best : sync_start;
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

// At the window's latest: the window's timing, refined and decoded there, unless an early decode
// was refused at it. The latest start lies within the word timing's reach past the window's, which
// decisionLag() holds, so its word has been read. The search always decodes its best timing: the
// block's check, not a threshold, decides (docs/design/rx.md).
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
    const std::size_t start = timing(s.starts - 1, s.best_sync, gaps_.size());
    if (s.refused && oneTiming(start, s.refused_start)) {
        AckEvent event = std::move(*s.refused);
        event.sync = sync;
        event.early = false;
        return event;
    }
    AckEvent event = decodeAt(window, startOf(start), s.last, sync);
    event.attempts = ++s.attempts;
    return event;
}

}  // namespace ultra::rx
