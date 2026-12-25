#include "rx/channel_sense.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>

namespace ultra::rx {
namespace {

// A block, 0.17 s, is the shortest look; the last eight, 1.37 s, the longest: it has to fit the
// 1.5 s a caller waits for an answer (session.md, The exchange).
constexpr std::size_t kFramesABlock = 8;
constexpr std::size_t kWindowBlocks = 8;
// Voice is summed over 13 blocks, 2.2 s: with the block that ends it, short of the 2.55 s after
// which a caller may call again (session.md, Listening before transmitting).
constexpr std::size_t kVoiceBlocks = 13;
constexpr double kBlockS = static_cast<double>(kFramesABlock * kSenseHopSamples) / kSampleRateHz;

// One false alarm an hour of listening to noise, shared by the nine tests: a caller then finds a
// clear frequency busy, for some seconds, once in hundreds of calls.
constexpr double kFalseAlarmsAnHour = 1.0;
constexpr double kTests = 9.0;
constexpr double kChanceATest = kFalseAlarmsAnHour / kTests / (3600.0 / kBlockS);

// After this long clear, fewer than one call in a hundred keys into a running voice that is just
// usable, 12 dB over the noise, on a steady channel (rx.md, Is the frequency in use: the trade).
constexpr double kWideClearS = 3.0;
constexpr double kNarrowClearS = 5.0;

// What a receiver's passband may do by itself. Within the 10 bins each side that a line is held
// against, no hump over 3 dB.
constexpr double kRipple = 2.0;

// The groups a hump is looked for in: 187.5 Hz each, across 281-2719 Hz.
constexpr std::size_t kGroupBins = 8;
constexpr std::size_t kFirstGroupBin = 8;
constexpr std::size_t kGroups = 13;
// A hump further over the lowest groups than this, 30 dB, is what a 500 Hz filter passes, not a
// signal: beyond its edges the receiver hears nothing.
constexpr double kStopband = 1000.0;
// The variance of noise's power in a group over its squared mean. A hump raises the median, so at
// least four of the eight bins hold it; neighbours correlate by 4/9.
constexpr double kGroupSpread = (1.0 + 2.0 * 3.0 / 4.0 * 4.0 / 9.0) / 4.0;

// A signal that has been there for a minute without a break or a change is the receiver's own (a
// birdie, hum, its filter's shape): a station's carrier is keyed, spoken or faded long before.
constexpr auto kOwnBlocks = static_cast<std::size_t>(60.0 / kBlockS);
// A steady signal's power varies by the noise on it alone, or as noise if it is noise: its variance
// over its squared mean is at most noise's, and for a line (1 - its share^2) of that; 0.1 more is a
// level wandering by 1.4 dB, or keying.
constexpr double kSteadySpread = 0.1;

// The variance over its squared mean of the median of n bins of noise: 1 / (n ln^2 2) for
// independent ones (exponential), and Hann neighbours correlated by 4/9 count for 9/17 each.
double medianSpread(std::size_t bins) {
    return 17.0 / 9.0 / (static_cast<double>(bins) * std::numbers::ln2 * std::numbers::ln2);
}

}  // namespace

ChannelSense::ChannelSense(Band band)
    : sent_(sentBins(band)),
      spectrum_(band),
      lines_(kSenseBins, kWindowBlocks, sent_.first, sent_.end),
      sweeps_(band, kFramesABlock, kChanceATest),
      chips_(band, kWindowBlocks, kFramesABlock, kChanceATest),
      prefix_(band, kWindowBlocks, kChanceATest),
      change_(kFramesABlock, kFramesABlock * (kWindowBlocks - 1), sent_.count(), kChanceATest),
      voice_(band, kFramesABlock, kVoiceBlocks, kChanceATest),
      level_(kFramesABlock, sent_.count(), kChanceATest),
      block_limit_(kRipple * lineThreshold(kFramesABlock, sent_.count(),
                                           kChanceATest / static_cast<double>(sent_.count()))),
      window_limit_(kRipple * lineThreshold(kFramesABlock * kWindowBlocks, sent_.count(),
                                            kChanceATest / static_cast<double>(sent_.count()))),
      hump_limit_(kPassbandSpread * lineThreshold(kFramesABlock * kWindowBlocks, sent_.count(),
                                                  kChanceATest / static_cast<double>(kGroups))),
      steady_bins_(kSenseBins),
      steady_groups_(kGroups),
      past_(sent_.count()),
      groups_(kGroups),
      ordered_(kGroups) {
    hop_.reserve(kSenseHopSamples);
}

SampleTime ChannelSense::listeningSamples() {
    constexpr std::size_t kSamples = (kFramesABlock * kWindowBlocks + 1) * kSenseHopSamples;
    return static_cast<SampleTime>(kSamples);
}

SampleTime ChannelSense::clearSamples(Band band) {
    return static_cast<SampleTime>((band == Band::Wide ? kWideClearS : kNarrowClearS) *
                                   kSampleRateHz);
}

void ChannelSense::push(std::span<const float> audio, bool heard) {
    if (!heard) {
        hop_.clear();
        frames_ = 0;
        spectrum_.reset();
        lines_.reset();
        sweeps_.reset();
        chips_.reset();
        prefix_.reset();
        voice_.reset();
        level_.pause();
        reading_ = {};
        return;
    }
    while (!audio.empty()) {
        const std::size_t take = std::min(audio.size(), kSenseHopSamples - hop_.size());
        hop_.insert(hop_.end(), audio.begin(), audio.begin() + static_cast<std::ptrdiff_t>(take));
        audio = audio.subspan(take);
        if (hop_.size() < kSenseHopSamples) return;
        hop();
        hop_.clear();
    }
}

void ChannelSense::hop() {
    reading_.clear_for += static_cast<SampleTime>(kSenseHopSamples);
    if (!spectrum_.push(hop_)) return;
    const auto power = spectrum_.power();
    if (lines_.add(power) == 0.0F) {  // digital silence is nothing heard
        push({}, false);
        return;
    }
    followSpectrum(power);
    sweeps_.add(spectrum_.phases());
    chips_.add(spectrum_.phases());
    prefix_.add(spectrum_.phases());
    voice_.add(power);
    float level = 0.0F;
    for (std::size_t k = sent_.first; k < sent_.end; ++k)
        level += power[k];
    level_.add(level);
    if (++frames_ == kFramesABlock) closeBlock();
}

// A bin's power over the band's median: the gain divides out, and neither a hump's fluctuation nor
// a key's silence elsewhere moves it.
void ChannelSense::followSpectrum(std::span<const float, kSenseBins> power) {
    const auto sent = power.subspan(sent_.first, sent_.count());
    std::ranges::copy(sent, past_.begin());
    const auto middle = past_.begin() + static_cast<std::ptrdiff_t>(past_.size() / 2);
    std::ranges::nth_element(past_, middle);
    if (!(*middle > 0.0F)) return;
    const double scale = 1.0 / static_cast<double>(*middle);
    for (std::size_t k = sent_.first; k < sent_.end; ++k)
        steady_bins_[k].add(power[k] * scale);
    for (std::size_t g = 0; g < steady_groups_.size(); ++g) {
        const auto bins = power.subspan(kFirstGroupBin + g * kGroupBins, kGroupBins);
        steady_groups_[g].add(std::accumulate(bins.begin(), bins.end(), 0.0) * scale);
    }
}

void ChannelSense::note(ChannelSignal kind, double strength, std::optional<std::size_t> bin,
                        double over_noise) {
    if (strength <= 1.0 || (found_ && (found_->kind != kind || strength <= strongest_))) return;
    strongest_ = strength;
    found_ = HeardSignal{.kind = kind, .frequency_hz = {}, .over_noise_db = {}};
    if (!bin) return;
    found_->frequency_hz = senseBinHz(*bin);
    found_->over_noise_db = dbFromPowerRatio(over_noise);
}

void ChannelSense::closeBlock() {
    frames_ = 0;
    found_.reset();
    lines_.close();
    sweeps_.close();
    chips_.close();
    prefix_.close();
    voice_.close();
    senseLines();
    if (lines_.full()) senseChange();
    if (lines_.full()) senseHumps();
    note(ChannelSignal::Change, voice_.strength());
    note(ChannelSignal::Ofdm, prefix_.strength());
    note(ChannelSignal::Spread, chips_.strength());
    note(ChannelSignal::Chirp, sweeps_.strength());
    level_.close(!found_);
    note(ChannelSignal::Rise, level_.strength());
    if (found_) {
        reading_ = {.use = ChannelUse::Busy, .clear_for = 0, .signal = found_};
        return;
    }
    if (level_.fell()) reading_.clear_for = 0;
    reading_.use = lines_.full() ? ChannelUse::Clear : ChannelUse::Unknown;
    reading_.signal.reset();
}

void ChannelSense::Steady::add(double level) {
    sum += level;
    squares += level * level;
}

void ChannelSense::Steady::follow(double over_noise, double limit, const SteadyLaw& law) {
    const bool present = over_noise > limit / kRipple;
    heard = present && (heard || over_noise > limit);
    absent = present ? 0 : std::min(absent + 1, kOwnBlocks);
    if (absent == kOwnBlocks) own = false;
    over += over_noise;
    if (present && ++blocks < kOwnBlocks) return;
    if (present && heard) {
        const auto spectra = static_cast<double>(blocks * kFramesABlock);
        const double spread = spectra * squares / (sum * sum) - 1.0;
        // In one bin a line's share of the power takes its square off noise's spread, and keying
        // half the time puts it back: a line too weak to tell the two apart is not forgiven.
        const double share = 1.0 - static_cast<double>(blocks) / over;
        const double off = law.line ? share * share : 0.0;
        own = own ||
              ((!law.line || off > 2.0 * law.allowed) && spread < law.noise - off + law.allowed);
    }
    blocks = 0;
    over = 0.0;
    sum = 0.0;
    squares = 0.0;
}

bool ChannelSense::ownLine(std::size_t bin) const {
    constexpr std::size_t kSkirt = 2;  // a line under a Hann window is four bins wide
    const auto near = std::span(steady_bins_)
                          .subspan(bin - std::min(bin, kSkirt))
                          .first(std::min(bin, kSkirt) + std::min(kSkirt + 1, kSenseBins - bin));
    return std::ranges::any_of(near, &Steady::own);
}

void ChannelSense::senseLines() {
    const auto block = lines_.block();
    const auto window = lines_.window();
    const SteadyLaw law{
        .noise = 1.0, .allowed = kSteadySpread + medianSpread(sent_.count()), .line = true};
    for (std::size_t k = sent_.first; k < sent_.end; ++k) {
        const double about_block = noiseAbout(block, k).value_or(0.0F);
        const double about_window = noiseAbout(window, k).value_or(0.0F);
        const double now = about_block > 0.0 ? block[k] / about_block : 0.0;
        const double lately = lines_.full() && about_window > 0.0 ? window[k] / about_window : 0.0;
        if (lines_.full()) steady_bins_[k].follow(lately, window_limit_, law);
        const bool own = ownLine(k);
        spectrum_.leaveOut(k, own);
        if (own) continue;
        note(ChannelSignal::Line, now / block_limit_, k, now);
        note(ChannelSignal::Line, lately / window_limit_, k, lately);
    }
}

void ChannelSense::senseChange() {
    const auto block = lines_.block().subspan(sent_.first, sent_.count());
    const auto window = lines_.window().subspan(sent_.first, sent_.count());
    for (std::size_t k = 0; k < past_.size(); ++k)
        past_[k] = (window[k] - block[k]) / static_cast<float>(kWindowBlocks - 1);
    note(ChannelSignal::Change, change_.strength(block, past_));
}

void ChannelSense::senseHumps() {
    const auto window = lines_.window();
    for (std::size_t g = 0; g < kGroups; ++g) {
        std::array<float, kGroupBins> bins{};
        std::ranges::copy(window.subspan(kFirstGroupBin + g * kGroupBins, kGroupBins),
                          bins.begin());
        std::ranges::nth_element(bins, bins.begin() + kGroupBins / 2);
        groups_[g] = bins[kGroupBins / 2];
    }
    ordered_ = groups_;
    // The third lowest is the noise: a passband may leave out a group at each end.
    std::ranges::nth_element(ordered_, ordered_.begin() + 2);
    const double noise = ordered_[2];
    const SteadyLaw law{.noise = kGroupSpread,
                        .allowed = kSteadySpread + medianSpread(sent_.count()),
                        .line = false};
    for (std::size_t g = 0; g < kGroups; ++g) {
        const std::size_t middle = kFirstGroupBin + g * kGroupBins + kGroupBins / 2;
        if (middle < sent_.first || middle >= sent_.end) continue;
        double over = noise > 0.0 ? groups_[g] / noise : 0.0;
        if (over > kStopband) over = 0.0;
        steady_groups_[g].follow(over, hump_limit_, law);
        if (!steady_groups_[g].own) note(ChannelSignal::Hump, over / hump_limit_, middle, over);
    }
}

}  // namespace ultra::rx
