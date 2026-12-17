#include "sim/air.hpp"

#include <algorithm>
#include <cassert>
#include <complex>
#include <string>

#include "sim/noise.hpp"

namespace ultra::sim {

namespace {

void appendSample(std::vector<AirSpan>& spans, SampleTime at) {
    if (spans.empty() || spans.back().end != at)
        spans.push_back({at, at + 1});
    else
        ++spans.back().end;
}

void observe(RadioActivity& activity, KeyState state, SampleTime at) {
    if (state.keyed) appendSample(activity.keyed, at);
    if (state.on_air) appendSample(activity.on_air, at);
    if (state.receiver_deaf) appendSample(activity.receiver_deaf, at);
}

// The block the air steps per call to every card: the shortest card period, so no card's input
// buffer, sized for one block of its own period (card.cpp), runs dry.
std::size_t blockSamples(std::span<const StationConfig> stations) {
    assert(!stations.empty());
    std::size_t block = stations.front().card.period_samples;
    for (const StationConfig& station : stations)
        block = std::min(block, station.card.period_samples);
    return block;
}

}  // namespace

struct Air::Station {
    Station(const StationConfig& config, CardClient& client, const Random& random)
        : card(config.card, client),
          keying(config.keying),
          transmitter(config.transmitter),
          receiver(config.receiver, random),
          dial_error_hz(config.dial_error_hz),
          noise_sigma(config.receiver.noise_sigma) {}

    VirtualCard card;
    Keying keying;
    Transmitter transmitter;
    Receiver receiver;
    double dial_error_hz;
    double noise_sigma;
    std::vector<PlayedSample> played;
    std::vector<std::complex<double>> analytic;  // this sender's signal on the air
    std::vector<bool> deaf;
    std::vector<double> antenna;  // the sum of every path into this station
    std::vector<float> heard;
};

Air::Air(std::span<const StationConfig> stations, std::span<const PairConfig> pairs,
         std::span<CardClient* const> clients, std::uint64_t seed)
    : block_(blockSamples(stations)) {
    assert(clients.size() == stations.size());
    const Random random(seed);
    for (std::size_t i = 0; i < stations.size(); ++i) {
        stations_.push_back(std::make_unique<Station>(
            stations[i], *clients[i], random.child("station " + std::to_string(i))));
    }
    for (const PairConfig& pair : pairs) {
        assert(pair.from != pair.to && pair.from < stations_.size() && pair.to < stations_.size());
        const Station& from = *stations_[pair.from];
        const Station& to = *stations_[pair.to];
        assert(to.noise_sigma > 0.0);
        const PathConfig config{
            .gain =
                pathGainForSnr(pair.snr_db, from.transmitter.outputPepAmplitude(), to.noise_sigma),
            .level = pair.level,
            .fading = pair.fading,
            .dial_offset_hz = from.dial_error_hz - to.dial_error_hz};
        const std::string name =
            "path " + std::to_string(pair.from) + "->" + std::to_string(pair.to);
        links_.push_back({pair, Path(config, random.child(name))});
    }
}

Air::~Air() = default;

void Air::run(SampleTime samples, std::span<RadioActivity> activity) {
    assert(activity.empty() || activity.size() == stations_.size());
    for (SampleTime left = samples; left > 0;) {
        const auto count = std::min(static_cast<std::size_t>(left), block_);
        runBlock(count, activity);
        left -= static_cast<SampleTime>(count);
    }
}

void Air::runBlock(std::size_t samples, std::span<RadioActivity> activity) {
    for (std::size_t i = 0; i < stations_.size(); ++i) {
        auto& station = stations_[i];
        station->played.resize(samples);
        station->analytic.resize(samples);
        station->deaf.resize(samples);
        station->antenna.assign(samples, 0.0);
        station->heard.resize(samples);
        station->card.play(station->played);
        for (std::size_t n = 0; n < samples; ++n) {
            const PlayedSample& sample = station->played[n];
            const KeyState state = station->keying.step(sample.audio, sample.ptt);
            if (!activity.empty()) observe(activity[i], state, now_ + static_cast<SampleTime>(n));
            station->deaf[n] = state.receiver_deaf;
            station->analytic[n] = station->transmitter.step(state.on_air ? sample.audio : 0.0f);
        }
    }
    for (Link& link : links_) {
        const Station& from = *stations_[link.pair.from];
        Station& to = *stations_[link.pair.to];
        for (std::size_t n = 0; n < samples; ++n)
            to.antenna[n] += static_cast<double>(link.path.step(from.analytic[n]));
    }
    for (auto& station : stations_) {
        for (std::size_t n = 0; n < samples; ++n) {
            station->heard[n] =
                station->receiver.step(static_cast<float>(station->antenna[n]), station->deaf[n]);
        }
        station->card.hear(station->heard);
    }
    now_ += static_cast<SampleTime>(samples);
}

const Air::Link* Air::link(std::size_t from, std::size_t to) const {
    for (const Link& candidate : links_) {
        if (candidate.pair.from == from && candidate.pair.to == to) return &candidate;
    }
    return nullptr;
}

const Path* Air::path(std::size_t from, std::size_t to) const {
    const Link* found = link(from, to);
    return found != nullptr ? &found->path : nullptr;
}

LinkTruth Air::truth(std::size_t from, std::size_t to) const {
    const Link* found = link(from, to);
    assert(found != nullptr);
    const Station& sender = *stations_[from];
    const Station& receiver = *stations_[to];
    // The sender's k-th output sample plays at card position k + L (its output buffer), which
    // leaves on the air at (k + L) / (1 + e_s); the transmitter and the receiver's IF filter delay
    // it, and the receiving card reads air position a at a (1 + e_r), behind its input buffer. The
    // receiver's own output buffer moves nothing it hears.
    const double sender_rate = 1.0 + sender.card.clockPpm() * 1e-6;
    const double receiver_rate = 1.0 + receiver.card.clockPpm() * 1e-6;
    const auto air_delay = static_cast<double>(sender.transmitter.latencySamples() +
                                               receiver.receiver.latencySamples());
    return {
        .snr_db = found->pair.snr_db,
        .dial_offset_hz = sender.dial_error_hz - receiver.dial_error_hz,
        .clock_ratio = receiver_rate / sender_rate,
        .offset_samples =
            static_cast<double>(sender.card.outputLatencySamples()) * receiver_rate / sender_rate +
            air_delay * receiver_rate + static_cast<double>(receiver.card.inputLatencySamples()),
        .fading = found->pair.fading,
        .level = found->pair.level};
}

const VirtualCard& Air::card(std::size_t station) const {
    return stations_[station]->card;
}

}  // namespace ultra::sim
