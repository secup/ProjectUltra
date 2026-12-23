#include "rx/band_receiver.hpp"

#include <algorithm>
#include <cassert>
#include <limits>
#include <stdexcept>

#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

[[maybe_unused]] bool firstContact(const Expectation& expected) {
    return !expected.burst && !expected.down_up_burst && expected.other_bursts.empty() &&
           !expected.ofdm_burst && !expected.short_chirp;
}

}  // namespace

BandReceiver::BandReceiver(std::span<const BandListening> bands, const Acceptance& accepts) {
    if (bands.empty()) throw std::invalid_argument("a receiver listens on at least one band");
    for (const BandListening& listening : bands) {
        if (std::ranges::count(listeners_, listening.band, &Listener::band) > 0)
            throw std::invalid_argument("a band is listened on once");
        const std::optional<sync::ChirpGeometry> short_chirp =
            sync::hasShortChirp(listening.band)
                ? std::optional(sync::chirpOf(listening.band, sync::ChirpLength::Short))
                : std::nullopt;
        listeners_.push_back({.band = listening.band,
                              .receiver = RobustReceiver(listening.band, listening.shapes, accepts,
                                                         listening.max_report_lag, short_chirp)});
    }
    decided_ = std::numeric_limits<SampleTime>::min();
    follow(std::nullopt);
}

void BandReceiver::follow(std::optional<Band> band) {
    if (band && std::ranges::count(listeners_, *band, &Listener::band) == 0)
        throw std::invalid_argument("not a band this receiver listens on");
    decided_ = decidedThrough();
    band_ = !band && listeners_.size() == 1 ? listeners_.front().band : band;
}

const RobustReceiver& BandReceiver::followed() const {
    if (!band_) throw std::logic_error("a call's request with no band followed");
    return std::ranges::find(listeners_, *band_, &Listener::band)->receiver;
}

RobustReceiver& BandReceiver::followed() {
    if (!band_) throw std::logic_error("a call's request with no band followed");
    return std::ranges::find(listeners_, *band_, &Listener::band)->receiver;
}

void BandReceiver::setExpectation(const Expectation& expected, SampleTime from) {
    assert(band_ || firstContact(expected));
    for (Listener& listener : listeners_)
        if (listens(listener)) listener.receiver.setExpectation(expected, from);
}

void BandReceiver::push(std::span<const float> audio, std::vector<RxEvent>& events) {
    work_.clear();
    silence_.resize(std::max(silence_.size(), audio.size()), 0.0F);
    for (Listener& listener : listeners_) {
        if (listens(listener)) {
            listener.receiver.push(audio, events);
            work_ += listener.receiver.work();
        } else {
            listener.receiver.push(std::span(silence_).first(audio.size()), dropped_);
            dropped_.clear();
        }
    }
    decided_ = decidedThrough();
}

void BandReceiver::finish(std::vector<RxEvent>& events) {
    work_.clear();
    for (Listener& listener : listeners_) {
        if (!listens(listener)) continue;
        listener.receiver.finish(events);
        work_ += listener.receiver.work();
    }
}

SampleTime BandReceiver::earliestDecided() const {
    SampleTime earliest = std::numeric_limits<SampleTime>::max();
    for (const Listener& listener : listeners_)
        if (listens(listener)) earliest = std::min(earliest, listener.receiver.decidedThrough());
    return earliest;
}

SampleTime BandReceiver::decidedThrough() const {
    return std::max(decided_, earliestDecided());
}

SampleTime BandReceiver::chirpReportLag() const {
    SampleTime longest = 0;
    for (const Listener& listener : listeners_)
        if (listens(listener)) longest = std::max(longest, listener.receiver.chirpReportLag());
    return longest;
}

SampleTime BandReceiver::decisionLag() const {
    SampleTime longest = 0;
    for (const Listener& listener : listeners_)
        if (listens(listener)) longest = std::max(longest, listener.receiver.decisionLag());
    return longest;
}

}  // namespace ultra::rx
