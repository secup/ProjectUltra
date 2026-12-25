// What is on the air and cannot be read: told once it is over, and never of a call that is read.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <span>
#include <variant>
#include <vector>

#include "check.hpp"
#include "monitor/listened_air.hpp"
#include "monitor/monitor.hpp"

namespace ultra::monitor {

namespace {

// Noise, and from `from` to `to` a carrier keyed on and off five times a second, 15 dB over the
// noise in 3 kHz.
std::vector<float> keyedCarrier(double seconds, double from, double to) {
    std::mt19937 rng(1);
    std::normal_distribution<float> noise(0.0F, 0.02F);
    std::vector<float> audio(static_cast<std::size_t>(seconds * 48000.0));
    for (std::size_t i = 0; i < audio.size(); ++i) {
        const double t = static_cast<double>(i) / 48000.0;
        audio[i] = noise(rng);
        if (t >= from && t < to && std::fmod(t, 0.2) < 0.1)
            audio[i] += static_cast<float>(0.056 * std::sin(2.0 * std::numbers::pi * 1200.0 * t));
    }
    return audio;
}

std::vector<NotReadable> unreadIn(const std::vector<Heard>& heard) {
    std::vector<NotReadable> out;
    for (const Heard& h : heard)
        if (const auto* unread = std::get_if<NotReadable>(&h.what)) out.push_back(*unread);
    return out;
}

double seconds(SampleTime samples) {
    return secondsFromSamples(samples);
}

}  // namespace

ULTRA_TEST(anotherModesSignalIsToldAsNotReadable) {
    const std::vector<float> audio = keyedCarrier(30.0, 5.0, 20.0);
    Monitor monitor;
    std::vector<Heard> heard;
    const std::size_t middle = std::size_t{18} * 48000;
    monitor.push(std::span(audio).first(middle), heard);
    // Told as far as no frame can still be found in it: 500 Hz chirps take seconds.
    const double so_far = seconds(monitor.air().unread_for);
    CHECK(unreadIn(heard).empty() && so_far >= 5.0 && so_far <= 13.5);
    monitor.push(std::span(audio).subspan(middle), heard);
    const std::vector<NotReadable> unread = unreadIn(heard);
    CHECK(unread.size() == 1 && monitor.air().unread_for == 0);
    if (unread.size() != 1) return;
    CHECK(std::abs(seconds(unread[0].start) - 5.0) < 1.0);
    CHECK(std::abs(seconds(unread[0].samples) - 15.0) < 2.0);
    const rx::HeardSignal signal = unread[0].signal.value_or(rx::HeardSignal{});
    CHECK(std::abs(signal.frequency_hz.value_or(0.0) - 1200.0) < 50.0);
}

// A few seconds are what a call's own ACKs and answers may last.
ULTRA_TEST(aShortSignalIsNotTold) {
    Monitor monitor;
    std::vector<Heard> heard;
    monitor.push(keyedCarrier(12.0, 5.0, 8.0), heard);
    monitor.finish(heard);
    CHECK(unreadIn(heard).empty());
}

ULTRA_TEST(aCallThatIsReadIsNotToldAsUnreadable) {
    for (const Band band : kBands) {
        const test_air::Listened listened = test_air::listen(
            test_air::play({.band = band, .dials = {{.from = 0, .to = 1, .bytes = 2000}}}).heard);
        CHECK(listened.calls.size() == 1 && unreadIn(listened.heard).empty());
    }
}

}  // namespace ultra::monitor
