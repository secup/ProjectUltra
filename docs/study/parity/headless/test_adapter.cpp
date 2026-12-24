// ABI and clock test with silent input. No channel, physical device or remote process.
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>

#include "v1_adapter.hpp"

namespace {

constexpr std::size_t kPeriod = 480;

struct Radio {
    bool keyed = false;
    std::size_t transmissions = 0;
};

int queue(void* context, const float* data, std::size_t count) noexcept {
    if (!data || !count) return 0;
    bool audible = false;
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) return 0;
        if (data[i] != 0.0F) audible = true;
    }
    if (!audible) return 0;
    auto& radio = *static_cast<Radio*>(context);
    ++radio.transmissions;
    radio.keyed = true;
    return 1;
}

int active(void* context) noexcept {
    return static_cast<Radio*>(context)->keyed ? 1 : 0;
}

bool checkClock(bool caller, bool narrow = false) {
    Radio radio;
    const V1Config config{"ALPHA", "BRAVO", ".", {&radio, queue, active}, narrow ? 1 : 0};
    std::unique_ptr<V1Station, decltype(&pu_v1_destroy)> station(pu_v1_create(&config),
                                                                 pu_v1_destroy);
    if (!station) return false;
    std::array<float, kPeriod> silence{};
    V1Report report;
    if (pu_v1_period(station.get(), silence.data(), 0, &report)) return false;
    if (caller) {
        if (!pu_v1_dial_message(station.get(), "Clock test")) return false;
        if (pu_v1_dial_message(station.get(), "Duplicate")) return false;
    }
    for (std::size_t period = 1; period <= 100; ++period) {
        if (!pu_v1_period(station.get(), silence.data(), silence.size(), &report)) return false;
        if (report.samples != static_cast<std::int64_t>(period * kPeriod)) return false;
        if (report.connected >= 0 || report.confirmed >= 0 || report.received >= 0 ||
            report.failed >= 0 || report.confirmations || report.receipts)
            return false;
    }
    std::size_t bytes = 0;
    int is_file = 0;
    if (pu_v1_result(station.get(), &bytes, &is_file)) return false;
    const V1Data* data = nullptr;
    std::size_t count = 1;
    if (!pu_v1_data(station.get(), radio.transmissions, &data, &count) || count != 0 ||
        pu_v1_data(station.get(), radio.transmissions + 1, &data, &count))
        return false;
    return radio.transmissions == (caller ? 1U : 0U);
}

}  // namespace

int main() {
    if (pu_v1_create(nullptr) || !checkClock(false) || !checkClock(true) ||
        !checkClock(true, true)) {
        std::fprintf(stderr, "v1 adapter clock or callback failure\n");
        return 1;
    }
    std::puts("PASS v1 caller and listener, 100 silent periods each");
    return 0;
}
