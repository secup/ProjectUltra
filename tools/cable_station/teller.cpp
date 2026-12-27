#include "cable_station/teller.hpp"

#include <iostream>

#include "base/sample_time.hpp"

#ifdef __APPLE__
#include <malloc/malloc.h>
#endif

namespace ultra::cable {

namespace {

const char* nameOf(app::Power power) {
    switch (power) {
        case app::Power::Off:
            return "off";
        case app::Power::Testing:
            return "testing";
        case app::Power::Connecting:
            return "connecting";
        case app::Power::On:
            return "on";
        case app::Power::Stopping:
            return "stopping";
    }
    return "?";
}

const char* nameOf(app::CallPhase phase) {
    switch (phase) {
        case app::CallPhase::Idle:
            return "idle";
        case app::CallPhase::Calling:
            return "calling";
        case app::CallPhase::Connected:
            return "connected";
    }
    return "?";
}

const char* nameOf(app::Progress progress) {
    switch (progress) {
        case app::Progress::Queued:
            return "queued";
        case app::Progress::Sending:
            return "sending";
        case app::Progress::Delivered:
            return "delivered";
        case app::Progress::Failed:
            return "failed";
    }
    return "?";
}

}  // namespace

std::string hexOf(const std::vector<std::uint8_t>& bytes) {
    constexpr const char* kDigits = "0123456789abcdef";
    std::string text;
    text.reserve(2 * bytes.size());
    for (const std::uint8_t byte : bytes) {
        text += kDigits[byte >> 4U];
        text += kDigits[byte & 0xFU];
    }
    return text;
}

void Teller::look() {
    const app::StationSnapshot& now = station_.snapshot();
    if (now.fault != fault_ && !now.fault.empty()) std::cout << "fault " << now.fault << "\n";
    fault_ = now.fault;
    if (now.underruns != underruns_ && now.underruns != 0)
        std::cout << "underruns " << now.underruns << "\n";
    underruns_ = now.underruns;
    if (now.transmitting != transmitting_)
        std::cout << (now.transmitting ? "keyed" : "released") << "\n";
    transmitting_ = now.transmitting;
    for (; notices_ < station_.notices().size(); ++notices_)
        std::cout << "notice " << station_.notices()[notices_] << "\n";
    items();
    if (now.call.phase != phase_) std::cout << "call " << nameOf(now.call.phase) << "\n";
    phase_ = now.call.phase;
    // Last: whoever reads "power off" has read all that came before.
    if (now.power != power_) std::cout << "power " << nameOf(now.power) << "\n";
    power_ = now.power;
    std::cout << std::flush;
}

void Teller::items() {
    for (const app::LogEntry& entry : station_.log().entries()) {
        const auto [known, fresh] = told_.try_emplace(entry.id, entry.progress);
        if (!fresh && known->second == entry.progress) continue;
        known->second = entry.progress;
        if (entry.direction == app::Direction::Received)
            std::cout << "received " << entry.peer << " "
                      << (entry.content.name.empty() ? "-" : entry.content.name) << " "
                      << hexOf(entry.bytes) << "\n";
        else
            std::cout << "item " << entry.id << " " << nameOf(entry.progress) << " " << entry.why
                      << "\n";
    }
}

bool Teller::memory() {
#ifdef __APPLE__
    malloc_statistics_t held{};
    malloc_zone_statistics(nullptr, &held);
    std::cout << "memory " << held.size_in_use << "\n" << std::flush;
    return true;
#else
    return false;
#endif
}

void Teller::clock() const {
    std::cout << "clock heard_s "
              << secondsFromSamples(static_cast<SampleTime>(timing_.samples.load()))
              << " behind_ms " << timing_.behind_ms << " longest_gap_ms " << timing_.longest_gap_ms
              << " longest_station_ms " << timing_.longest_station_ms << " loudest "
              << timing_.loudest << "\n"
              << std::flush;
}

}  // namespace ultra::cable
