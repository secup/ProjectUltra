#pragma once

// One application payload, prepared before choosing either modem. Only the
// content of an item varies within its transport class (message or named file).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "base/splitmix64.hpp"
#include "case_contract.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::parity {

struct Payload {
    bool file;
    std::vector<std::uint8_t> bytes;
};

// A synthetic net on 7105 kHz. One report per minute, from one of twelve
// receivers with SNR -20..20 dB and offset -50..50 Hz. These are text fields
// independent of the simulated path. The final row can be a prefix.
inline std::vector<std::uint8_t> receiverLog(std::size_t bytes, std::uint64_t seed) {
    // Separate the log draw from the channel using ASCII LOG in the high bytes.
    std::uint64_t state = seed ^ (0x4C4F47ULL << 40);
    constexpr unsigned kDay = 24 * 60;
    auto minute = splitmix64Next(state) % kDay;
    std::vector<std::uint8_t> log;
    log.reserve(bytes);
    std::ostringstream line;
    line.imbue(std::locale::classic());
    line << std::setfill('0');
    while (log.size() < bytes) {
        const auto receiver = 1 + splitmix64Next(state) % 12;
        const int snr = static_cast<int>(splitmix64Next(state) % 41) - 20;
        const int offset = static_cast<int>(splitmix64Next(state) % 101) - 50;
        line.str("");
        line << std::setw(2) << (minute / 60) % 24 << ':' << std::setw(2) << minute % 60 << "Z,D"
             << 1 + minute / kDay << ",RX" << std::setw(2) << receiver << ",7105kHz," << snr
             << "dB," << offset << "Hz\n";
        const auto row = line.str();
        const auto count = std::min(bytes - log.size(), row.size());
        log.insert(log.end(), row.data(), row.data() + count);
        ++minute;
    }
    return log;
}

inline Payload payloadFor(std::string_view kind, std::size_t bytes, std::uint64_t seed) {
    const bool file = kind == "file" || kind == "log";
    if ((!file && kind != "message" && kind != "status") || !payloadFits(file, bytes))
        throw std::invalid_argument("unsupported comparison cell");
    if (kind == "file") return {true, sweep::callFile(bytes, seed, 0)};
    if (kind == "log") return {true, receiverLog(bytes, seed)};
    if (kind == "status") {
        constexpr std::string_view update =
            "Relay online at 18Z."
            " Hill team checked in at 1810."
            " All six operators safe. Light rain from the west."
            " Battery voltage is 12.6 V under transmitter load."
            " We have a spare pack and enough fuel for tonight."
            " Send the latest roster before the 2000 net on 7105 kHz.";
        static_assert(update.size() == kMessageLimit);
        return {false, {update.data(), update.data() + bytes}};
    }
    constexpr std::string_view line = "WX CLEAR 18C WIND NW 10 KT. NEXT CHECK IN ONE HOUR. ";
    std::vector<std::uint8_t> weather;
    for (std::size_t i = 0; i < bytes; ++i)
        weather.push_back(static_cast<std::uint8_t>(line[i % line.size()]));
    return {false, std::move(weather)};
}

}  // namespace ultra::parity
