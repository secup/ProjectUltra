#pragma once

// One W2 recording per seed, replayed unchanged at each end (docs/design/tools.md).

#include <array>
#include <cstdint>
#include <iosfwd>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "rx/chirpless_burst.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::placement {

inline constexpr auto& kGeometry = phy::kWideOfdm;
inline constexpr SampleTime kWidth = 2 * wire::kReplyGuard + wire::kMaxAnswerLateness + 1;
inline constexpr auto kDelay = static_cast<SampleTime>(phy::kDesignDelaySamples);
inline constexpr auto kLobe = static_cast<SampleTime>(sync::ltsMainLobe(kGeometry));
inline constexpr auto kAdvance = static_cast<SampleTime>(phy::defaultOfdmAdvance(kGeometry));
// Both sides of the FFT margin, the rest of the delay, the window centre and the no-read control.
inline constexpr std::array<SampleTime, 8> kEnds{
    0,      kAdvance,   kAdvance + 1,         kDelay / 2, kDelay - kAdvance,
    kDelay, kWidth / 2, -(kDelay + kLobe + 1)};
inline constexpr double kDialHz = 7.3;  // sync_cost's dial
inline constexpr std::size_t kMembers = 2;

struct Taps {
    std::string name;
    double first;
    double second;
};

struct Cell {
    RungCode rung;
    double snr_db;
    double error_hz;
    Taps taps;
};

using Block = std::vector<std::uint8_t>;
struct Recording {
    std::uint64_t seed;
    std::array<Block, kMembers + 1> blocks;  // descriptor then DATA, in transmission order
    std::vector<dsp::Complex> analytic;
    SampleTime first;  // descriptor CP start in input samples
    std::size_t filter_delay;
    SampleTime lead;  // before this sample even filter precursors are absent
    std::uint32_t audio_crc;
};

struct Pass {
    rx::ReplyWindow window;
    std::vector<rx::RxEvent> events;
    rx::DecodeWork work{};
    std::vector<sync::LtsCandidate> candidates;
    double cpu_s = 0;
};

struct Score {
    std::array<std::size_t, kMembers + 1> seen{};
    std::array<bool, kMembers + 1> exact{};
    std::size_t duplicates = 0;
    std::size_t wrong = 0;
    std::size_t spurious = 0;
    std::size_t pair_reads = 0;
    std::size_t noise_reads = 0;
    std::size_t ghost_reads = 0;
    std::size_t other_reads = 0;
};

std::uint32_t dataKey();
Recording record(const Cell& cell, std::uint64_t seed);
Pass receive(const Cell& cell, const Recording& recording, SampleTime end_offset);
Score score(const Recording& recording, const Pass& pass);
void writeHeader(std::ostream& out);
void writeRow(std::ostream& out, const Cell& cell, const Recording& recording, const Pass& pass);
void selfTest();

}  // namespace ultra::placement
