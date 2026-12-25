#pragma once

// Whole calls between simulated stations, heard by a further one that only listens, each pair on
// its own path (its fade, dial and clock); and what a receiver given the calls' keys reads of the
// same audio, which is what a listener could read.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "monitor/heard.hpp"
#include "monitor/key_ring.hpp"
#include "monitor/monitor.hpp"
#include "sim/path.hpp"

namespace ultra::monitor::test_air {

struct Dial {
    std::size_t from;
    std::size_t to;
    double at_s = 1.0;
    std::size_t bytes = 0;  // each item's
    std::size_t items = 1;
    std::size_t answer_bytes =
        0;  // the called station's own item: the call is then kept open for it
};

struct Scene {
    Band band = Band::Wide;
    std::vector<Dial> dials{{.from = 0, .to = 1}};
    int short_attempts = 1;          // 0: the full call
    std::optional<RungCode> rung{};  // the first DATA rung; none: the stations pick
    double snr_db = 20.0;            // between the stations
    double listener_snr_db = 20.0;   // each of them at the listener
    std::optional<sim::FadingProfile> fading{};
    std::uint64_t seed = 1;
    double max_s = 240.0;
};

struct SentCall {
    CallId id;
    std::vector<std::vector<std::uint8_t>> files;
    std::vector<std::uint8_t> answer{};
    std::size_t files_sent = 0;
    bool answered = false;
    bool hung_up = false;

    bool delivered() const { return files_sent == files.size() && (answer.empty() || answered); }
};

struct Air {
    std::vector<float> heard;  // the listener's sound card
    std::vector<SentCall> calls;
};

// The callsign of station `index` in every scene.
wire::Callsign callsignOf(std::size_t index);

// Runs the scene until its calls are over.
Air play(const Scene& scene);

// A DATA frame: its call's seq, its turn, its own seq, its offset and its bytes.
using Frame = std::tuple<std::uint16_t, std::uint16_t, std::uint16_t, std::uint32_t, std::size_t>;

// What a receiver that holds every call's keys from the start reads of the calls' DATA.
std::set<Frame> readWithKeys(const Air& air, Band band);
// The frames of `readable` the listener did not read.
struct Listened;
std::size_t lostOf(const std::set<Frame>& readable, const Listened& listened);

struct Listened {
    std::vector<Heard> heard;
    std::vector<CallRecord> calls;
    std::set<Frame> frames;
    std::vector<std::vector<std::uint8_t>> items;
};
Listened listen(const std::vector<float>& audio, std::size_t piece = 480,
                std::span<const wire::Callsign> remembered = {});

}  // namespace ultra::monitor::test_air
