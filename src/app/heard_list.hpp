#pragma once

// What the monitor heard, for every frontend to show: the lines, the calls and the stations, in
// UTC. Names and types that come late are put where they belong.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <span>
#include <string>
#include <vector>

#include "base/sample_time.hpp"
#include "monitor/heard.hpp"
#include "wire/station.hpp"

namespace ultra::app {

// The card's clock read against this computer's, both now: its drift cannot add up.
struct AirClock {
    std::chrono::system_clock::time_point utc;
    SampleTime samples;

    std::chrono::system_clock::time_point of(SampleTime at) const;
};

class HeardList {
   public:
    // The oldest line goes when there are more, or when their items hold more bytes.
    static constexpr std::size_t kMaxLines = 10000;
    static constexpr std::size_t kMaxItemBytes = std::size_t{64} << 20U;
    static constexpr std::size_t kMaxCalls = 1000;
    static constexpr std::size_t kMaxStations = 1000;

    struct Line {
        std::uint64_t id;  // never reused; the list's order
        std::chrono::system_clock::time_point at;
        monitor::Heard heard;
        std::string saved;  // an item's: where it was saved, or why not; empty: nobody asked
    };
    struct Call {
        std::chrono::system_clock::time_point first;
        std::chrono::system_clock::time_point last;
        monitor::CallRecord record;
    };
    // One that a checksum vouches for.
    struct Station {
        wire::StationHash hash;
        std::chrono::system_clock::time_point last;
        Band band;
        double snr_db;  // NaN where not measured yet, as cfo_hz
        double cfo_hz;
    };

    void add(monitor::Heard heard, const AirClock& clock);
    void add(const monitor::CallRecord& record, const AirClock& clock);
    void setNames(std::vector<wire::Callsign> names) { names_ = std::move(names); }
    // The listening ended: what is still open was not heard to its end, and the next listening's
    // calls count on from these.
    void close();

    // The lines whose item is read and named, or never will be: each once.
    std::vector<std::uint64_t> takeItems();
    // None once it is gone.
    Line* find(std::uint64_t id);

    const std::deque<Line>& lines() const { return lines_; }
    const std::deque<Call>& calls() const { return calls_; }            // in the order first heard
    const std::vector<Station>& stations() const { return stations_; }  // the latest heard last
    std::span<const wire::Callsign> names() const { return names_; }

   private:
    void noteStation(const Line& line);
    bool describe(const monitor::Heard& late);
    void settle(monitor::CallNumber ended);
    void drop();

    std::deque<Line> lines_;
    std::deque<Call> calls_;
    std::vector<Station> stations_;
    std::vector<wire::Callsign> names_;
    std::vector<std::uint64_t> unnamed_;  // lines whose item waits for its name
    std::vector<std::uint64_t> ready_;
    std::size_t item_bytes_ = 0;
    std::uint64_t next_id_ = 0;
    monitor::CallNumber before_ = monitor::kNoCall;  // the last call of the listening before
};

}  // namespace ultra::app
