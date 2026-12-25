#pragma once

// What the monitor heard, for every frontend to show: the lines, the calls and the stations, in
// UTC. Names and types that come late are put where they belong.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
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
        std::uint64_t id;  // never reused, counting in the order told
        std::chrono::system_clock::time_point at;
        monitor::Heard heard;
        std::string saved{};   // an item's: where it was saved, or why not; empty: nobody asked
        bool on_disk = false;  // it was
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
        double best_snr_db;
        std::optional<RungCode> rung;  // its last burst's
        SampleTime heard_at;           // `last` on this listening's air
    };

    void add(monitor::Heard heard, const AirClock& clock);
    void add(const monitor::CallRecord& record, const AirClock& clock);
    // The callsigns remembered, the least recently heard first.
    void setNames(std::vector<wire::Callsign> names);
    // The listening ended: what is still open was not heard to its end, and the next listening's
    // calls count on from these.
    void close();
    // No name comes any more for the items still without one: takeItems() has them.
    void settle();
    // Takes all away but the names. A call under way comes back with what is heard of it next.
    void clear();

    // The lines whose item is read and named, or never will be: each once.
    std::vector<std::uint64_t> takeItems();
    // None once it is gone.
    Line* find(std::uint64_t id);

    // By their time on the air, for a frame is decided on seconds later than one that began after
    // it, and one read late may be minutes old. One listening follows the other.
    const std::deque<Line>& lines() const { return lines_; }
    const std::deque<Call>& calls() const { return calls_; }            // in the order first heard
    const std::vector<Station>& stations() const { return stations_; }  // the latest heard last
    // Those known, for stationText: of two with one hash the first is shown, one a checksum proved
    // since before any only remembered, and of these the latest heard.
    std::span<const wire::Callsign> names() const { return names_; }
    // The speed of the latest data of the call on the air; none without a call that goes on, or
    // before its first data.
    std::optional<RungCode> rungNow() const;
    // Whether the station's name is only remembered from another day: nothing heard since has
    // proved it, and another station's hash may be the same. Also where two were proved with that
    // hash.
    bool remembered(wire::StationHash station) const;

   private:
    void noteStation(const Line& line);
    void noteName(const std::optional<wire::Callsign>& callsign);
    bool describe(const monitor::Heard& late);
    bool resume(const monitor::Heard& heard);
    void settle(monitor::CallNumber ended);
    void drop();
    Line& place(Line line);

    std::deque<Line> lines_;
    std::deque<Call> calls_;
    std::vector<Station> stations_;
    std::vector<wire::Callsign> names_;   // said_, then those remembered, the latest first
    std::vector<wire::Callsign> said_;    // those a checksum proved by their callsign
    std::vector<std::uint64_t> unnamed_;  // lines whose item waits for its name
    std::vector<std::uint64_t> ready_;
    std::size_t item_bytes_ = 0;
    std::uint64_t next_id_ = 0;
    std::uint64_t first_id_ = 0;                     // this listening's
    monitor::CallNumber before_ = monitor::kNoCall;  // the last call of the listening before
};

}  // namespace ultra::app
