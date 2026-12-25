#include "app/heard_list.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <ranges>
#include <utility>
#include <variant>

namespace ultra::app {

namespace {

std::size_t itemBytes(const HeardList::Line& line) {
    const auto* read = std::get_if<monitor::ItemRead>(&line.heard.what);
    return read != nullptr ? read->item.bytes.size() : 0;
}

// Of the data it is part of, where it says so.
std::optional<RungCode> rungOf(const monitor::Heard& heard) {
    if (const auto* burst = std::get_if<monitor::BurstHeard>(&heard.what)) return burst->rung;
    if (const auto* data = std::get_if<monitor::DataHeard>(&heard.what)) return data->rung;
    return {};
}

// A station by what was heard of it before and what is told now, which may be of an earlier time: a
// block is opened minutes late once its key is known.
HeardList::Station latestOf(const HeardList::Station& before, const HeardList::Station& now) {
    const bool late = now.heard_at < before.heard_at;
    HeardList::Station latest = late ? before : now;
    const HeardList::Station& other = late ? now : before;
    if (!std::isfinite(latest.snr_db)) latest.snr_db = other.snr_db;
    if (!std::isfinite(latest.cfo_hz)) latest.cfo_hz = other.cfo_hz;
    if (!latest.rung) latest.rung = other.rung;
    latest.best_snr_db = std::fmax(before.best_snr_db, now.best_snr_db);
    return latest;
}

}  // namespace

std::chrono::system_clock::time_point AirClock::of(SampleTime at) const {
    const std::chrono::duration<double> ago(secondsFromSamples(samples - at));
    return utc - std::chrono::duration_cast<std::chrono::system_clock::duration>(ago);
}

void HeardList::add(monitor::Heard heard, const AirClock& clock) {
    if (heard.call != monitor::kNoCall) heard.call += before_;
    if (describe(heard) || resume(heard)) return;
    const Line& line =
        place({.id = next_id_++, .at = clock.of(heard.at), .heard = std::move(heard)});
    if (const auto* read = std::get_if<monitor::ItemRead>(&line.heard.what)) {
        item_bytes_ += read->item.bytes.size();
        (read->described ? ready_ : unnamed_).push_back(line.id);
    }
    noteStation(line);
    const auto* control = std::get_if<monitor::ControlHeard>(&line.heard.what);
    if (control != nullptr && line.heard.proven)
        if (const auto* ident = std::get_if<wire::Ident>(&control->frame.body); ident != nullptr) {
            noteName(ident->station);
            noteName(ident->peer);
        }
    drop();
}

void HeardList::add(const monitor::CallRecord& record, const AirClock& clock) {
    noteName(record.caller_sign);
    noteName(record.callee_sign);
    const monitor::CallNumber number = record.number + before_;
    auto known = std::ranges::find(calls_, number, [](const Call& c) { return c.record.number; });
    if (known == calls_.end()) {
        calls_.push_back({.first = clock.of(record.first), .last = {}, .record = record});
        known = std::prev(calls_.end());
    }
    known->record = record;
    known->record.number = number;
    known->last = clock.of(record.last);
    if (record.end) settle(number);
    if (calls_.size() > kMaxCalls) calls_.pop_front();
}

// The stream's samples order it: UTC is read anew at each look, some milliseconds off.
HeardList::Line& HeardList::place(Line line) {
    auto at = lines_.end();
    while (at != lines_.begin() && std::prev(at)->id >= first_id_ &&
           std::prev(at)->heard.at > line.heard.at)
        --at;
    return *lines_.insert(at, std::move(line));
}

void HeardList::close() {
    first_id_ = next_id_;
    for (Call& call : calls_) {
        if (!call.record.end) call.record.end = monitor::CallEnd::Lost;
        before_ = std::max(before_, call.record.number);
    }
    for (Station& station : stations_)
        station.heard_at = std::numeric_limits<SampleTime>::min();
    settle();
}

void HeardList::settle() {
    ready_.insert(ready_.end(), unnamed_.begin(), unnamed_.end());
    unnamed_.clear();
}

void HeardList::clear() {
    lines_.clear();
    calls_.clear();
    stations_.clear();
    unnamed_.clear();
    ready_.clear();
    item_bytes_ = 0;
}

void HeardList::noteName(const std::optional<wire::Callsign>& callsign) {
    if (!callsign || std::ranges::find(said_, *callsign) != said_.end()) return;
    said_.push_back(*callsign);
    names_.insert(names_.begin(), *callsign);
}

void HeardList::setNames(std::vector<wire::Callsign> names) {
    names_.assign(said_.rbegin(), said_.rend());
    names_.insert(names_.end(), names.rbegin(), names.rend());
}

bool HeardList::remembered(wire::StationHash station) const {
    return std::ranges::count(said_, station, wire::hashCallsign) != 1;
}

std::vector<std::uint64_t> HeardList::takeItems() {
    return std::exchange(ready_, {});
}

HeardList::Line* HeardList::find(std::uint64_t id) {
    const auto line = std::ranges::find(lines_, id, &Line::id);
    return line != lines_.end() ? &*line : nullptr;
}

std::optional<RungCode> HeardList::rungNow() const {
    const Call* now = nullptr;
    for (const Call& call : calls_)
        if (!call.record.end && (now == nullptr || call.last >= now->last)) now = &call;
    if (now == nullptr) return {};
    for (const Line& line : std::views::reverse(lines_))
        if (line.heard.call == now->record.number)
            if (const std::optional<RungCode> rung = rungOf(line.heard)) return rung;
    return {};
}

void HeardList::noteStation(const Line& line) {
    const monitor::Heard& heard = line.heard;
    if (!heard.proven || heard.from == wire::kNoStation) return;
    Station station{.hash = heard.from,
                    .last = line.at,
                    .band = heard.band,
                    .snr_db = heard.snr_db,
                    .cfo_hz = heard.cfo_hz,
                    .best_snr_db = heard.snr_db,
                    .rung = rungOf(heard),
                    .heard_at = heard.at};
    const auto known = std::ranges::find(stations_, heard.from, &Station::hash);
    if (known != stations_.end()) {
        const Station before = *known;
        stations_.erase(known);
        station = latestOf(before, station);
    }
    const auto later = std::ranges::find_if(
        stations_, [&](const Station& other) { return other.last > station.last; });
    stations_.insert(later, station);
    if (stations_.size() > kMaxStations) stations_.erase(stations_.begin());
}

// True for the word that a call goes on: what was told as another call is its own.
bool HeardList::resume(const monitor::Heard& heard) {
    const auto* resumed = std::get_if<monitor::CallResumed>(&heard.what);
    if (resumed == nullptr) return false;
    const monitor::CallNumber was = resumed->was + before_;
    for (Line& line : lines_)
        if (line.heard.call == was) line.heard.call = heard.call;
    std::erase_if(calls_, [was](const Call& call) { return call.record.number == was; });
    return true;
}

// True when it said what an item told before is, and so needs no line.
bool HeardList::describe(const monitor::Heard& late) {
    const auto* what = std::get_if<monitor::ItemDescribed>(&late.what);
    if (what == nullptr) return false;
    for (Line& line : lines_) {
        auto* read = std::get_if<monitor::ItemRead>(&line.heard.what);
        if (read == nullptr || line.heard.call != late.call || line.heard.from != late.from ||
            read->turn != what->turn || read->item.end != what->what.end)
            continue;
        read->item.metadata = what->what.metadata;
        read->described = true;
        if (std::erase(unnamed_, line.id) != 0) ready_.push_back(line.id);
    }
    return true;
}

// No name comes for the items of a call that ended.
void HeardList::settle(monitor::CallNumber ended) {
    std::erase_if(unnamed_, [&](std::uint64_t id) {
        const Line* line = find(id);
        const bool done = line == nullptr || line->heard.call == ended;
        if (done) ready_.push_back(id);
        return done;
    });
}

void HeardList::drop() {
    while (lines_.size() > kMaxLines || (item_bytes_ > kMaxItemBytes && lines_.size() > 1)) {
        item_bytes_ -= itemBytes(lines_.front());
        lines_.pop_front();
    }
}

}  // namespace ultra::app
