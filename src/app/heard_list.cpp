#include "app/heard_list.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <variant>

namespace ultra::app {

namespace {

std::size_t itemBytes(const HeardList::Line& line) {
    const auto* read = std::get_if<monitor::ItemRead>(&line.heard.what);
    return read != nullptr ? read->item.bytes.size() : 0;
}

}  // namespace

std::chrono::system_clock::time_point AirClock::of(SampleTime at) const {
    const std::chrono::duration<double> ago(secondsFromSamples(samples - at));
    return utc - std::chrono::duration_cast<std::chrono::system_clock::duration>(ago);
}

void HeardList::add(monitor::Heard heard, const AirClock& clock) {
    if (heard.call != monitor::kNoCall) heard.call += before_;
    if (describe(heard)) return;
    const bool ends = std::holds_alternative<monitor::CallEnded>(heard.what);
    lines_.push_back(
        {.id = next_id_++, .at = clock.of(heard.at), .heard = std::move(heard), .saved = {}});
    const Line& line = lines_.back();
    if (const auto* read = std::get_if<monitor::ItemRead>(&line.heard.what)) {
        item_bytes_ += read->item.bytes.size();
        (read->described ? ready_ : unnamed_).push_back(line.id);
    }
    noteStation(line);
    if (ends) settle(line.heard.call);
    drop();
}

void HeardList::add(const monitor::CallRecord& record, const AirClock& clock) {
    const monitor::CallNumber number = record.number + before_;
    auto known = std::ranges::find(calls_, number, [](const Call& c) { return c.record.number; });
    if (known == calls_.end()) {
        calls_.push_back({.first = clock.of(record.first), .last = {}, .record = record});
        known = std::prev(calls_.end());
    }
    known->record = record;
    known->record.number = number;
    known->last = clock.of(record.last);
    if (calls_.size() > kMaxCalls) calls_.pop_front();
}

void HeardList::close() {
    for (Call& call : calls_) {
        if (!call.record.end) call.record.end = monitor::CallEnd::Lost;
        before_ = std::max(before_, call.record.number);
    }
    ready_.insert(ready_.end(), unnamed_.begin(), unnamed_.end());
    unnamed_.clear();
}

std::vector<std::uint64_t> HeardList::takeItems() {
    return std::exchange(ready_, {});
}

HeardList::Line* HeardList::find(std::uint64_t id) {
    const auto line = std::ranges::lower_bound(lines_, id, {}, &Line::id);
    return line != lines_.end() && line->id == id ? &*line : nullptr;
}

void HeardList::noteStation(const Line& line) {
    const monitor::Heard& heard = line.heard;
    if (!heard.proven || heard.from == wire::kNoStation) return;
    Station station{.hash = heard.from,
                    .last = line.at,
                    .band = heard.band,
                    .snr_db = heard.snr_db,
                    .cfo_hz = heard.cfo_hz};
    const auto known = std::ranges::find(stations_, heard.from, &Station::hash);
    if (known != stations_.end()) {
        if (!std::isfinite(station.snr_db)) station.snr_db = known->snr_db;
        if (!std::isfinite(station.cfo_hz)) station.cfo_hz = known->cfo_hz;
        stations_.erase(known);
    }
    stations_.push_back(station);
    if (stations_.size() > kMaxStations) stations_.erase(stations_.begin());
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
