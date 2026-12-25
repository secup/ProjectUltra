#include "app/heard_items.hpp"

#include <algorithm>
#include <cstddef>
#include <variant>

#include "app/words.hpp"

namespace ultra::app {

namespace {

// Lines are numbered from 0: a part's number starts where theirs never comes.
std::uint64_t idOfPart(monitor::CallNumber call, std::uint16_t turn) {
    return std::uint64_t{1} << 63U | std::uint64_t{call} << 16U | turn;
}

// A turn whose size was not heard may still have given all its items.
bool isPart(const monitor::StreamRecord& stream) {
    return stream.total ? stream.held != 0 && !stream.whole()
                        : stream.held != 0 && stream.items == 0;
}

void addParts(const HeardList::Call& call, std::vector<HeardItem>& items) {
    const monitor::CallRecord& record = call.record;
    for (const monitor::StreamRecord& stream : record.streams)
        if (isPart(stream))
            items.push_back({.id = idOfPart(record.number, stream.turn),
                             .at = call.last,
                             .from = stream.from,
                             .to = stream.from == record.caller ? record.callee : record.caller,
                             .line = nullptr,
                             .part = &stream,
                             .going_on = !record.end});
}

}  // namespace

const monitor::ItemRead* HeardItem::read() const {
    return line != nullptr ? std::get_if<monitor::ItemRead>(&line->heard.what) : nullptr;
}

bool HeardItem::isMessage() const {
    const monitor::ItemRead* const item = read();
    return item != nullptr && item->described &&
           item->item.metadata.type == link::ContentType::Message;
}

std::vector<HeardItem> heardItems(const HeardList& heard) {
    std::vector<HeardItem> items;
    for (const HeardList::Line& line : heard.lines())
        if (std::holds_alternative<monitor::ItemRead>(line.heard.what))
            items.push_back({.id = line.id,
                             .at = line.at,
                             .from = line.heard.from,
                             .to = line.heard.to,
                             .line = &line});
    for (const HeardList::Call& call : heard.calls())
        addParts(call, items);
    std::ranges::stable_sort(items, {}, &HeardItem::at);
    return items;
}

std::string itemName(const HeardItem& item, std::size_t limit) {
    const monitor::ItemRead* const read = item.read();
    if (read == nullptr) return item.going_on ? "Under way" : "Not whole";
    if (!read->described) return "Name and type not heard";
    return summaryText(read->item.metadata, read->item.bytes, limit);
}

std::string itemSize(const HeardItem& item) {
    if (const monitor::ItemRead* const read = item.read()) return sizeText(read->item.bytes.size());
    return sizeText(item.part->total.value_or(item.part->held));
}

std::string itemState(const HeardItem& item) {
    if (item.line != nullptr) {
        if (item.line->saved.empty()) return "Checked";
        return item.line->on_disk ? "Checked, saved" : "Checked, not saved";
    }
    const monitor::StreamRecord& part = *item.part;
    std::string text = "Its size was not heard";
    if (part.total)
        text = std::to_string(100 * std::min(part.held, *part.total) / *part.total) + " % heard";
    return text + (item.going_on ? " so far" : ", not checked");
}

}  // namespace ultra::app
