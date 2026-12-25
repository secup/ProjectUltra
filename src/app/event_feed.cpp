#include "app/event_feed.hpp"

namespace ultra::app {

EventFeed::Reader EventFeed::open() {
    Reader reader = std::make_shared<std::deque<Event>>();
    readers_.push_back(reader);
    return reader;
}

void EventFeed::tell(const Event& event) {
    std::erase_if(readers_, [&event](const std::weak_ptr<std::deque<Event>>& kept) {
        const Reader reader = kept.lock();
        if (reader) reader->push_back(event);
        return !reader;
    });
}

}  // namespace ultra::app
