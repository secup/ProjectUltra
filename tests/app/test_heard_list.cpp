// The heard list: names that come late, calls of one listening after another, and its bounds.

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "app/heard_list.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

constexpr wire::StationHash kSender{0x123456};
constexpr AirClock kClock{.utc = std::chrono::sys_days{std::chrono::days{20000}},
                          .samples = 4800000};

template <typename What>
monitor::Heard heardAt(double seconds, What what, monitor::CallNumber call = 1) {
    return {.at = samplesFromSeconds(seconds),
            .band = Band::Wide,
            .call = call,
            .from = kSender,
            .to = wire::StationHash{0x654321},
            .proven = true,
            .snr_db = 10.0,
            .cfo_hz = 3.0,
            .what = std::move(what)};
}

monitor::ItemRead itemOf(std::uint16_t turn, std::uint32_t end, std::size_t bytes = 5) {
    return {.item = {.metadata = {}, .bytes = std::vector<std::uint8_t>(bytes), .end = end},
            .turn = turn,
            .described = false};
}

monitor::ItemDescribed nameOf(std::uint16_t turn, std::uint32_t end, const std::string& name) {
    return {.what = {.end = end, .metadata = {.type = link::ContentType::File, .name = name}},
            .turn = turn};
}

}  // namespace

// Offsets restart with the turn, so both items end at 50.
ULTRA_TEST(aLateNameGoesToItsOwnItem) {
    HeardList list;
    list.add(heardAt(90.0, itemOf(0, 50)), kClock);
    list.add(heardAt(91.0, itemOf(1, 50)), kClock);
    CHECK(list.takeItems().empty());
    list.add(heardAt(92.0, nameOf(1, 50, "photo.jpg")), kClock);
    CHECK(list.lines().size() == 2);
    CHECK(list.takeItems() == std::vector<std::uint64_t>{1});
    CHECK(std::get<monitor::ItemRead>(list.lines()[1].heard.what).item.metadata.name ==
          "photo.jpg");
    CHECK(!std::get<monitor::ItemRead>(list.lines()[0].heard.what).described);
    // The other is given up on once its call has ended.
    list.add(heardAt(93.0, monitor::CallEnded{monitor::CallEnd::Lost}), kClock);
    CHECK(list.takeItems() == std::vector<std::uint64_t>{0});
    CHECK(list.takeItems().empty());
}

ULTRA_TEST(whatIsHeardHasItsTimeAndItsStation) {
    HeardList list;
    list.add(heardAt(90.0, monitor::Unread{}), kClock);
    CHECK(list.lines().front().at == kClock.utc - std::chrono::seconds{10});
    CHECK(list.stations().size() == 1 && list.stations().front().hash == kSender);
    monitor::Heard guess = heardAt(95.0, monitor::Unread{});
    guess.proven = false;
    guess.from = wire::StationHash{0x777777};
    list.add(guess, kClock);
    CHECK(list.stations().size() == 1);  // nothing vouches for that one
}

ULTRA_TEST(anotherListeningsCallsAreOthers) {
    HeardList list;
    const auto record = [](SampleTime at) {
        return monitor::CallRecord{.number = 1,
                                   .band = Band::Wide,
                                   .caller = kSender,
                                   .callee = kSender,
                                   .first = at,
                                   .last = at};
    };
    list.add(record(0), kClock);
    list.close();
    list.add(record(0), kClock);
    list.add(heardAt(1.0, monitor::Unread{}), kClock);
    CHECK(list.calls().size() == 2);
    CHECK(list.calls().front().record.end == monitor::CallEnd::Lost);
    CHECK(list.calls().back().record.number == 2 && !list.calls().back().record.end);
    CHECK(list.lines().back().heard.call == 2);
}

ULTRA_TEST(theListIsBounded) {
    HeardList list;
    for (std::size_t i = 0; i < HeardList::kMaxLines + 10; ++i)
        list.add(heardAt(1.0, monitor::Unread{}), kClock);
    CHECK(list.lines().size() == HeardList::kMaxLines && list.lines().front().id == 10);
    list.add(heardAt(1.0, itemOf(0, 1, HeardList::kMaxItemBytes)), kClock);
    list.add(heardAt(1.0, itemOf(0, 2, 1)), kClock);
    CHECK(list.lines().size() == 1);
    CHECK(list.find(0) == nullptr && list.find(list.lines().front().id) != nullptr);
}

}  // namespace ultra::app
