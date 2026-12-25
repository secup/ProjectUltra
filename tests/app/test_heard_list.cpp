// The heard list: names that come late, calls of one listening after another, and its bounds.

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "app/heard_items.hpp"
#include "app/heard_list.hpp"
#include "app/heard_log.hpp"
#include "app/monitor_words.hpp"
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

monitor::CallRecord callOf(monitor::CallNumber number, double last,
                           std::optional<monitor::CallEnd> end = {}) {
    return {.number = number,
            .band = Band::Wide,
            .caller = kSender,
            .callee = wire::StationHash{0x654321},
            .first = samplesFromSeconds(80.0),
            .last = samplesFromSeconds(last),
            .end = end};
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
    list.add(callOf(1, 93.0, monitor::CallEnd::Lost), kClock);
    CHECK(list.takeItems() == std::vector<std::uint64_t>{0});
    CHECK(list.takeItems().empty());
    // One read only then, its key known late, waits for nothing.
    list.add(heardAt(85.0, itemOf(2, 50)), kClock);
    list.add(callOf(1, 93.0, monitor::CallEnd::Disconnected), kClock);
    CHECK(list.takeItems() == std::vector<std::uint64_t>{2});
}

ULTRA_TEST(theSpeedOnTheAirIsTheLatestCallsUntilItEnds) {
    HeardList list;
    list.add(callOf(1, 90.0), kClock);
    CHECK(!list.rungNow());  // no data yet
    list.add(heardAt(90.0, monitor::BurstHeard{.rung = RungCode{5}, .members = 2}), kClock);
    list.add(heardAt(91.0, monitor::Unread{}), kClock);
    CHECK(list.rungNow() == RungCode{5});
    list.add(callOf(2, 95.0), kClock);
    list.add(heardAt(95.0, monitor::BurstHeard{.rung = RungCode{7}, .members = 2}, 2), kClock);
    CHECK(list.rungNow() == RungCode{7});
    list.add(callOf(2, 96.0, monitor::CallEnd::Disconnected), kClock);
    CHECK(list.rungNow() == RungCode{5});
    list.close();
    CHECK(!list.rungNow());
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

// A frame is told when it is decided, seconds after others that began later.
ULTRA_TEST(theLinesStandByTheirTimeOnTheAir) {
    HeardList list;
    const auto order = [&list] {
        std::vector<std::uint64_t> ids;
        for (const HeardList::Line& line : list.lines())
            ids.push_back(line.id);
        return ids;
    };
    for (const double at : {50.0, 80.0, 80.0, 60.0})
        list.add(heardAt(at, monitor::Unread{}), kClock);
    CHECK((order() == std::vector<std::uint64_t>{0, 3, 1, 2}));
    CHECK(list.find(3) != nullptr && list.find(3)->heard.at == samplesFromSeconds(60.0));
    list.close();  // the next listening's samples count from its own start
    for (const double at : {20.0, 10.0})
        list.add(heardAt(at, monitor::Unread{}), kClock);
    CHECK((order() == std::vector<std::uint64_t>{0, 3, 1, 2, 5, 4}));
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

ULTRA_TEST(aStationKeepsItsBestSnrAndItsLastSpeed) {
    HeardList list;
    const RungCode fast = kOfdmRungCodes.back();
    list.add(heardAt(90.0, monitor::BurstHeard{.rung = fast, .members = 4}), kClock);
    monitor::Heard weaker = heardAt(91.0, monitor::Unread{});
    weaker.snr_db = 4.0;
    list.add(weaker, kClock);
    weaker.snr_db = std::numeric_limits<double>::quiet_NaN();
    list.add(weaker, kClock);
    const HeardList::Station& station = list.stations().front();
    CHECK(station.best_snr_db == 10.0 && station.snr_db == 4.0 && station.rung == fast);
}

// A name off the disk is only a guess until the station itself has given it.
ULTRA_TEST(aRememberedNameIsMarkedUntilItIsHeard) {
    const wire::Callsign name = wire::makeCallsign("W1AW").value_or(wire::Callsign{});
    const wire::StationHash station = wire::hashCallsign(name);
    HeardList list;
    list.setNames({name});
    CHECK(list.remembered(station) && markedText(list, station) == "W1AW (remembered)");
    CHECK(markedText(list, kSender) == "#123456" && markedText(list, wire::kEveryStation) == "all");
    monitor::Heard ident =
        heardAt(90.0, monitor::ControlHeard{{.seq = 0,
                                             .from = station,
                                             .to = wire::kEveryStation,

                                             .body = wire::Ident{.station = name, .peer = {}}}});
    ident.proven = false;
    list.add(ident, kClock);
    CHECK(list.remembered(station));
    ident.proven = true;
    list.add(ident, kClock);
    CHECK(!list.remembered(station) && markedText(list, station) == "W1AW");
}

ULTRA_TEST(aClearedListKeepsItsNames) {
    HeardList list;
    list.setNames({wire::makeCallsign("W1AW").value_or(wire::Callsign{})});
    list.add(heardAt(90.0, itemOf(0, 50)), kClock);
    list.settle();
    CHECK(list.takeItems() == std::vector<std::uint64_t>{0});
    list.clear();
    CHECK(list.lines().empty() && list.calls().empty() && list.stations().empty());
    CHECK(list.names().size() == 1);
    list.add(heardAt(91.0, itemOf(0, 60)), kClock);
    CHECK(list.lines().front().id == 1);
}

ULTRA_TEST(whatWasHeardInPartIsListedWithWhatIsWhole) {
    HeardList list;
    monitor::ItemRead photo = itemOf(0, 50, 1200);
    photo.described = true;
    photo.item.metadata = {.type = link::ContentType::File, .name = "photo.jpg"};
    list.add(heardAt(70.0, photo), kClock);
    monitor::CallRecord call{.number = 1,
                             .band = Band::Wide,
                             .caller = kSender,
                             .callee = wire::StationHash{0x654321},
                             .first = samplesFromSeconds(60.0),
                             .last = samplesFromSeconds(95.0)};
    call.streams = {{.from = kSender, .turn = 0, .held = 50, .total = 50, .items = 1},
                    {.from = wire::StationHash{0x654321}, .turn = 1, .held = 4400, .total = 6000},
                    {.from = kSender, .turn = 2, .held = 300}};
    list.add(call, kClock);
    const std::vector<HeardItem> items = heardItems(list);
    CHECK(items.size() == 3);
    if (items.size() != 3) return;
    CHECK(itemName(items[0], 100) == "photo.jpg" && itemState(items[0]) == "Verified");
    CHECK(items[1].from == wire::StationHash{0x654321} && items[1].to == kSender);
    CHECK(itemSize(items[1]) == "6.0 kB" && itemState(items[1]) == "73 %");
    CHECK(itemSize(items[2]) == "300 bytes" && itemName(items[2], 100) == "Receiving");
    CHECK(itemState(items[2]) == "Size unknown");
    CHECK(items[1].id != items[2].id && items[1].id == heardItems(list)[1].id);
    list.close();
    CHECK(itemState(heardItems(list)[1]) == "73 %, unverified");
    const std::string log = heardLog(list);
    CHECK(log.find(" 23:59:30  #123456 to #654321: file photo.jpg, 1.2 kB, SNR 10.0 dB, "
                   "+3.0 Hz off\n") != std::string::npos);
    CHECK(log.find("Signal lost, 0 frames received, 0 missed\n") != std::string::npos);
}

}  // namespace ultra::app
