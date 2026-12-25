// The stations and calls of the heard list: by the right callsign, and at the time they were heard.

#include <algorithm>
#include <chrono>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/contact_log.hpp"
#include "app/heard_list.hpp"
#include "app/heard_log.hpp"
#include "app/monitor_words.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

constexpr AirClock kClock{.utc = std::chrono::sys_days{std::chrono::days{20000}},
                          .samples = 4800000};

// Two callsigns of one 24-bit hash: the first pair among W0AAA, W0AAB, ... W9ZZZ.
std::pair<wire::Callsign, wire::Callsign> twins() {
    std::vector<wire::Callsign> all;
    std::string text = "W0AAA";
    for (text[1] = '0'; text[1] <= '9'; ++text[1])
        for (text[2] = 'A'; text[2] <= 'Z'; ++text[2])
            for (text[3] = 'A'; text[3] <= 'Z'; ++text[3])
                for (text[4] = 'A'; text[4] <= 'Z'; ++text[4])
                    all.push_back(wire::makeCallsign(text).value_or(wire::Callsign{}));
    const auto hash = [](const wire::Callsign& c) { return wire::hashCallsign(c).value; };
    std::ranges::stable_sort(all, {}, hash);
    const auto twin = std::ranges::adjacent_find(all, {}, hash);
    return twin != all.end() ? std::pair(*twin, *std::next(twin)) : std::pair(all[0], all[0]);
}

monitor::Heard identOf(const wire::Callsign& station) {
    const wire::StationHash hash = wire::hashCallsign(station);
    return {.at = samplesFromSeconds(90.0),
            .band = Band::Wide,
            .from = hash,
            .to = wire::kEveryStation,
            .proven = true,
            .snr_db = 10.0,
            .cfo_hz = 3.0,
            .what = monitor::ControlHeard{{.seq = 0,
                                           .from = hash,
                                           .to = wire::kEveryStation,
                                           .body = wire::Ident{.station = station, .peer = {}}}}};
}

monitor::Heard burstAt(double seconds, wire::StationHash from, double snr_db) {
    return {.at = samplesFromSeconds(seconds),
            .band = Band::Wide,
            .call = 1,
            .from = from,
            .to = wire::StationHash{0x654321},
            .proven = true,
            .snr_db = snr_db,
            .cfo_hz = 3.0,
            .what = monitor::BurstHeard{.rung = RungCode{5}, .members = 2}};
}

}  // namespace

// The one that identified is shown, not the one remembered with the same hash.
ULTRA_TEST(ofTwoStationsWithOneHashTheOneHeardIsShown) {
    const auto [remembered, heard] = twins();
    CHECK(remembered != heard);
    const wire::StationHash station = wire::hashCallsign(heard);
    HeardList list;
    list.setNames({remembered});
    CHECK(markedText(list, station) == callsignText(remembered) + " (remembered)");
    list.add(identOf(heard), kClock);
    for (const auto& names : {std::vector{remembered, heard}, std::vector{heard, remembered}}) {
        list.setNames(names);
        CHECK(markedText(list, station) == callsignText(heard));
    }
    // A call's own frames say which it was, and with both heard the hash alone does not.
    list.add(identOf(remembered), kClock);
    CHECK(list.remembered(station));
    const monitor::CallRecord call{.number = 1,
                                   .band = Band::Wide,
                                   .caller = station,
                                   .callee = wire::StationHash{0x654321},
                                   .caller_sign = heard,
                                   .first = 0,
                                   .last = 0};
    list.add(call, kClock);
    CHECK(callText(call, list.names()).starts_with(callsignText(heard) + " to #654321: "));
    CHECK(heardLog(list).find(callsignText(heard) + " to #654321: ") != std::string::npos);
}

// A block opened late was on the air minutes before what its station sent since.
ULTRA_TEST(aBlockOpenedLateMovesNoStationBack) {
    constexpr wire::StationHash kFirst{0x111111};
    constexpr wire::StationHash kSecond{0x222222};
    HeardList list;
    list.add(burstAt(80.0, kFirst, 10.0), kClock);
    list.add(burstAt(90.0, kSecond, 10.0), kClock);
    list.add(burstAt(30.0, kFirst, 20.0), kClock);
    CHECK(list.stations().size() == 2 && list.stations().back().hash == kSecond);
    const HeardList::Station first = list.stations().front();
    CHECK(first.last == kClock.of(samplesFromSeconds(80.0)));
    CHECK(first.snr_db == 10.0 && first.best_snr_db == 20.0);
    list.close();  // another listening's air starts anew
    list.add(burstAt(5.0, kFirst, 7.0),
             {.utc = kClock.utc + std::chrono::hours{1}, .samples = samplesFromSeconds(6.0)});
    CHECK(list.stations().back().hash == kFirst && list.stations().back().snr_db == 7.0);
}

// What was told as another call belongs to the one that goes on, also in a later listening.
ULTRA_TEST(aCallThatGoesOnTakesItsLinesBack) {
    HeardList list;
    const auto record = [](monitor::CallNumber number) {
        return monitor::CallRecord{.number = number,
                                   .band = Band::Wide,
                                   .caller = wire::StationHash{0x111111},
                                   .callee = wire::StationHash{0x654321},
                                   .first = 0,
                                   .last = 0};
    };
    list.add(record(1), kClock);
    list.close();
    list.add(record(1), kClock);
    list.add(record(2), kClock);
    monitor::Heard burst = burstAt(90.0, wire::StationHash{0x111111}, 10.0);
    burst.call = 2;
    list.add(burst, kClock);
    burst.call = 1;
    burst.what = monitor::CallResumed{.was = 2};
    list.add(burst, kClock);
    CHECK(list.lines().size() == 1 && list.lines().front().heard.call == 2);
    CHECK(list.calls().size() == 2 && list.calls().back().record.number == 2);
}

}  // namespace ultra::app
