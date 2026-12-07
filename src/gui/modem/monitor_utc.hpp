#pragma once

// UTC wall time of monitor events: operators log in UTC to the second (HH:MM:SSZ), so a monitor's
// log can be matched line by line against another station's. One formatter for the GUI's Monitor
// window, its saved log, the TNC's MONITOR lines and the TNC console (2026-12-07).
//
// Pure arithmetic on milliseconds since the Unix epoch (no gmtime: no shared static state, the same
// result on every platform, CTest-pinned). A negative time is "not known" and formats as "-".

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>

namespace ultra {
namespace gui {

inline int64_t utcNowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

// The UTC time at which an event's audio was heard. The monitor reads audio `backlog_ms` behind the
// newest sample it was given, which arrived at about `utc_now_ms`; the event is `fed_ms - t_ms` of
// audio before the end of what the monitor has read. Re-anchored on every block, so the soundcard's
// ppm offset from the system clock never accumulates; the error is the producer's chunk (the newest
// sample arrived up to one push before `utc_now_ms`).
inline int64_t utcOfAudioMs(int64_t t_ms, int64_t fed_ms, int64_t backlog_ms, int64_t utc_now_ms) {
    return utc_now_ms - backlog_ms - (fed_ms - t_ms);
}

struct UtcFields {
    int year = 1970, month = 1, day = 1, hour = 0, minute = 0, second = 0;
};

// Civil date from days since 1970-01-01 (proleptic Gregorian; the days-from-civil inverse).
inline UtcFields utcFields(int64_t utc_ms) {
    const int64_t secs = utc_ms >= 0 ? utc_ms / 1000 : -((-utc_ms + 999) / 1000);
    int64_t days = secs >= 0 ? secs / 86400 : -((-secs + 86399) / 86400);
    const int64_t sod = secs - days * 86400;
    UtcFields f;
    f.hour = static_cast<int>(sod / 3600);
    f.minute = static_cast<int>((sod % 3600) / 60);
    f.second = static_cast<int>(sod % 60);
    days += 719468;
    const int64_t era = (days >= 0 ? days : days - 146096) / 146097;
    const int64_t doe = days - era * 146097;
    const int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const int64_t mp = (5 * doy + 2) / 153;
    f.day = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
    f.month = static_cast<int>(mp < 10 ? mp + 3 : mp - 9);
    f.year = static_cast<int>(yoe + era * 400 + (f.month <= 2 ? 1 : 0));
    return f;
}

// "19:33:51Z"
inline std::string utcClock(int64_t utc_ms) {
    if (utc_ms < 0) return "-";
    const UtcFields f = utcFields(utc_ms);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%02d:%02d:%02dZ", f.hour, f.minute, f.second);
    return buf;
}

// "2026-12-07 19:33:51Z" (a saved log: the date too)
inline std::string utcDateTime(int64_t utc_ms) {
    if (utc_ms < 0) return "-";
    const UtcFields f = utcFields(utc_ms);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02dZ", f.year, f.month, f.day,
                  f.hour, f.minute, f.second);
    return buf;
}

// "20261207_193351Z" (a file name)
inline std::string utcFileStamp(int64_t utc_ms) {
    if (utc_ms < 0) return "unknown";
    const UtcFields f = utcFields(utc_ms);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02dZ", f.year, f.month, f.day, f.hour,
                  f.minute, f.second);
    return buf;
}

}  // namespace gui
}  // namespace ultra
