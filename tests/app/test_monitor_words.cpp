// What the monitor hears, in the words every frontend shows.

#include <array>
#include <string>
#include <vector>

#include "app/monitor_words.hpp"
#include "check.hpp"
#include "monitor/heard.hpp"
#include "wire/station.hpp"

namespace ultra::app {

namespace {

wire::Callsign named(const char* text) {
    return wire::makeCallsign(text).value_or(wire::Callsign{});
}

monitor::Heard heardFrom(const wire::Callsign& from, const wire::Callsign& to) {
    return {.at = 0,
            .band = Band::Wide,
            .from = wire::hashCallsign(from),
            .to = wire::hashCallsign(to),
            .snr_db = 0.0,
            .cfo_hz = 0.0,
            .what = monitor::Unread{}};
}

}  // namespace

ULTRA_TEST(aStationIsNamedOnlyOnceItsCallsignIsKnown) {
    const wire::Callsign a = named("VE2ABC");
    const wire::Callsign b = named("W1AW");
    const monitor::Heard heard = heardFrom(a, b);
    CHECK(heardText(heard, std::array{a, b}) == "VE2ABC to W1AW: transmission not readable");
    const std::string hashed = heardText(heard, std::array{b});
    CHECK(hashed.starts_with("#") && hashed.find(" to W1AW: ") == 7);
    CHECK(stationText(wire::StationHash{0x3FA91C}, {}) == "#3FA91C");
}

// Received text cannot move a terminal's cursor or fill its screen.
ULTRA_TEST(aReceivedMessageStaysOnOneLine) {
    monitor::Heard heard = heardFrom(named("VE2ABC"), named("W1AW"));
    std::string text = "two\nlines\x1b[2J\x7f\xC2\x9B\xE2\x80\xAE\xFF";
    text.append(1000, 'x');
    monitor::ItemRead read{.item = {}, .turn = 0, .described = true};
    read.item.bytes.assign(text.begin(), text.end());
    heard.what = read;
    const std::string shown = heardText(heard, {});
    CHECK(shown.size() < 300 &&
          shown.find("message: two lines\\x1B[2J\\x7F\\x9B\\u202E\\xFFx") != std::string::npos);
    for (const char c : shown)
        CHECK(static_cast<unsigned char>(c) >= 0x20U && c != '\x7f');
    read.described = false;
    heard.what = read;
    CHECK(heardText(heard, {}).ends_with("name and type not heard"));
}

ULTRA_TEST(whatWasHeardOfAStreamIsToldInFull) {
    const wire::Callsign a = named("VE2ABC");
    const monitor::StreamRecord stream{.from = wire::hashCallsign(a),
                                       .turn = 0,
                                       .held = 4396,
                                       .holes = 1,
                                       .total = 6026,
                                       .items = 0};
    CHECK(streamText(stream, std::array{a}) ==
          "From VE2ABC: 4396 of 6026 bytes received (72 %), 1 gap, 0 items complete");
}

// A host program reads these lines: they stay as they are.
ULTRA_TEST(anUnreadableSignalAndACallsEndAreTold) {
    const std::array names{named("VE2ABC"), named("W1AW")};
    monitor::Heard heard = heardFrom(names[0], names[1]);
    heard.what = monitor::NotReadable{
        .start = 0,
        .samples = samplesFromMs(8000),
        .signal = rx::HeardSignal{
            .kind = rx::ChannelSignal::Line, .frequency_hz = 1450.0, .over_noise_db = 12.0}};
    CHECK(whatText(heard) == "on the air for 8 s, not readable: 1450 Hz, 12 dB over the noise");
    heard.what = monitor::CallEnded{monitor::CallEnd::Disconnected};
    CHECK(whatText(heard) == "call ended by its Disconnect");
}

ULTRA_TEST(whatIsOnTheAirIsSaid) {
    monitor::OnAir air;
    CHECK(airText(air).empty());
    air.channel.use = rx::ChannelUse::Clear;
    CHECK(airText(air) == "No Signal Heard");
    air.channel.use = rx::ChannelUse::Busy;
    air.channel.signal = rx::HeardSignal{
        .kind = rx::ChannelSignal::Line, .frequency_hz = 1450.0, .over_noise_db = 12.0};
    CHECK(airText(air) == "Channel Busy: 1450 Hz, 12 dB over the noise");
    air.unread_for = samplesFromMs(8000);
    CHECK(airText(air) == "Unreadable Signal, 8 s");
    air.reading = true;
    CHECK(airText(air) == "Receiving");
}

ULTRA_TEST(aFrameSentAgainIsSaidSo) {
    const monitor::Heard heard{
        .at = 0,
        .band = Band::Wide,
        .proven = true,
        .snr_db = 20.0,
        .cfo_hz = 0.0,
        .what = monitor::DataHeard{
            .header = {.seq = 13, .offset = 0, .from_origin = 0, .move_epoch = 0},
            .turn = 0,
            .bytes = 854,
            .rung = RungCode{5},
            .again = true}};
    CHECK(whatText(heard) == "frame 13 again, 854 bytes");
}

}  // namespace ultra::app
