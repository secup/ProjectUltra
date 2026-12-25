// What a host is told unasked: how often, and nothing twice.

#include <string>

#include "app/tnc/telemetry.hpp"
#include "check.hpp"

namespace ultra::app::tnc {

ULTRA_TEST(aBacklogIsToldAtBothEndsAndNowAndThenBetween) {
    Replies replies;
    Telemetry telemetry(replies);
    telemetry.begin(0.0);
    telemetry.backlog(0, 0.0);
    CHECK(replies.take().empty());
    telemetry.backlog(1, 0.01);
    CHECK(replies.take() == "BUFFER 1\r");
    telemetry.backlog(900, 0.1);
    CHECK(replies.take().empty());
    telemetry.backlog(900, 0.6);
    CHECK(replies.take() == "BUFFER 900\r");
    telemetry.backlog(900, 20.0);
    CHECK(replies.take().empty());
    telemetry.backlog(900, 20.7);
    CHECK(replies.take() == "BUFFER 900\r");
    telemetry.backlog(0, 20.8);
    telemetry.backlog(0, 90.0);
    CHECK(replies.take() == "BUFFER 0\r");
}

ULTRA_TEST(aCallsReadingsAreToldAsTheyChange) {
    Replies replies;
    Telemetry telemetry(replies);
    telemetry.begin(0.0);
    StationSnapshot station;
    station.call.snr_db = 12.3;
    station.frequency = Frequency{};
    telemetry.look(station, 1.0);
    CHECK(replies.take().empty());  // no call
    station.call.phase = CallPhase::Connected;
    station.speed.rung_bps = 1234.6;
    telemetry.look(station, 2.0);
    telemetry.look(station, 3.0);
    CHECK(replies.take() == "SN 12.3\rBITRATE (0) 1235 BPS\r");
    station.call.snr_db = -0.01;
    telemetry.look(station, 4.0);
    CHECK(replies.take() == "SN 0.0\r");
    station.frequency->reading.use = rx::ChannelUse::Busy;
    telemetry.look(station, 5.0);
    telemetry.look(station, 6.0);
    station.frequency->reading.use = rx::ChannelUse::Clear;
    telemetry.look(station, 7.0);
    CHECK(replies.take() == "BUSY ON\rBUSY OFF\r");
}

ULTRA_TEST(theFiguresOfACallAreItsRungs) {
    StationSnapshot station;
    station.call.phase = CallPhase::Connected;
    station.call.snr_db = -7.25;
    station.call.rung = kRungs.front().code;
    station.speed.rung_bps = 22.2;
    CHECK(statsLine(station, 17)
              .ends_with(" rate=3/14 mod=spread-spectrum mode=ROBUST snr=-7.2 "
                         "snr_source=last_frame bps=22 backlog=17"));
}

}  // namespace ultra::app::tnc
