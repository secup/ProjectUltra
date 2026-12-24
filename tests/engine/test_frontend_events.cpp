#include <array>
#include <cstdint>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/frontend_events.hpp"
#include "engine/station_core.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using Kind = StationEventKind;

StationEvent result(Kind kind, std::uint32_t end = 0) {
    StationEvent event{};
    event.kind = kind;
    event.at = 127;
    event.peer = wire::StationHash{17};
    event.seq = 12;
    event.item_end = end;
    if (kind == Kind::TransferFailed) event.transfer_end = TransferEnd::PeerClosed;
    if (kind == Kind::Connected) {
        event.data_rung = RungCode{5};
        event.short_code = wire::ControlCode::Bits224;
        event.short_call = true;
        event.dialled = true;
    }
    return event;
}

}  // namespace

ULTRA_TEST(aFullEventQueueRetainsEveryReceiptBeforeTheCallEnds) {
    FrontendEvents events(2);
    events.emit(result(Kind::Calling));
    events.emit(result(Kind::FrameSent));
    events.emit(result(Kind::Connected));
    events.emit(result(Kind::FileSent, 18));
    events.emit(result(Kind::DecodeWork));
    events.emit(result(Kind::FileSent, 29));
    events.flush();

    std::array<StationEvent, 2> got{};
    CHECK(events.poll(got) == 2);
    CHECK(got[0].kind == Kind::Calling && got[1].kind == Kind::FrameSent);
    // Polling freed both slots mid-step. New results still go behind the old ones.
    events.emit(result(Kind::FileSent, 40));
    events.emit(result(Kind::TransferFailed));
    events.emit(result(Kind::Disconnected));
    events.flush();
    CHECK(events.poll(got) == 2);
    CHECK(got[0].kind == Kind::Connected && got[0].short_call && got[0].dialled &&
          got[0].data_rung == RungCode{5});
    CHECK(got[0].short_code == wire::ControlCode::Bits224);
    CHECK(got[1].kind == Kind::FileSent && got[1].item_end == 18);
    events.flush();
    CHECK(events.poll(got) == 2);
    CHECK(got[0].kind == Kind::FileSent && got[0].item_end == 29);
    CHECK(got[1].kind == Kind::FileSent && got[1].item_end == 40);
    CHECK(got[1].peer == wire::StationHash{17} && got[1].seq == 12 && got[1].at == 127);
    events.flush();
    CHECK(events.poll(got) == 2);
    CHECK(got[0].kind == Kind::TransferFailed && got[0].transfer_end == TransferEnd::PeerClosed);
    CHECK(got[1].kind == Kind::Disconnected);
    events.flush();
    CHECK(events.poll(got) == 0);
}

ULTRA_TEST(aReceiveNotificationSurvivesMonitoringOverflow) {
    FrontendEvents events(1);
    events.emit(result(Kind::FrameHeard));
    events.emit(result(Kind::PeerIdentified));
    events.emit(result(Kind::FileReceived, 65'536));
    events.emit(result(Kind::FrameHeard));
    std::array<StationEvent, 1> got{};
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::FrameHeard);
    events.flush();
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::PeerIdentified);
    events.flush();
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::FileReceived);
    CHECK(got.front().item_end == 65'536 && got.front().at == 127);
    events.flush();
    CHECK(events.poll(got) == 0);
}

}  // namespace ultra::engine
