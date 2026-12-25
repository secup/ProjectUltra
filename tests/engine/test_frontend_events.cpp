#include <array>
#include <cstdint>
#include <utility>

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
    event.turn = 3;
    if (kind == Kind::TransferFailed) event.transfer_end = TransferEnd::PeerClosed;
    if (kind == Kind::Connected) {
        event.data_rung = RungCode{5};
        event.short_code = wire::ControlCode::Bits224;
        event.short_call = true;
        event.dial = 7;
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
    CHECK(got[0].kind == Kind::Connected && got[0].short_call && got[0].dial == 7 &&
          got[0].data_rung == RungCode{5});
    CHECK(got[0].short_code == wire::ControlCode::Bits224);
    CHECK(got[1].kind == Kind::FileSent && got[1].item_end == 18 && got[1].turn == 3);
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
    StationEvent identified = result(Kind::PeerIdentified);
    identified.callsign = wire::makeCallsign("VE2ABC");
    events.emit(std::move(identified));
    events.emit(result(Kind::FileReceived, 65'536));
    events.emit(result(Kind::FrameHeard));
    std::array<StationEvent, 1> got{};
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::FrameHeard);
    events.flush();
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::PeerIdentified);
    CHECK(got.front().callsign == wire::makeCallsign("VE2ABC"));
    events.flush();
    CHECK(events.poll(got) == 1 && got.front().kind == Kind::FileReceived);
    CHECK(got.front().item_end == 65'536 && got.front().at == 127);
    events.flush();
    CHECK(events.poll(got) == 0);
}

// However late the frontend polls, a call's number reaches it with every outcome and the one end.
ULTRA_TEST(aFullEventQueueKeepsTheCallsNumberToItsEnd) {
    const std::array kinds{Kind::Calling,   Kind::ItemsTaken, Kind::ItemsDropped,
                           Kind::Connected, Kind::FileSent,   Kind::TransferFailed,
                           Kind::Yielded,   Kind::CallFailed, Kind::Disconnected};
    FrontendEvents events(1);
    for (const Kind kind : kinds) {
        StationEvent event = result(kind);
        event.dial = 9;
        event.items = 3;
        event.turn = 5;
        event.call_failure = session::CallFailure::NoAudio;
        events.emit(result(Kind::FrameHeard));
        events.emit(std::move(event));
    }
    std::array<StationEvent, 1> got{};
    std::size_t next = 0;
    for (std::size_t i = 0; i < 2 * kinds.size() && next < kinds.size(); ++i) {
        events.flush();
        if (events.poll(got) != 1 || got[0].kind == Kind::FrameHeard) continue;
        CHECK(got[0].kind == kinds.at(next++) && got[0].dial == 9 && got[0].items == 3 &&
              got[0].turn == 5 && got[0].call_failure == session::CallFailure::NoAudio);
    }
    CHECK(next == kinds.size());
}

// Nor does a wait lose why a call was never placed, or that the callsign is still owed.
ULTRA_TEST(aFullEventQueueKeepsWhatAnEventSays) {
    using session::CallFailure;
    for (const CallFailure why : {CallFailure::NoAudio, CallFailure::FrequencyBusy}) {
        FrontendEvents events(1);
        events.emit(result(Kind::Calling));
        StationEvent failed = result(Kind::CallFailed);
        failed.call_failure = why;
        events.emit(std::move(failed));
        StationEvent settled = result(Kind::IdentSettled);
        settled.ident_owed = true;
        events.emit(std::move(settled));
        std::array<StationEvent, 1> got{};
        CHECK(events.poll(got) == 1 && got[0].kind == Kind::Calling);
        events.flush();
        CHECK(events.poll(got) == 1 && got[0].kind == Kind::CallFailed &&
              got[0].call_failure == why);
        events.flush();
        CHECK(events.poll(got) == 1 && got[0].kind == Kind::IdentSettled && got[0].ident_owed);
    }
}

}  // namespace ultra::engine
