// A Connect that goes on with an interrupted stream, and the answer to it (docs/design/wire.md).
#include <cstdint>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "wire/continued_stream.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::wire {
namespace {

using Bytes = std::vector<std::uint8_t>;

Bytes packed(const ControlFrame& frame) {
    Bytes out(controlContentBytes(frame.body));
    packControl(frame, out);
    return out;
}

ControlFrame connectFrom(const char* caller, const char* answerer) {
    Connect connect{};
    connect.caller = makeCallsign(caller).value_or(Callsign{});
    connect.waveform_mask = 0x0A;
    return {.seq = 1,
            .from = hashCallsign(connect.caller),
            .to = hashCallsign(makeCallsign(answerer).value_or(Callsign{})),
            .body = connect};
}

}  // namespace

ULTRA_TEST(aCallSaysWhatItGoesOnWithAndItsAnswerWhere) {
    ControlFrame call = connectFrom("VE2ABC", "W1AW");
    CHECK(!std::get<Connect>(call.body).continued);
    const ContinuedStream stream{.start = 0x010203, .held = kMaxContinuedOffset, .crc = 0x89ABCDEF};
    std::get<Connect>(call.body).continued = stream;
    const auto heard = parseControl(packed(call));
    CHECK(heard && std::get<Connect>(heard->body).continued == stream);
    CHECK(heard && !std::get<Connect>(heard->body).callsign_item);
    // Nothing acknowledged past its start: no such call.
    std::get<Connect>(call.body).continued = ContinuedStream{.start = 7, .held = 7, .crc = 1};
    CHECK(!parseControl(packed(call)));
    std::get<Connect>(call.body).continued.reset();
    Bytes bytes = packed(call);
    bytes[25] = 3;  // begins with neither
    CHECK(!parseControl(bytes));
    ControlFrame answer = connectFrom("W1AW", "VE2ABC");
    ConnectAck ack{};
    ack.answerer = std::get<Connect>(answer.body).caller;
    ack.rung = RungCode{5};
    ack.continue_at = 0xFEDCBA;
    answer.body = ack;
    const auto back = parseControl(packed(answer));
    CHECK(back && std::get<ConnectAck>(back->body).continue_at == 0xFEDCBA);
}

}  // namespace ultra::wire
