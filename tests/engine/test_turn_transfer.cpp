// A turn's transfer (docs/design/link.md, Turn hand-over): the callee sends to its caller under
// that turn's keys, and nothing of another turn passes for it.

#include <array>
#include <cstdint>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_types.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"

using namespace ultra;
using call_fixture::kA;
using call_fixture::kB;

namespace {

constexpr RungCode kRobust{1};
constexpr std::uint16_t kTurn = 256;
constexpr std::array<std::uint16_t, 3> kOthers{0, 255, 257};

// The setup of a turn the callee, B, sends in.
session::DataSetup turnSetup(session::DataRole role, std::uint16_t turn) {
    session::DataSetup setup = call_fixture::setupAt(role, kRobust);
    setup.peer = role == session::DataRole::Sender ? kA : kB;
    setup.turn = turn;
    return setup;
}

}  // namespace

ULTRA_TEST(aTurnsDataAndAckPassOnlyInThatTurn) {
    const auto sending = turnSetup(session::DataRole::Sender, kTurn);
    const auto receiving = turnSetup(session::DataRole::Receiver, kTurn);
    engine::DataSender sender(sending, kB, call_fixture::streamOf(120));
    const auto job = sender.nextJob(0);
    CHECK(job && !job->frames.empty());
    if (!job || job->frames.empty()) return;

    const auto code = rx::robustDataShape(*rungOfCode(kRobust)).code;
    const auto block_in = [&](std::uint16_t turn) {
        const auto setup = turnSetup(session::DataRole::Receiver, turn);
        return call_fixture::decodeBlock(job->frames.front(), code, setup.dataKey(kB, kA));
    };
    for (const std::uint16_t other : kOthers)
        CHECK(!block_in(other));
    const auto block = block_in(kTurn);
    CHECK(block.has_value());
    if (!block) return;

    constexpr SampleTime kStart = 1'000'000;
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.modulation = rungOfCode(kRobust)->modulation;
    event.code = code;
    event.info = *block;
    event.evidence.start = kStart;
    event.evidence.clock_ratio = 1.0;
    event.last = true;
    engine::DataReceiver receiver(receiving, kA);
    const auto answer = receiver.event(event, 0).ack;
    CHECK(answer.has_value());
    if (!answer) return;

    const rx::AckWindow window = sender.sent(kStart, 0, 0.0);
    const auto ack_code = tx::ackShapeFor(Band::Wide, kNoRung).code;
    CHECK(window.accepts(wire::sealAck(answer->word, answer->key), ack_code));
    for (const std::uint16_t other : kOthers) {
        const auto setup = turnSetup(session::DataRole::Receiver, other);
        CHECK(!window.accepts(wire::sealAck(answer->word, setup.ackKey(kA, kB)), ack_code));
    }
}
