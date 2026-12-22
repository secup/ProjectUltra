// How long a call its caller's first burst made expects that burst again (rx.md, A burst from a new
// caller): until a descriptor of the call shows the caller answered.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_receiver.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

using namespace ultra;
using namespace call_fixture;

namespace {

constexpr RungCode kFirst{4};

// A burst's header alone, decoded, its members never heard.
rx::RxEvent headOf(const wire::ControlFrame& frame, std::uint32_t key, SampleTime start) {
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(frame, content);
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::DescriptorDecoded;
    event.modulation = Modulation::Qpsk;
    event.code = tx::ofdmDescriptorShape(phy::kWideOfdm).code;
    event.info.resize(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, key, event.info);
    event.descriptor = wire::Descriptor{1, 8, kFirst, true, 0, 0};
    event.evidence.start = start;
    event.last = true;
    return event;
}

bool expectsRepeat(const engine::DataReceiver& receiver) {
    const rx::Expectation expected = receiver.expectation();
    return expected.ofdm_burst && expected.ofdm_burst->repeated.has_value();
}

}  // namespace

ULTRA_TEST(aFirstBurstIsExpectedAgainUntilTheCallsOwnDescriptor) {
    session::DataSetup setup = setupAt(session::CallRole::Answerer, kFirst);
    CHECK(!expectsRepeat(engine::DataReceiver(setup, kB)));
    setup.by_burst = true;
    engine::DataReceiver receiver(setup, kB);
    CHECK(expectsRepeat(receiver));
    const std::uint32_t call_key = wire::callPairKey(kA, kB, kKeys.callee);
    const auto again = receiver.event(
        headOf({kSeq, kA, kB, wire::CallBurst{1, kFirst, 100, 40}}, call_key, 100'000), 0);
    CHECK(!again.expectation_changed && expectsRepeat(receiver));
    const auto own = receiver.event(headOf({0, kA, kB, wire::Descriptor{1, 8, kFirst, true, 0, 0}},
                                           wire::pairKey(kA, kB), 1'000'000),
                                    0);
    CHECK(own.expectation_changed && !expectsRepeat(receiver));
}
