// Replay output must distinguish missing, failed and accepted reads from a commanded rung.
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>

#include "base/rung.hpp"
#include "burst_replay/slot.hpp"
#include "check.hpp"
#include "engine/data_reducers.hpp"
#include "phy/ofdm.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"

namespace ultra::replay {
namespace {

rx::RxEvent member(RungCode rung) {
    const auto shape = rx::ofdmDataShape(phy::kWideOfdm, rung);
    if (!shape) throw std::logic_error("missing test shape");
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameFailed;
    event.modulation = shape->shape.modulation;
    event.code = shape->code;
    return event;
}

std::string fields(const Slot& slot, bool descriptor) {
    const auto* reducer = dynamic_cast<const rate::OfdmReducer*>(
        engine::DataReducers::shared().reducerFor(phy::kWideOfdm));
    if (!reducer) throw std::logic_error("missing test reducer");
    std::ostringstream out;
    slot.write(out, descriptor, 0, *reducer, rate::kWideOfdmAnchors);
    return out.str();
}

bool rejected(const rx::RxEvent& event) {
    try {
        (void)observe(event, false);
    } catch (const std::logic_error&) {
        return true;
    }
    return false;
}

}  // namespace

ULTRA_TEST(replayReadRungFollowsTheEventEvenOnFailure) {
    // Same QPSK modulation, different code rates. No scheduled rung in the writer.
    for (const auto rung : {RungCode{4}, RungCode{6}}) {
        const auto slot = observe(member(rung), false);
        CHECK(slot.read_rung == rung);
        // A reported failed read without a usable estimate has no i, p or z fields.
        CHECK(fields(slot, true) == std::to_string(rung.value) + ",0,1,0,0,0,0,0,0" +
                                        std::string(3 * rate::kOfdmRungs, ','));
    }
    CHECK(fields({}, false) == ",0,0,0,0,0,0,0,0" + std::string(3 * rate::kOfdmRungs, ','));
}

ULTRA_TEST(replayAcceptedFallbackKeepsTheReadWithoutServiceOrPredictions) {
    auto event = member({6});
    event.kind = rx::RxEventKind::FrameDecoded;
    event.evidence.data_evidence.information.per_bit.fill(0.5);
    const auto slot = observe(event, true);
    const auto lost = fields(slot, false);
    CHECK(lost.starts_with("6,0,1,1,0,0,0,0,0,0.5"));
    CHECK(lost.ends_with(std::string(2 * rate::kOfdmRungs, ',')));
    CHECK(fields(slot, true).starts_with("6,0,1,1,1,0,0,1,0,0.5"));
}

ULTRA_TEST(replayRescueWithoutInformationGivesServiceButNoForecast) {
    auto event = member({6});
    event.kind = rx::RxEventKind::FrameDecoded;
    event.evidence.reread_attempted = true;
    event.evidence.reread_accepted = true;
    CHECK(fields(observe(event, true), true) ==
          "6,0,1,1,1,1,1,0,0" + std::string(3 * rate::kOfdmRungs, ','));
}

ULTRA_TEST(replayRejectsAnUnknownCodeAndARecognizedRobustShape) {
    auto event = member({6});
    event.code.info_bits -= 8;  // one byte short of the DATA code
    CHECK(rejected(event));
    const auto robust = rx::robustDataShape(kRungs.front());
    event.modulation = robust.modulation;
    event.code = robust.code;
    CHECK(rx::rungOfShape(event.modulation, event.code) == kRungs.front().code);
    CHECK(rejected(event));
}

}  // namespace ultra::replay
