#include "robust_fer/control.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/control_sweep.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/reception.hpp"
#include "rx/frame_span.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

namespace {

void require(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

void checkShapes() {
    const auto station = engine::stationShapes();
    const auto baseline = listeningShapes(Modulation::Fsk16);
    const auto candidate = listeningShapes(Modulation::Spread);
    require(std::ranges::equal(station, baseline, rx::sameShape), "control baseline");
    require(candidate.size() == station.size(), "shape count");
    std::size_t changes = 0;
    for (std::size_t i = 0; i < candidate.size(); ++i) {
        if (rx::sameShape(candidate[i], station[i])) continue;
        const auto bytes = wire::contentBytes(station[i].code.info_bits / 8);
        require(bytes == wire::kLongContentBytes || bytes == wire::kShortContentBytes,
                "DATA shape changed");
        const auto modem = Modulation::Spread;
        require(station[i].modulation == Modulation::Fsk16 &&
                    rx::sameShape(candidate[i], {modem, tx::controlCode(modem, bytes)}),
                "wrong control shape");
        ++changes;
    }
    require(changes == 2, "one short and one long shape");
}

rx::RxEvent decoded(const wire::ControlFrame& frame) {
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.info = controlBlock(frame);
    event.evidence.end = 1000;
    return event;
}

void checkPeer() {
    const auto me = wire::hashCallsign(stationCall(kReceiver));
    const auto peer = wire::hashCallsign(stationCall(kSender));
    const auto accepts = engine::acceptanceFor(session::Acceptance::FromPeer, me, peer);
    const auto sent = decoded({7, peer, me, wire::Disconnect{}});
    const auto stale = decoded({6, peer, me, wire::Disconnect{}});
    Reception heard;
    heard.events = {sent, sent, stale};
    heard.live = {{1050, 0.1, {1, 0}}};
    const auto good = judgeControl(heard, sent.info, accepts);
    require(good.decoded && !good.finish_only && good.accepted == 3 && good.wrong == 1 &&
                good.at_finish == 2 && good.latency_samples == 50 && good.decision.work.reads == 1,
            "a later wrong acceptance counts, a duplicate is harmless");
    heard.events = {stale, sent};
    require(!judgeControl(heard, sent.info, accepts).decoded, "wrong first acceptance");
    heard.live.clear();
    heard.events = {sent};
    const auto late = judgeControl(heard, sent.info, accepts);
    require(!late.decoded && late.finish_only && !late.latency_samples, "finish cannot rescue");
    const auto noise = judgeControl(heard, {}, accepts);
    require(!noise.decoded && !noise.found && noise.wrong == 1, "peer window at finish");

    // A short block with a long kind, sealed under the right key, passes only the first check.
    const std::vector<std::uint8_t> content(wire::kShortContentBytes, 0);
    wire::sealInfoBlock(content, wire::pairKey(peer, me), heard.events.front().info);
    const auto invalid = judgeControl(heard, sent.info, accepts);
    require(accepts(heard.events.front().info) && invalid.accepted == 0 && invalid.rejected == 1,
            "peer parse after key");
}

void checkContact() {
    const auto caller = stationCall(kSender);
    const auto from = wire::hashCallsign(caller);
    const auto me = wire::hashCallsign(stationCall(kReceiver));
    const auto accepts =
        engine::acceptanceFor(session::Acceptance::FirstContact, me, wire::kNoStation);
    wire::Connect call{};
    call.caller = caller;
    call.waveform_mask = robustWaveformMask();
    const auto sent = decoded({1, from, me, call});
    const auto other = decoded({1, from, wire::hashCallsign(stationCall("K1ABC")), call});
    rx::RxEvent failed{};
    failed.kind = rx::RxEventKind::FrameFailed;
    Reception heard;
    heard.events = {failed, other, sent};
    heard.live.resize(heard.events.size());
    const auto result = judgeControl(heard, {}, accepts);
    require(result.chirps == 3 && result.failures == 1 && result.rejected == 1 &&
                result.accepted == 1 && result.connects == 1 && result.wrong == 1,
            "first contact distinguishes a phantom call from a chirp or another station");
    require(judgeControl(heard, sent.info, accepts).decoded, "first actual wire acceptance");
}

}  // namespace

int controlSelfTest() {
    checkShapes();
    checkPeer();
    checkContact();
    std::puts("control self-test passed");
    return 0;
}

}  // namespace ultra::robustfer
