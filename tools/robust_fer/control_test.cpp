#include "robust_fer/control.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/chirp_row.hpp"
#include "robust_fer/control_sweep.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/reception.hpp"
#include "robust_fer/short_pair.hpp"
#include "rx/frame_span.hpp"
#include "rx/rx_event.hpp"
#include "session/control_check.hpp"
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
    constexpr auto kModem = Modulation::Spread;
    require(tx::kControlModulation == kModem, "station control modulation");
    for (const auto bytes : {wire::kShortContentBytes, wire::kLongContentBytes}) {
        const rx::RobustShape control{kModem, tx::controlCode(kModem, bytes)};
        const auto matches = [&control](const rx::RobustShape& shape) {
            return rx::sameShape(shape, control);
        };
        require(std::ranges::count_if(station, matches) == 1, "one shape per control length");
    }
}

rx::RxEvent decoded(const wire::ControlFrame& frame) {
    rx::RxEvent event{};
    event.kind = rx::RxEventKind::FrameDecoded;
    event.modulation = tx::kControlModulation;
    event.code = tx::controlCode(event.modulation, wire::controlContentBytes(frame.body));
    event.info = controlBlock(frame);
    event.evidence.end = 1000;
    return event;
}

void checkPeer() {
    const auto me = wire::hashCallsign(stationCall(kReceiver));
    const auto peer = wire::hashCallsign(stationCall(kSender));
    const auto accepts = session::ControlCheck(session::Acceptance::FromPeer, me, peer,
                                               std::nullopt, {calleeKey(), calleeKey()});
    const auto sent = decoded({7, peer, me, wire::Disconnect{}});
    const auto stale = decoded({6, peer, me, wire::Disconnect{}});
    Reception heard;
    heard.events = {sent, sent, stale};
    heard.live = {{1050, 0.1, {1, 0}}};
    const auto good = judgeControl(heard, sent.info, accepts);
    require(good.decoded && !good.finish_only && good.accepted == 3 && good.wrong == 1 &&
                good.at_finish == 2 && good.decision && good.decision->latency_samples == 50 &&
                good.decision->push.work.reads == 1,
            "a later wrong acceptance counts, a duplicate is harmless");
    heard.events = {stale, sent};
    require(!judgeControl(heard, sent.info, accepts).decoded, "wrong first acceptance");
    heard.live.clear();
    heard.events = {sent};
    const auto late = judgeControl(heard, sent.info, accepts);
    require(!late.decoded && late.finish_only && !late.decision, "finish cannot rescue");
    const auto noise = judgeControl(heard, {}, accepts);
    require(!noise.decoded && !noise.found && noise.wrong == 1, "peer window at finish");

    // A short block with a long kind, sealed under the right key, passes only the first check.
    const std::vector<std::uint8_t> content(wire::kShortContentBytes, 0);
    const auto key = wire::callPairKey(peer, me, calleeKey());
    auto& malformed = heard.events.front();
    wire::sealInfoBlock(content, key, malformed.info);
    const auto invalid = judgeControl(heard, sent.info, accepts);
    require(wire::infoBlockAccepts(malformed.info, &key) &&
                !accepts(malformed.info, malformed.code) && invalid.accepted == 0 &&
                invalid.rejected == 1,
            "peer parse after key");
}

void checkAnswer() {
    const auto caller = wire::hashCallsign(stationCall(kSender));
    const auto answerer = stationCall(kReceiver);
    const auto peer = wire::hashCallsign(answerer);
    const auto accepts =
        session::ControlCheck(session::Acceptance::FromPeer, caller, peer, std::nullopt,
                              {wire::callsignKey(stationCall(kSender)), calleeKey()});
    wire::ConnectAck answer{};
    answer.answerer = answerer;
    answer.rung = kNoRung;
    answer.deaf_after_ms = 100;
    auto sent = decoded({7, peer, caller, answer});
    // A valid answer in the other direction cannot be our peer's answer.
    auto reverse = answer;
    reverse.answerer = stationCall(kSender);
    auto echo = decoded({7, caller, peer, reverse});
    echo.modulation = Modulation::Dqpsk;
    Reception heard;
    heard.events = {echo, sent};
    heard.notePush({sent.evidence.end, 0.1, {2, 0}});
    const auto good = judgeControl(heard, sent.info, accepts);
    require(!accepts(echo.info, echo.code) && good.decoded && good.accepted == 1 &&
                good.rejected == 1 && good.wrong == 0 && good.connects == 0,
            "only the answer addressed back to the caller is accepted");
    require(good.decision && good.decision->modem == Modulation::Spread &&
                good.decision->latency_samples == 0 && good.decision->push.work.reads == 2,
            "the accepted event names the modem, even on a shared push with zero latency");

    heard.events = {sent, sent};
    heard.events.front().modulation = Modulation::Dqpsk;
    const auto wrong_modem = judgeControl(heard, sent.info, accepts);
    require(!wrong_modem.decoded && wrong_modem.wrong == 1 && wrong_modem.decision &&
                wrong_modem.decision->modem == Modulation::Dqpsk,
            "a later exact answer cannot replace the first acceptance's modem");

    // The sequence, addresses and kind are identical, but the peer announces a different turn.
    answer.deaf_after_ms += 10;
    heard.events = {decoded({7, peer, caller, answer}), sent};
    const auto wrong = judgeControl(heard, sent.info, accepts);
    require(!wrong.decoded && wrong.accepted == 2 && wrong.wrong == 1 && !wrong.finish_only,
            "a second answer cannot repair the first answer's wrong contents");
}

void checkPushes() {
    Reception heard;
    heard.notePush({480, 0.01, {}});
    heard.notePush({960, 0.15, {1, 0}});
    require(heard.live.empty(), "refused shape produces no early verdict");
    heard.events.resize(2);
    heard.notePush({1440, 0.10, {2, 1}});
    heard.events.emplace_back();
    heard.finish_work = {3, 0};
    const auto result = judgeControl(heard, {}, [](auto, const auto&) { return false; });
    require(!result.decision, "work without acceptance has no decision");
    require(heard.live.size() == 2 && heard.live[0].at == 1440 && heard.live[1].at == 1440,
            "two events share a push, finish stays separate");
    require(result.work_pushes.size() == 2 && result.work_pushes[0].at == 960 &&
                result.work_pushes[1].at == 1440 && result.longest_push_s == 0.15,
            "record work without events and omit idle pushes");
    require(result.live_work == rx::DecodeWork{3, 1} && result.finish_work == rx::DecodeWork{3, 0},
            "count work once per push");
}

void checkContact() {
    const auto caller = stationCall(kSender);
    const auto from = wire::hashCallsign(caller);
    const auto me = wire::hashCallsign(stationCall(kReceiver));
    const auto accepts =
        session::ControlCheck(session::Acceptance::FirstContact, me, wire::kNoStation, std::nullopt,
                              {calleeKey(), calleeKey()});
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
    checkAnswer();
    checkPushes();
    checkContact();
    checkShortSweep();
    checkShortPair();
    checkChirpRow();
    std::puts("control self-test passed");
    return 0;
}

}  // namespace ultra::robustfer
