#include "robust_fer/control.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <variant>
#include <vector>

#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/frame_span.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

namespace {

// Both parties announce the same 100 ms turn-around in the paired call.
constexpr std::uint16_t kDeafAfterMs = 100;

wire::FrameBody bodyOf(CallCase kind, const wire::Callsign& sender) {
    if (kind == CallCase::Connect) {
        wire::Connect call{};
        call.caller = sender;
        call.waveform_mask = robustWaveformMask();
        call.forced_rung = kNoRung;
        call.deaf_after_ms = kDeafAfterMs;
        return call;
    }
    if (kind == CallCase::Answer) {
        wire::ConnectAck answer{};
        answer.answerer = sender;
        answer.rung = kNoRung;
        answer.deaf_after_ms = kDeafAfterMs;
        return answer;
    }
    return wire::Disconnect{};
}

std::vector<float> callAudio(const wire::ControlFrame& frame, Modulation modem) {
    tx::TxJob job;
    job.frames.push_back(tx::controlTxFrame(frame, modem));
    const SampleTime length = tx::robustFrameSamples(modem, job.frames.front().air_bits);
    auto audio = tx::renderJob(job, sweep::kPeak, 0);
    if (audio.empty() || static_cast<SampleTime>(audio.size()) != length)
        throw std::runtime_error("control audio length disagrees with the station");
    return audio;
}

// A peer's acceptance tests the pair key alone. Apply the station's wire parse as well.
std::optional<wire::ControlFrame> openControl(const rx::RxEvent& event,
                                              const rx::Acceptance& accepts) {
    if (!accepts(event.info)) return std::nullopt;
    std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
    wire::openInfoBlock(event.info, content);
    return wire::parseControl(content);
}

void countAcceptance(ControlResult& result, const Reception& heard, std::size_t index, bool exact) {
    const bool live = index < heard.live.size();
    if (result.accepted == 0) {
        result.decoded = live && exact;
        result.finish_only = !live && exact;
        if (live) {
            const auto& event = heard.events[index];
            const auto& push = heard.live[index];
            result.decision = ControlDecision{push.at - event.evidence.end, push, event.modulation};
        }
    }
    ++result.accepted;
    if (!live) ++result.at_finish;
    if (!exact) ++result.wrong;
}

}  // namespace

// Match the two control shapes by their whole code. A DATA rung can use either arm's modem.
std::vector<rx::RobustShape> listeningShapes(Modulation modem) {
    auto shapes = engine::stationShapes();
    for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes}) {
        const auto original = Modulation::Fsk16;
        const rx::RobustShape sent{original, tx::controlCode(original, bytes)};
        const auto match = [&sent](const rx::RobustShape& s) { return rx::sameShape(s, sent); };
        const auto shape = std::ranges::find_if(shapes, match);
        const auto code = tx::controlCode(modem, bytes);
        if (shape == shapes.end() || !fec::isValid(code) ||
            phy::robustAirBits(modem, code.air_bits) != code.air_bits)
            throw std::runtime_error("missing control shape or invalid code");
        *shape = {modem, code};
    }
    return shapes;
}

std::vector<std::uint8_t> controlBlock(const wire::ControlFrame& frame) {
    std::vector<std::uint8_t> content(wire::controlContentBytes(frame.body));
    wire::packControl(frame, content);
    std::vector<std::uint8_t> block(content.size() + wire::kCrcBytes);
    wire::sealInfoBlock(content, wire::pairKey(frame.from, frame.to), block);
    return block;
}

ControlResult judgeControl(const Reception& heard, std::span<const std::uint8_t> sent,
                           const rx::Acceptance& accepts) {
    ControlResult result;
    result.rx_s = heard.rx_s - heard.finish_s;
    result.longest_push_s = heard.longest_push_s;
    result.finish_s = heard.finish_s;
    result.live_work = heard.live_work;
    result.work_pushes = heard.work_pushes;
    result.finish_work = heard.finish_work;
    for (std::size_t i = 0; i < heard.events.size(); ++i) {
        const rx::RxEvent& event = heard.events[i];
        if (event.member == 0) {
            ++result.chirps;
            const double error = static_cast<double>(event.evidence.start) - heard.chirp_start;
            if (!sent.empty() && std::abs(error) <= kFoundToleranceSamples) result.found = true;
        }
        if (event.kind == rx::RxEventKind::FrameFailed) ++result.failures;
        if (event.kind != rx::RxEventKind::FrameDecoded) continue;
        const auto frame = openControl(event, accepts);
        if (!frame) {
            ++result.rejected;
            continue;
        }
        if (std::holds_alternative<wire::Connect>(frame->body)) ++result.connects;
        countAcceptance(result, heard, i, std::ranges::equal(sent, event.info));
    }
    return result;
}

ControlRunner::ControlRunner(const ControlSetup& setup)
    : setup_(setup), shapes_(listeningShapes(setup.modem)) {}

ControlResult ControlRunner::run(std::uint64_t seed) const {
    const CallCase kind = setup_.kind;
    const bool reply = kind == CallCase::Answer;
    const auto sender = stationCall(reply ? kReceiver : kSender);
    const auto peer = wire::hashCallsign(sender);
    const auto me = wire::hashCallsign(stationCall(reply ? kSender : kReceiver));
    const auto seq =
        static_cast<std::uint16_t>(sim::Random(seed).child("information").next() >> 48U);
    const bool first = kind == CallCase::Connect || kind == CallCase::Listen;
    const engine::AcceptanceRequest request{
        .kind = first ? session::Acceptance::FirstContact : session::Acceptance::FromPeer,
        .peer = first ? wire::kNoStation : peer,
        .call_seq = seq};
    engine::StationSettings settings{};
    settings.decode_costs = engine::kSlowestStationDecodeCosts;
    settings.decode_bound = settings.decode_costs.ofdm.read;
    const engine::ReadingStation station{me, engine::readBudget(settings)};
    const auto expected = engine::callExpectation(request, station);
    rx::RobustReceiver receiver(sync::kWideChirp, shapes_, expected.accepts);
    engine::applyAcceptance(receiver, request, station);
    std::vector<std::uint8_t> sent;
    std::vector<float> audio;
    if (!listening(kind)) {
        const wire::ControlFrame frame{seq, peer, me, bodyOf(kind, sender)};
        sent = controlBlock(frame);
        audio = callAudio(frame, setup_.modem);
    }
    const auto heard = throughAir(setup_.channel, seed, audio, receiver);
    return judgeControl(heard, sent, expected.accepts);
}

}  // namespace ultra::robustfer
