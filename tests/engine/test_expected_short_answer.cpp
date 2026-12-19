// A caller waiting for frame 4 must distinguish the actual answer from a
// different station's reply at the very code the caller expects.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <variant>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_settings.hpp"
#include "rx/air.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr wire::Callsign kCaller{{'V', 'E', '2', 'A', 'B', 'C'}, 0};
constexpr wire::Callsign kPeer{{'W', '1', 'A', 'W'}, 0};
constexpr wire::Callsign kTwin{{'N', '1', '5', 'T', 'J', 'Z', 'U'}, 0};
constexpr wire::Callsign kOther{{'V', 'E', '2', 'D', 'E', 'F'}, 0};
constexpr std::uint16_t kSeq = 7;
constexpr wire::ShortConnectAck kReply{RungCode{4}, 1, 3.25F, wire::ChannelVerdict::Flat, 170};

// Render the control through tx. Keep its sealed information separately for
// scoring: the receiver gets only the samples and the caller's expectation.
rx::test::Transmission answer(const tx::ShortCallCode& code, const wire::Callsign& from,
                              const wire::Callsign& to, std::uint16_t seq) {
    const wire::ControlFrame frame{seq, wire::hashCallsign(from), wire::hashCallsign(to), kReply};
    const auto key = wire::callsignKey(from);
    const auto encoded = tx::controlTxFrame(frame, tx::kControlModulation, code.choice, key);
    CHECK(encoded.has_value());
    if (!encoded) return {};
    const auto signal = tx::robustFrame(Band::Wide, encoded->modulation, encoded->air,
                                        encoded->air_bits, rx::test::kPeak);
    rx::test::Transmission sent;
    sent.audio.resize(static_cast<std::size_t>(kSampleRateHz));
    sent.frame_starts.push_back(sent.audio.size());
    sent.audio.insert(sent.audio.end(), signal.begin(), signal.end());
    sent.shapes.push_back({tx::kControlModulation, code.spec});
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(frame, content);
    sent.infos.emplace_back(wire::kShortBlockBytes);
    wire::sealInfoBlock(content, wire::controlKey(frame, key), sent.infos.back());
    return sent;
}

// Isolate the short exchange. Both short codes are in the search and the
// recording includes enough trailing noise to try the longer one on a miss.
std::vector<rx::RxEvent> listen(const tx::ShortCallCode& code, const rx::test::Heard& heard) {
    StationSettings settings{};
    settings.decode_costs = kSlowestStationDecodeCosts;
    settings.decode_bound = settings.decode_costs.ofdm.read;
    const AcceptanceRequest request{.kind = session::Acceptance::FromPeer,
                                    .peer = wire::hashCallsign(kPeer),
                                    .call_seq = kSeq,
                                    .short_code = code.choice,
                                    .keys = {wire::callsignKey(kCaller), wire::callsignKey(kPeer)}};
    auto expected = callExpectation(request, {wire::hashCallsign(kCaller), readBudget(settings)});
    const auto shapes = shortCallShapes();
    rx::RobustReceiver receiver(sync::kWideChirp, shapes, expected.accepts,
                                shortCallReportLag(settings));
    receiver.setExpectation(std::move(expected), request.from);
    std::vector<rx::RxEvent> events;
    receiver.push(heard.audio, events);
    // A lone spread control has no earlier copy, alternate CFO read or demapping passes.
    // Trying another shape costs a read. Knowing the answer's head costs no extra decode.
    CHECK(receiver.work().reads == receiver.work().candidates && receiver.work().rereads == 0);
    return events;
}

enum class Verdict : std::uint8_t { Current, Stale, Reject };

void checkAnswer(const tx::ShortCallCode& code, const rx::test::Transmission& sent, Verdict verdict,
                 double gain_db = 0.0) {
    const auto heard = rx::test::overTheAir(
        sent.audio, {.snr_db = 30.0, .dial_offset_hz = 37.0, .rx_gain_db = gain_db, .seed = 1});
    const auto events = listen(code, heard);
    const auto score = rx::test::score(sent, heard.delay, events);
    CHECK(score.unmatched == 0 && score.joined == 0);
    if (verdict == Verdict::Current) CHECK(score.decoded == 1);
    if (verdict == Verdict::Reject) CHECK(score.decoded == 0);
    // A negative control counts only if the receiver tried the named code.
    bool tried = false;
    for (const auto& event : events) {
        if (event.kind == rx::RxEventKind::FrameFailed) {
            tried |= std::ranges::any_of(event.tried,
                                         [&](const auto& s) { return s.code == code.spec; });
            continue;
        }
        tried |= event.code == code.spec;
        const auto frame = decodedControl(event);
        CHECK(frame.has_value());
        if (!frame) continue;
        CHECK(frame->from == wire::hashCallsign(kPeer) && frame->to == wire::hashCallsign(kCaller));
        // A real stale answer may decode, but only with its own sequence.
        CHECK(frame->seq == (verdict == Verdict::Stale ? kSeq - 1 : kSeq));
        const auto* ack = std::get_if<wire::ShortConnectAck>(&frame->body);
        CHECK(ack && ack->rung == kReply.rung && ack->codewords == kReply.codewords &&
              ack->selection_snr_db == kReply.selection_snr_db && ack->channel == kReply.channel &&
              ack->deaf_after_ms == kReply.deaf_after_ms);
    }
    CHECK(tried);
}

}  // namespace

ULTRA_TEST(aShortAnswerDecodesExactlyAtTheCodeTheCallerNamed) {
    for (const auto& code : tx::kShortCallCodes) {
        const auto sent = answer(code, kPeer, kCaller, kSeq);
        for (const double gain_db : {-40.0, 0.0, 10.0})
            checkAnswer(code, sent, Verdict::Current, gain_db);
    }
}

ULTRA_TEST(anExpectedShortAnswerCannotReplaceAnotherStationsReply) {
    CHECK(wire::hashCallsign(kTwin) == wire::hashCallsign(kPeer));
    CHECK(wire::callsignKey(kTwin) != wire::callsignKey(kPeer));
    for (const auto& code : tx::kShortCallCodes) {
        checkAnswer(code, answer(code, kPeer, kCaller, kSeq - 1), Verdict::Stale);
        checkAnswer(code, answer(code, kTwin, kCaller, kSeq), Verdict::Reject);
        checkAnswer(code, answer(code, kOther, kCaller, kSeq), Verdict::Reject);
        checkAnswer(code, answer(code, kPeer, kOther, kSeq), Verdict::Reject);
        checkAnswer(code, answer(code, kCaller, kPeer, kSeq), Verdict::Reject);
    }
}

ULTRA_TEST(aChirpAloneCannotSupplyTheExpectedShortAnswer) {
    rx::test::Transmission sent;
    const auto start = static_cast<std::size_t>(kSampleRateHz);
    sent.audio.resize(start);
    const auto chirp = sync::dualChirp(sync::kWideChirp, rx::test::kPeak);
    sent.audio.insert(sent.audio.end(), chirp.begin(), chirp.end());
    for (const auto& code : tx::kShortCallCodes) {
        const auto samples =
            tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.spec.air_bits);
        sent.audio.resize(start + static_cast<std::size_t>(samples));
        checkAnswer(code, sent, Verdict::Reject);
    }
}

}  // namespace ultra::engine
