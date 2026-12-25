#include "monitor/ear.hpp"

#include <algorithm>
#include <span>
#include <utility>

#include "engine/data_geometry.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"

namespace ultra::monitor {

namespace {

// Every robust burst and every OFDM one, behind a chirp of either order and either length: a short
// one is read at its own CFO, since no call names a prior to a listener.
rx::Expectation anyone(Band band, BlockJudge& judge) {
    const rx::Acceptance accepts = [&judge](std::span<const std::uint8_t> info,
                                            const fec::CodeSpec& code) {
        return judge.accepts(info, code);
    };
    rx::Expectation expected{.accepts = accepts, .known = {}};
    for (const RungCode rung : robustRungsOf(band))
        expected.other_bursts.push_back(engine::burstExpectation(band, rung));
    expected.burst = expected.down_up_burst = expected.other_bursts.front();
    // The members' places are every OFDM rung's alike; the settled rung only sizes the reader.
    const std::span rungs(kOfdmRungCodes);
    const auto rung = std::ranges::find_if(rungs, [band](RungCode r) { return carries(band, r); });
    expected.ofdm_burst = engine::ofdmBurstExpectation(band, *rung, sync::ChirpOrder::UpDown,
                                                       wire::kEveryStation, nullptr);
    expected.ofdm_burst->order.reset();
    expected.ofdm_burst->first_contact = [&judge](std::span<const std::uint8_t> info) {
        return judge.openHead(info);
    };
    expected.short_chirp =
        sync::CfoPrior{.hz = 0.0, .bound_hz = sync::kMaxChirpCfoHz, .certified = false};
    return expected;
}

rx::AckStarts syncStarts(const link::ReplyWindow& window) {
    return {.from = tx::ackSyncOfAudioStart(window.earliest),
            .to = tx::ackSyncOfAudioStart(window.latest)};
}

}  // namespace

Ear::Ear(Band band, const KeyRing& keys)
    : band_(band),
      judge_(band, keys),
      receiver_(
          band, engine::stationShapes(band),
          [this](std::span<const std::uint8_t> info, const fec::CodeSpec& code) {
              return judge_.accepts(info, code);
          },
          std::nullopt, sync::chirpOf(band, sync::ChirpLength::Short)),
      acks_(band) {
    receiver_.setExpectation(anyone(band, judge_), 0);
}

void Ear::push(std::span<const float> audio, std::vector<rx::RxEvent>& frames,
               std::vector<rx::AckEvent>& acks) {
    const std::size_t before = acks.size();
    acks_.push(audio, acks);
    for (const rx::AckEvent& ack : std::span(acks).subspan(before))
        receiver_.noteAck(ack);
    receiver_.push(audio, frames);
}

void Ear::noteSender(wire::StationHash sender, SampleTime start) {
    if (sender == sender_) return;
    if (sender_ != wire::kNoStation) receiver_.restartClock(start);
    sender_ = sender;
}

Ear::AnswerWindows Ear::answerWindows(const HeardBurst& burst) const {
    link::ReplyWindow window = link::replyWindow(burst.end, burst.deaf_after.value_or(0));
    if (!burst.deaf_after)
        window.latest = link::replyWindow(burst.end, session::kMaxDeafAfter).latest;
    AnswerWindows windows{.first = window, .late = std::nullopt};
    const std::size_t full = engine::streamWindow(band_, burst.rung, burst.payload.value_or(0));
    if (isOfdm(*rungOfCode(burst.rung)) && !burst.opens_call && burst.members < full) {
        const SampleTime by = engine::dataBurstSamples(band_, burst.rung, full) -
                              engine::dataBurstSamples(band_, burst.rung, burst.members);
        windows.late = {.earliest = window.earliest + by, .latest = window.latest + by};
    }
    return windows;
}

AirSpan Ear::answerSlot(const HeardBurst& burst) const {
    const link::ReplyWindow window = answerWindows(burst).first;
    return {.start = window.earliest,
            .end = window.latest + tx::ackShapeFor(band_, burst.rung).rendered_samples};
}

void Ear::expectAck(const HeardBurst& burst, std::vector<std::uint32_t> keys, double cfo_hz) {
    const AnswerWindows windows = answerWindows(burst);
    std::optional<rx::AckStarts> late;
    if (windows.late) late = syncStarts(*windows.late);
    const rx::AckStarts first = syncStarts(windows.first);
    acks_.expect(
        {.from = first.from,
         .to = first.to,
         .cfo_hz = cfo_hz,
         .accepts =
             [held = std::move(keys)](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
                 return std::ranges::any_of(
                     held, [info](std::uint32_t key) { return wire::ackAccepts(info, &key); });
             },
         .code = tx::ackShapeFor(band_, burst.rung).code,
         .late = late});
}

}  // namespace ultra::monitor
