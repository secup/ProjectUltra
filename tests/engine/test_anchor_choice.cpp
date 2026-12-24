// The sender's anchor decision (link.md, The anchor): an OFDM burst goes without its anchor only
// when the answer to the burst before it was applied and said so, and its rung's operating SNR
// clears the station's floor. Every other burst keeps it, and its descriptor says which.

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "link/turn_timing.hpp"
#include "rate/decode_odds.hpp"
#include "sync/burst_places.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/reply_timing.hpp"

using namespace ultra;
using namespace call_fixture;

namespace {

constexpr double kEveryRung = -std::numeric_limits<double>::infinity();

rx::AckEvent ackEventOf(const wire::AckWord& word, SampleTime sync_start) {
    const auto block =
        wire::sealAck(word, wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = sync_start;
    return event;
}

// The next burst's job, planned with `lateness` (DataSender::nextJob), sent; answered with `reply`
// (none: the window passes empty), its ACK ending at `ack_end` as the sender measures it.
tx::TxJob sendBurst(engine::DataSender& sender, const std::optional<wire::AckWord>& reply,
                    SampleTime lateness = 0, SampleTime* ack_end = nullptr) {
    const std::optional<tx::TxJob> job = sender.nextJob(0, lateness);
    CHECK(job.has_value());
    if (!job) return {};
    const SampleTime end = job->not_before + engine::fullBurstSamples(Band::Wide, job->rung);
    const rx::AckWindow window = sender.sent(end, 0, 0.0);
    if (ack_end != nullptr) *ack_end = window.from + sender.ackShape().sync_to_end;
    if (reply)
        CHECK(sender.answered(ackEventOf(*reply, window.from), 0));
    else
        CHECK(!sender.answered(rx::AckEvent{}, 0));
    return *job;
}

wire::AckWord ackOf(std::uint8_t next, bool anchor_optional) {
    wire::AckWord word{wire::AckType::Ack, next, 0, kNoRung, wire::DriveAdvice::Hold, 0};
    word.anchor_optional = anchor_optional;
    return word;
}

// The descriptor's full_anchor, as the receiver reads it.
std::optional<bool> fullAnchorOf(const tx::TxJob& job) {
    const tx::TxFrame head{.modulation = Modulation::Qpsk,
                           .air = job.descriptor_air,
                           .air_bits = tx::kDescriptorAirBits};
    const std::optional<std::vector<std::uint8_t>> content =
        decodeFrame(head, tx::ofdmDescriptorShape(phy::kWideOfdm).code, wire::pairKey(kA, kB));
    if (!content) return std::nullopt;
    const std::optional<wire::ControlFrame> parsed = wire::parseControl(*content);
    if (!parsed || !std::holds_alternative<wire::Descriptor>(parsed->body)) return std::nullopt;
    return std::get<wire::Descriptor>(parsed->body).full_anchor;
}

double operatingSnrDb(RungCode rung) {
    const std::optional<rate::DecodeCurve> curve = rate::carrierCurve(Band::Wide, rung);
    return curve ? curve->x50 + curve->width * std::log(9.0) : std::nan("");
}

}  // namespace

ULTRA_TEST(allThreeMetTheBurstGoesWithoutItsAnchor) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                              kEveryRung);
    const tx::TxJob first = sendBurst(sender, ackOf(13, true));
    CHECK(first.anchored && fullAnchorOf(first) == true);  // a call's first: no answer before it
    const tx::TxJob second = sendBurst(sender, ackOf(26, false));
    CHECK(!second.anchored && fullAnchorOf(second) == false);
    CHECK(sender.lastBurst().anchor == engine::TraceAnchor::Omitted);
}

ULTRA_TEST(theFlagClearTheAnchorGoes) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                              kEveryRung);
    (void)sendBurst(sender, ackOf(13, false));
    const tx::TxJob second = sendBurst(sender, ackOf(26, false));
    CHECK(second.anchored && fullAnchorOf(second) == true);
    CHECK(sender.lastBurst().anchor == engine::TraceAnchor::Kept);
}

ULTRA_TEST(aMissingAckAnchorsTheResend) {
    engine::DataSender sender(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                              kEveryRung);
    (void)sendBurst(sender, ackOf(13, true));
    (void)sendBurst(sender, std::nullopt);  // its answer lost
    const tx::TxJob resend = sendBurst(sender, ackOf(26, false));
    CHECK(resend.anchored && fullAnchorOf(resend) == true);
    CHECK(sender.lastBurst().anchor == engine::TraceAnchor::Kept);
}

ULTRA_TEST(aFloorAboveTheRungKeepsTheAnchor) {
    const double rung = operatingSnrDb(kRung5);
    CHECK(std::isfinite(rung));
    for (const double floor :
         {std::nextafter(rung, 1e9), engine::StationSettings{}.chirpless_floor_db}) {
        engine::DataSender sender(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                                  floor);
        (void)sendBurst(sender, ackOf(13, true));
        const tx::TxJob second = sendBurst(sender, ackOf(26, false));
        CHECK(second.anchored && fullAnchorOf(second) == true);
        CHECK(sender.lastBurst().anchor == engine::TraceAnchor::BelowFloor);
    }
    // At the floor exactly, the rung clears it.
    engine::DataSender at(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000), rung);
    (void)sendBurst(at, ackOf(13, true));
    CHECK(!sendBurst(at, ackOf(26, false)).anchored);
}

// A burst whose frames could reach the air after the receiver stops searching its ACK's reply
// window keeps its anchor (an ACK decided late, at the end of its search): the deadline is the
// reply's not_before from the ACK's end as read here, plus the answer envelope. Both sides of it.
ULTRA_TEST(aBurstThatCouldStartPastTheSearchKeepsItsAnchor) {
    SampleTime ack_end = 0;
    SampleTime deadline = 0;
    {
        engine::DataSender probe(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                                 kEveryRung);
        (void)sendBurst(probe, ackOf(13, true), 0, &ack_end);
        deadline = link::replyNotBefore(ack_end, probe.timing().peer_deaf_after) +
                   wire::kMaxAnswerLateness;
        CHECK(!sendBurst(probe, ackOf(26, false)).anchored);  // planned at once: in time
    }
    for (const SampleTime late : {deadline, deadline + 1}) {
        engine::DataSender sender(setupAt(session::DataRole::Sender, kRung5), kA, streamOf(100000),
                                  kEveryRung);
        (void)sendBurst(sender, ackOf(13, true));
        const tx::TxJob second = sendBurst(sender, ackOf(26, false), late);
        const bool in_time = late == deadline;
        CHECK(second.anchored != in_time && fullAnchorOf(second) == !in_time);
        CHECK(sender.lastBurst().anchor ==
              (in_time ? engine::TraceAnchor::Omitted : engine::TraceAnchor::Late));
    }
}

// A burst without its anchor is that much shorter, and the stream's length check follows the
// job's choice (station_stream.cpp, dataKeyDown).
ULTRA_TEST(aBurstWithoutItsAnchorIsTheAnchorShorter) {
    const std::size_t window = engine::dataWindow(Band::Wide, kRung5);
    CHECK(engine::dataBurstSamples(Band::Wide, kRung5, window, true) -
              engine::dataBurstSamples(Band::Wide, kRung5, window, false) ==
          static_cast<SampleTime>(sync::anchorSamples(sync::ofdmChirp(phy::kWideOfdm))));
    CHECK(sync::anchorSamples(sync::ofdmChirp(phy::kWideOfdm)) == 57'600);
}
