// Rendering ahead (docs/design/engine.md, Turn timing): what DataSender::ahead names while a burst
// awaits its answer is what the next burst carries when that answer keeps the rung, and a cache
// that rendered it ahead leaves that burst only its joins.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/render_ahead.hpp"
#include "engine/station_core.hpp"
#include "link/arq.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "session/call_control.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/tx_job.hpp"
#include "wire/ack_word.hpp"

using namespace ultra;

namespace {

constexpr wire::StationHash kA{0x1234};
constexpr wire::StationHash kB{0x5678};
constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
constexpr RungCode kRung5{5};
constexpr RungCode kRung6{6};
constexpr double kPeak = 0.5;

session::DataSetup callerAt(RungCode rung) {
    return session::DataSetup{.role = session::DataRole::Sender,
                              .peer = kB,
                              .seq = kSeq,
                              .generation = 1,
                              .band = Band::Wide,
                              .first_rung = rung,
                              .deaf_after = 4800,
                              .peer_deaf_after = 9600,
                              .peer_free_at = 600000,
                              .peer_frame_start = 100000,
                              .keys = kKeys};
}

std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    for (std::size_t i = 0; i < bytes; ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

// B's ACK holding seqs [0, held), commanding `rung`, as rx reports it decoded.
rx::AckEvent ackHolding(std::uint16_t held, RungCode rung) {
    link::ArqReceiver receiver;
    for (std::uint16_t seq = 0; seq < held; ++seq)
        (void)receiver.receive(seq, {.offset = 0, .bytes = {}});
    const auto block = wire::sealAck(receiver.ack(rung, wire::DriveAdvice::Hold),
                                     wire::ackKey(wire::callPairKey(kB, kA, kKeys.callee), kSeq));
    rx::AckEvent event{};
    event.decoded = true;
    event.info.assign(block.begin(), block.end());
    event.start = 1210000;
    return event;
}

constexpr SampleTime kStart = 100;
constexpr SampleTime kFrame = 12000;

engine::AheadTime timeFor(SampleTime samples) {
    return {.from = kStart, .until = kStart + samples, .frame_bound = kFrame};
}

}  // namespace

// An answer that keeps the rung: the next burst's descriptor, order and new members are the ones
// named ahead, and with them rendered ahead the burst renders nothing new and is the same audio.
ULTRA_TEST(theNextBurstIsTheOneRenderedAhead) {
    engine::DataSender sender(callerAt(kRung5), kA, call_fixture::streamOf(60000));
    CHECK(!sender.ahead());  // nothing on the air yet
    const std::optional<tx::TxJob> first = sender.nextJob(0);
    CHECK(first.has_value());
    const std::optional<engine::DataSender::Ahead> ahead = sender.ahead();
    CHECK(ahead.has_value());
    if (!first || !ahead) return;
    const std::size_t window = engine::dataWindow(Band::Wide, kRung5);
    CHECK(ahead->rung == kRung5 && ahead->frames.size() == window);
    const auto time = timeFor(static_cast<SampleTime>(window + 1) * kFrame);
    auto plan = engine::RenderAhead::plan(sender, time);
    CHECK(plan.has_value());
    if (!plan) return;
    tx::OfdmRenderCache cache(kPeak);
    for (std::size_t i = 0; i <= window; ++i) {
        CHECK(plan->step(cache, kStart + static_cast<SampleTime>(i) * kFrame) == (i < window));
        CHECK(cache.renders() == i + 1);
    }
    CHECK(!plan->step(cache, time.until));
    const std::size_t rendered = cache.renders();
    CHECK(rendered == window + 1);
    (void)sender.sent(1200000, 0, 0.0);
    CHECK(!engine::RenderAhead::plan(sender, time));
    CHECK(sender.answered(ackHolding(static_cast<std::uint16_t>(window), kNoRung), 0));
    const std::optional<tx::TxJob> next = sender.nextJob(0);
    CHECK(next.has_value());
    if (!next) return;
    CHECK(next->rung == ahead->rung && next->order == ahead->order);
    CHECK(next->descriptor_air == ahead->descriptor_air);
    CHECK(next->frames.size() == ahead->frames.size());
    for (std::size_t i = 0; i < next->frames.size() && i < ahead->frames.size(); ++i)
        CHECK(next->frames[i].air == ahead->frames[i].air);

    CHECK(tx::renderJob(*next, 0, cache) == tx::renderJob(*next, kPeak, 0));
    CHECK(cache.renders() == rendered);
}

ULTRA_TEST(renderAheadTakesOnlyTheMembersThatFit) {
    engine::DataSender sender(callerAt(kRung5), kA, call_fixture::streamOf(60000));
    (void)sender.nextJob(0);
    const auto first = sender.ahead(1);
    const auto full = sender.ahead();
    CHECK(first && full && first->frames.size() == 1 && full->frames.size() > 1);
    if (!first || !full || first->frames.empty() || full->frames.empty()) return;
    CHECK(first->descriptor_air == full->descriptor_air);
    CHECK(first->frames.front().air == full->frames.front().air);

    CHECK(!engine::RenderAhead::plan(sender, timeFor(2 * kFrame - 1)));
    auto plan = engine::RenderAhead::plan(sender, timeFor(2 * kFrame));
    CHECK(plan.has_value());
    if (!plan) return;
    tx::OfdmRenderCache cache(kPeak);
    CHECK(plan->step(cache, kStart - 1));
    CHECK(cache.renders() == 0);
    CHECK(plan->step(cache, kStart));
    CHECK(cache.renders() == 1);
    CHECK(!plan->step(cache, kStart + kFrame));
    CHECK(cache.renders() == 2);
}

ULTRA_TEST(renderAheadChecksTheCardBeforeEachFrame) {
    engine::DataSender sender(callerAt(kRung5), kA, call_fixture::streamOf(60000));
    (void)sender.nextJob(0);
    auto late = engine::RenderAhead::plan(sender, timeFor(2 * kFrame));
    auto slow = engine::RenderAhead::plan(sender, timeFor(3 * kFrame));
    CHECK(late && slow);
    if (!late || !slow) return;
    tx::OfdmRenderCache cache(kPeak);
    CHECK(!late->step(cache, kStart + 1));  // no longer room for a member after the head
    CHECK(cache.renders() == 0);
    CHECK(slow->step(cache, kStart));
    CHECK(!slow->step(cache, kStart + 2 * kFrame + 1));  // slow head or a delayed control step
    CHECK(cache.renders() == 1);
}

// A command to another rung re-cuts the stream: nothing named ahead is the next burst's, and the
// cache renders that burst whole.
ULTRA_TEST(aRungCommandLeavesTheAheadUnused) {
    engine::DataSender sender(callerAt(kRung5), kA, call_fixture::streamOf(60000));
    (void)sender.nextJob(0);
    const std::optional<engine::DataSender::Ahead> ahead = sender.ahead();
    CHECK(ahead.has_value());
    if (!ahead) return;
    (void)sender.sent(1200000, 0, 0.0);
    CHECK(sender.answered(ackHolding(3, kRung6), 0));
    const std::optional<tx::TxJob> next = sender.nextJob(0);
    CHECK(next.has_value() && next->rung == kRung6);
    if (!next) return;
    CHECK(next->descriptor_air != ahead->descriptor_air);
    for (const tx::TxFrame& frame : next->frames)
        for (const tx::TxFrame& named : ahead->frames)
            CHECK(frame.air != named.air);
}

// A robust call renders nothing ahead: its bursts render in milliseconds.
ULTRA_TEST(aRobustCallRendersNothingAhead) {
    engine::DataSender sender(callerAt(session::kFirstDataRung), kA,
                              link_fixture::encodedFile(fileOf(500)));
    (void)sender.nextJob(0);
    CHECK(!sender.ahead());
}

// What rendering ahead may spend: the head and members at the station's frame render bound, all
// within the burst on the air. A burst too short for the head and one member renders nothing
// ahead; a full wideband burst covers every candidate even at the slowest station's bound.
ULTRA_TEST(renderingAheadFitsInTheBurstOnTheAir) {
    constexpr SampleTime kBound = engine::StationSettings{}.frame_render_bound;
    CHECK(engine::framesRenderedAhead(kBound, kBound, 13) == 0);
    CHECK(engine::framesRenderedAhead(2 * kBound - 1, kBound, 13) == 0);
    CHECK(engine::framesRenderedAhead(2 * kBound, kBound, 13) == 1);
    CHECK(engine::framesRenderedAhead(5 * kBound + kBound / 2, kBound, 13) == 4);
    CHECK(engine::framesRenderedAhead(100 * kBound, kBound, 13) == 13);
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        const std::size_t window = engine::dataWindow(Band::Wide, rung.code);
        CHECK(engine::framesRenderedAhead(engine::fullBurstSamples(Band::Wide, rung.code), kBound,
                                          window) == window);
    }
}
