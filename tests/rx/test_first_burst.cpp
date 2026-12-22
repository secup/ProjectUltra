// A burst from a caller the station does not know yet (rx.md, A burst from a new caller).
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/ofdm_burst_decoder.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "wire/known_block.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr float kWeak = 0.1F;  // one send fails, two joined decode

// Opens a descriptor to station 2 by its own claimed sender, sealed under their pair key and
// `twist` (0: the key the fixture's sender used).
FirstContact contact(std::uint32_t twist, int* opened) {
    return [twist, opened](std::span<const std::uint8_t> info) -> std::optional<FirstBurst> {
        std::vector<std::uint8_t> content(wire::kShortContentBytes);
        wire::openInfoBlock(info, content);
        const auto frame = wire::parseControl(content);
        if (!frame || frame->to != wire::StationHash{2}) return std::nullopt;
        const std::uint32_t key = wire::pairKey(frame->from, frame->to) ^ twist;
        const auto* body = std::get_if<wire::Descriptor>(&frame->body);
        if (!body || !wire::infoBlockAccepts(info, &key)) return std::nullopt;
        ++*opened;
        return FirstBurst{.from = frame->from,
                          .descriptor = *body,
                          .accepts = [data = keyFor(kCall)](std::span<const std::uint8_t> block,
                                                            const fec::CodeSpec&) {
                              return wire::infoBlockAccepts(block, &data);
                          }};
    };
}

Expectation expectAnyone(std::uint32_t twist, int* opened) {
    auto expected = expect(phy::kWideOfdm, kOrder, 13);
    if (expected.ofdm_burst) {
        expected.ofdm_burst->from = wire::kNoStation;
        expected.ofdm_burst->accepts = {};
        expected.ofdm_burst->first_contact = contact(twist, opened);
    }
    return expected;
}

// The head of the header the fixture sends for one member at rung 4.
wire::KnownBits knownHead() {
    std::vector<std::uint8_t> content(wire::kShortContentBytes);
    wire::packControl(announce(1, RungCode{4}), content);
    std::vector<std::uint8_t> mask(content.size(), 0);
    std::fill_n(mask.begin(), wire::kHeadBytes, std::uint8_t{0xFF});
    return wire::knownBlock(content, mask, wire::pairKey({1}, {2}));
}

// A call's burst reader that may hear its caller's first burst again: its own header would come to
// another station, so it refuses this one, as it does a CallBurst.
std::shared_ptr<OfdmBurstDecoder> expectRepeat(int* opened) {
    auto expected = expect(phy::kWideOfdm, kOrder, 1).ofdm_burst;
    if (!expected) return nullptr;
    expected->settled_rung = RungCode{4};
    expected->to = {9};
    expected->repeated = RepeatedHead{.known = knownHead(), .opens = contact(0, opened)};
    constexpr SampleTime kRead = 20'000;
    return prepareOfdmBurst(
        expected, sync::ofdmChirp(phy::kWideOfdm), nullptr,
        ReadBudget{.decode_bound = kRead, .ofdm = {.read = kRead, .reread = kRead}});
}

test::Heard hear(const Burst& sent) {
    return test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52011});
}

void checkOpened(const Burst& sent, const std::vector<RxEvent>& events) {
    const std::size_t members = sent.blocks.size();
    CHECK(events.size() == members + 1);
    if (events.size() != members + 1) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    CHECK(!events.front().last);
    for (std::size_t k = 0; k < members; ++k) {
        CHECK(events[k + 1].kind == RxEventKind::FrameDecoded);
        CHECK(events[k + 1].info == sent.blocks[k]);
        CHECK(events[k + 1].last == (k + 1 == members));
    }
}

}  // namespace

// The descriptor names the caller, the members' count and rung, and so their key.
ULTRA_TEST(aNewCallersBurstOpensByItsDescriptor) {
    for (const std::size_t members : {1U, 3U}) {
        const auto sent = render(phy::kWideOfdm, kOrder, members, {.rung = RungCode{4}});
        const auto heard = hear(sent);
        for (const std::size_t piece : {std::size_t{777}, heard.audio.size()}) {
            int opened = 0;
            checkOpened(sent, receive(heard.audio, expectAnyone(0, &opened), piece));
            CHECK(opened > 0);
        }
    }
}

// A twin of the callee, or a lost descriptor: no key, so no member is read, and the burst closes.
ULTRA_TEST(aNewCallersLostDescriptorOpensNoMember) {
    auto sent = render(phy::kWideOfdm, kOrder, 3);
    for (const bool erased : {false, true}) {
        if (erased)
            std::fill(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.descriptor),
                      sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.boundaries.front()),
                      0.0F);
        int opened = 0;
        const auto events =
            receive(hear(sent).audio, expectAnyone(erased ? 0U : 1U, &opened), 1024);
        CHECK(opened == 0);
        CHECK(events.size() == 1);
        if (events.size() != 1) return;
        CHECK(events.front().kind == RxEventKind::DescriptorLost && events.front().last);
    }
}

// The descriptor opens under a key the members were not sent with: they are read and refused.
ULTRA_TEST(aNewCallersDescriptorVouchesForNoMember) {
    const auto sent =
        render(phy::kWideOfdm, kOrder, 2, {.rung = RungCode{4}, .data_key = keyFor(kCall + 1)});
    int opened = 0;
    const auto events = receive(hear(sent).audio, expectAnyone(0, &opened), 1024);
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(events[0].kind == RxEventKind::DescriptorDecoded);
    CHECK(events[1].kind == RxEventKind::FrameFailed && events[2].kind == RxEventKind::FrameFailed);
}

// A lost one closes in the stream, at its own end, and leaves nothing for a call.
ULTRA_TEST(aLostFirstDescriptorClosesAtItsOwnEnd) {
    const auto sent = render(phy::kWideOfdm, kOrder, 3);
    const auto heard = hear(sent);
    int opened = 0;
    const auto expected = expectAnyone(1, &opened);
    RobustReceiver receiver(sync::ofdmChirp(phy::kWideOfdm), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);  // no finish
    CHECK(events.size() == 1);
    if (events.size() != 1) return;
    const RxEvent& lost = events.front();
    CHECK(lost.kind == RxEventKind::DescriptorLost && lost.last);
    const auto end =
        static_cast<SampleTime>(sent.boundaries.front()) + static_cast<SampleTime>(heard.delay);
    CHECK(lost.burst_end && std::abs(*lost.burst_end - end) <= 3);
    CHECK(lost.first_burst == kNoFirstBurst && !lost.path_cfo);
    receiver.newSession(0, FirstBurstId{1});
    CHECK(receiver.channelEvidenceFrames() == 0);
}

// The member failed and its resend fails too, each alone: they join when the call the burst made
// keeps that burst's pool, and not when it names another burst or none.
ULTRA_TEST(aNewCallersFailedMemberJoinsItsResend) {
    auto sent = render(phy::kWideOfdm, kOrder, 1, {.rung = RungCode{4}});
    for (std::size_t i = sent.boundaries[0]; i < sent.boundaries[1]; ++i)
        sent.audio[i] *= kWeak;
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const std::size_t turn = sent.audio.size();
    const std::vector<float> once = sent.audio;
    sent.audio.insert(sent.audio.end(), once.begin(), once.end());
    const auto heard = hear(sent);
    const auto audio = std::span(heard.audio);
    for (const bool named : {true, false}) {
        int opened = 0;
        const auto first = expectAnyone(0, &opened);
        RobustReceiver receiver(sync::ofdmChirp(phy::kWideOfdm), kShapes, first.accepts);
        receiver.setExpectation(first, 0);
        std::vector<RxEvent> events;
        receiver.push(audio.first(turn), events);
        CHECK(events.size() == 2 && events.back().kind == RxEventKind::FrameFailed);
        if (events.size() != 2) return;
        const FirstBurstId first_burst = events.front().first_burst;
        CHECK(first_burst != kNoFirstBurst && events.back().first_burst == kNoFirstBurst);
        receiver.setExpectation(expect(phy::kWideOfdm, kOrder, 1), 0);
        receiver.newSession(0, named ? first_burst : FirstBurstId{99});
        CHECK(receiver.channelEvidenceFrames() == (named ? 2 : 0));
        events.clear();
        receiver.push(audio.subspan(turn), events);
        receiver.finish(events);
        CHECK(events.size() == 2);
        if (events.size() != 2) return;
        CHECK((events.back().kind == RxEventKind::FrameDecoded) == (named));
        CHECK(events.back().copies == (named ? 2 : 1));
    }
}

// Two callers' bursts decode before either is handled: each call takes its own burst's pool, once.
ULTRA_TEST(eachCallTakesItsOwnFirstBurstsPool) {
    const auto pool = [](std::uint32_t from) {
        return std::make_shared<PriorPool>(
            PriorPath{.from = {from}, .to = {2}, .carriers = phy::kWideOfdm.carriers});
    };
    PathPools pools;
    const auto a = pool(1);
    const auto b = pool(3);
    const FirstBurstId first = pools.open(a);
    const FirstBurstId second = pools.open(b);
    CHECK(first != second);
    pools.newCall(first);
    CHECK(pools.find(a->path()) == a.get() && pools.find(b->path()) == nullptr);
    pools.newCall(second);
    CHECK(pools.find(b->path()) == b.get() && pools.find(a->path()) == nullptr);
    pools.newCall(second);
    CHECK(pools.find(b->path()) == nullptr);
    // One caller twice: the call the second burst makes does not take the first's.
    const FirstBurstId earlier = pools.open(a);
    const auto again = pool(1);
    pools.newCall(pools.open(again));
    CHECK(pools.find(a->path()) == again.get());
    for (int k = 0; k < 4; ++k)
        pools.open(pool(5));
    pools.newCall(earlier);  // the oldest made room
    CHECK(pools.find(a->path()) == nullptr);
}

// One way to accept the members, and a new caller always sends a chirp.
ULTRA_TEST(aFirstContactStandsAlone) {
    int opened = 0;
    auto expected = expectAnyone(0, &opened).ofdm_burst;
    CHECK(expected && isPreparable(*expected));
    if (!expected) return;
    auto both = *expected;
    both.accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return true; };
    CHECK(!isPreparable(both));
    auto neither = *expected;
    neither.first_contact = {};
    CHECK(!isPreparable(neither));
    auto window = *expected;
    window.reply_window = ReplyWindow{.from = 0, .to = 100};
    CHECK(!isPreparable(window));
    auto named = *expected;
    named.from = {1};
    CHECK(!isPreparable(named));
    const auto chirp = sync::ofdmChirp(phy::kWideOfdm);
    CHECK(prepareOfdmBurst(expected, chirp) != nullptr);
    CHECK(!prepareOfdmBurst(
        expected, chirp,
        std::make_shared<PriorPool>(PriorPath{.from = {1}, .to = {2}, .carriers = 59})));
}

// The call's own header refused, a first burst's repeat takes one decode more (rx.md, A burst from
// a new caller). The chirp's CFO is 2 Hz off, so both hypotheses are read before it: three reads of
// 20,000 samples fit the member's 61,056 when they start as the header ends. Started 10,000 late,
// as behind a chirp reported late, the last does not run, and the member reads all the same.
ULTRA_TEST(aRepeatedHeaderPastTheBudgetLeavesTheMembersTheirReads) {
    const auto sent = render(phy::kWideOfdm, kOrder, 1, {.rung = RungCode{4}});
    const auto heard = hear(sent);
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const std::size_t header_end = sent.boundaries.front() + heard.delay + filter.delaySamples();
    for (const std::size_t late : {500U, 10'000U}) {
        int opened = 0;
        const auto decoder = expectRepeat(&opened);
        CHECK(decoder != nullptr);
        if (!decoder) return;
        OfdmBurstReader reader(
            decoder,
            OfdmAnchor{.chirp = {.start = static_cast<SampleTime>(sent.anchor + heard.delay),
                                 .start_fraction = 0.0,
                                 .cfo_hz = 5.3,
                                 .strength = 1.0,
                                 .order = kOrder}},
            {}, filter.delaySamples(), std::make_shared<ReadLedger>());
        const bool affords = late == 500;
        const auto head = reader.next(std::span(analytic).first(header_end + late), 0, false);
        CHECK(head && head->kind ==
                          (affords ? RxEventKind::DescriptorDecoded : RxEventKind::DescriptorLost));
        CHECK(reader.lastAttempts() == (affords ? 3 : 2) && (opened > 0) == affords);
        const auto member = reader.next(analytic, 0, true);
        CHECK(member && member->kind == RxEventKind::FrameDecoded &&
              member->info == sent.blocks[0]);
    }
}

// A caller that declines sends its frame 3 behind the other chirp order: read alone, at once, with
// no OFDM read of the burst expected in this one.
ULTRA_TEST(aControlInTheOtherOrderCostsNoReadOfTheBurstExpected) {
    test::Transmission sent;
    test::appendMarkedBurst(sent, test::kShortControl, 1.0,
                            {test::randomInfo(test::kShortControl.code.info_bits / 8, 52021)},
                            sync::ChirpOrder::DownUp);
    sent.audio.resize(sent.audio.size() + 96'000, 0.0F);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 10.0, .dial_offset_hz = 7.3, .seed = 52021});
    int opened = 0;
    auto expected = expectAnyone(0, &opened);
    expected.accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(sync::kWideChirp, kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    const std::span<const float> audio(heard.audio);
    std::size_t reads = 0;
    for (std::size_t at = 0; at < audio.size(); at += 480) {
        receiver.push(audio.subspan(at, std::min<std::size_t>(480, audio.size() - at)), events);
        reads += receiver.work().reads;
    }
    CHECK(events.size() == 1 && opened == 0 && reads == 1);
    if (events.size() != 1) return;
    CHECK(events[0].kind == RxEventKind::FrameDecoded && events[0].info == sent.infos[0]);
}

}  // namespace ultra::rx::burst_test
