// The answers of a short call's receiver whose stream still owes its caller's name (link.md, The
// callsign item): a proven burst is asked for the name again, never credited with it.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "link/arq.hpp"
#include "link/callsign_item.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung = call_fixture::kRung5;
constexpr std::size_t kSlots = 2;
constexpr SampleTime kTurn = 1'700'000;
constexpr std::uint8_t kFar = wire::kFarFromOrigin;

session::DataSetup owedSetup() {
    auto setup = call_fixture::setupAt(session::CallRole::Answerer, kRung);
    setup.callsign_item = true;
    return setup;
}

struct Member {
    std::uint16_t seq;
    std::uint32_t offset;
    std::uint8_t from_origin = 1;
};

// One burst of two slots at `start`: its descriptor (none: lost), then each slot's member.
struct Burst {
    std::optional<wire::Descriptor> head{};
    std::optional<Member> first{};
    std::optional<Member> second{};
    std::uint8_t epoch = 0;  // the members', their descriptor lost
};

wire::Descriptor headAt(std::uint8_t epoch, std::uint16_t base) {
    const auto codewords =
        static_cast<std::uint8_t>(rx::ofdmDataCode(*rungOfCode(kRung)).air_bits / 648);
    return {static_cast<std::uint8_t>(kSlots), codewords, kRung, true, base, epoch};
}

std::vector<std::uint8_t> blockOf(Member member, std::uint8_t epoch) {
    std::vector<std::uint8_t> block(engine::dataBlockBytes(Band::Wide, kRung));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    const std::vector<std::uint8_t> bytes(wire::dataCapacityBytes(content.size()), 0x5A);
    wire::packData({.seq = member.seq,
                    .offset = member.offset,
                    .from_origin = member.from_origin,
                    .move_epoch = epoch},
                   bytes, content);
    const auto setup = owedSetup();
    const auto pair = wire::callPairKey(setup.peer, call_fixture::kB, setup.keys.callee);
    wire::sealInfoBlock(content, wire::dataKey(pair, setup.seq), block);
    return block;
}

std::optional<engine::AckJob> answerTo(engine::DataReceiver& receiver, SampleTime start,
                                       const Burst& burst) {
    rx::RxEvent head{};
    head.kind = burst.head ? rx::RxEventKind::DescriptorDecoded : rx::RxEventKind::DescriptorLost;
    head.descriptor = burst.head;
    head.evidence.start = start;
    head.evidence.clock_ratio = 1.0;
    CHECK(!receiver.event(head, 0).ack);
    std::optional<engine::AckJob> ack;
    for (std::size_t slot = 0; slot < kSlots; ++slot) {
        rx::RxEvent member{};
        member.modulation = rungOfCode(kRung)->modulation;
        member.code = rx::ofdmDataCode(*rungOfCode(kRung));
        member.evidence = head.evidence;
        member.member = slot;
        member.last = slot + 1 == kSlots;
        const auto& sent = slot == 0 ? burst.first : burst.second;
        member.kind = sent ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
        if (sent) member.info = blockOf(*sent, burst.head ? burst.head->move_epoch : burst.epoch);
        ack = receiver.event(member, 0).ack;
    }
    return ack;
}

// The answer claims nothing up to the epoch's origin and may claim later frames in its mask.
void checkOwns(const std::optional<engine::AckJob>& ack, std::uint8_t epoch, std::uint8_t group,
               std::uint16_t mask) {
    CHECK(ack && ack->word.type == wire::AckType::Ack);
    if (!ack) return;
    CHECK(ack->word.move_epoch == epoch && ack->word.group == group &&
          ack->word.frame_mask == mask);
}

}  // namespace

ULTRA_TEST(aProvenBurstWithoutTheNameIsAskedForItAgain) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    CHECK(receiver.namesCaller());
    // Its descriptor alone, then with its second member.
    checkOwns(answerTo(receiver, kTurn, {.head = headAt(0, 0)}), 0, 0, 0);
    checkOwns(answerTo(receiver, 2 * kTurn, {.head = headAt(0, 0), .second = Member{1, 152}}), 0, 0,
              2);
    // A member alone proves the burst too.
    checkOwns(answerTo(receiver, 3 * kTurn, {.second = Member{1, 152}}), 0, 0, 2);
    CHECK(!receiver.caller() && !receiver.mustClose());
}

ULTRA_TEST(aBurstOfWhichNothingDecodedIsNotAnsweredWhileTheNameIsOwed) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    CHECK(!answerTo(receiver, kTurn, {}));
    // The same burst is answered once no name is owed: its rung's shape is the only one there.
    engine::DataReceiver named(call_fixture::setupAt(session::CallRole::Answerer, kRung),
                               call_fixture::kB);
    CHECK(!named.namesCaller());
    checkOwns(answerTo(named, kTurn, {.head = headAt(0, 0)}), 0, 0, 0);
}

// A descriptor carries the pair's key, not the call's: one of an earlier call draws an answer
// under this call's key, which the earlier call's sender refuses.
ULTRA_TEST(anEarlierCallsDescriptorDrawsAnAnswerThatCallRefuses) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    const auto ack = answerTo(receiver, kTurn, {.head = headAt(0, 0)});
    checkOwns(ack, 0, 0, 0);
    CHECK(!receiver.caller());
    if (!ack) return;
    const auto block = wire::sealAck(ack->word, ack->key);
    for (const bool earlier : {true, false}) {
        auto setup = call_fixture::setupAt(session::CallRole::Caller, kRung);
        if (earlier) --setup.seq;
        engine::DataSender sender(setup, call_fixture::kA, call_fixture::streamOf(16));
        const auto job = sender.nextJob(0);
        CHECK(job.has_value());
        if (!job) continue;
        const auto end =
            job->not_before + engine::dataBurstSamples(Band::Wide, kRung, job->frames.size());
        const rx::AckWindow window = sender.sent(end, 0, 0.0);
        CHECK(window.accepts(block, window.code) == !earlier);
    }
}

ULTRA_TEST(aRecutKeepsTheAnswerAtItsOriginUntilTheNameArrives) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    checkOwns(answerTo(receiver, kTurn, {.head = headAt(0, 0), .second = Member{1, 152}}), 0, 0, 2);
    checkOwns(answerTo(receiver, 2 * kTurn, {.head = headAt(1, 2), .second = Member{3, 152}}), 1, 2,
              2);
    CHECK(!receiver.caller());
}

// Frames in order without the name would be a claim to it: silence, at the first cut and after a
// re-cut alike.
ULTRA_TEST(aBurstInOrderWithoutTheNameIsNotAnswered) {
    for (const bool recut : {false, true}) {
        engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
        const auto head = recut ? headAt(1, 2) : headAt(0, 0);
        const auto origin = static_cast<std::uint16_t>(recut ? 2 : 0);
        CHECK(!answerTo(receiver, kTurn, {.head = head, .first = Member{origin, 152, 0}}));
        CHECK(!receiver.caller() && !receiver.mustClose());
    }
}

// A descriptor of the same pair can name another base for the epoch: the two cannot both be this
// sender's, and an answer at the wrong one would credit the name. Silence until the next epoch.
ULTRA_TEST(aDisputedOriginIsNotAnsweredUntilTheNextEpoch) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    checkOwns(answerTo(receiver, kTurn, {.head = headAt(1, 2)}), 1, 2, 0);
    CHECK(!answerTo(receiver, 2 * kTurn, {.head = headAt(1, 1)}));
    CHECK(!answerTo(receiver, 3 * kTurn, {.head = headAt(1, 2)}));
    checkOwns(answerTo(receiver, 4 * kTurn, {.head = headAt(2, 3)}), 2, 3, 0);
}

// A member names its epoch's origin as a descriptor does: adopted with none heard, the same as the
// descriptor that follows; another origin is the same dispute.
ULTRA_TEST(aMemberNamesItsEpochsOriginAsADescriptorDoes) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    checkOwns(answerTo(receiver, kTurn, {.second = Member{3, 152, 1}, .epoch = 1}), 1, 2, 2);
    checkOwns(answerTo(receiver, 2 * kTurn, {.head = headAt(1, 2)}), 1, 2, 2);
    CHECK(!answerTo(receiver, 3 * kTurn, {.second = Member{3, 152, 0}, .epoch = 1}));
    CHECK(!answerTo(receiver, 4 * kTurn, {.head = headAt(1, 2)}));
    checkOwns(answerTo(receiver, 5 * kTurn, {.second = Member{5, 152, 1}, .epoch = 2}), 2, 4, 2);
}

// A member that contradicts what the receiver holds is refused: it proves nothing, is neither held
// nor staged, and no ACK claims it. A repeat of a held one still proves its burst.
ULTRA_TEST(aMemberOfAnotherStreamIsRefused) {
    engine::DataReceiver receiver(call_fixture::setupAt(session::CallRole::Answerer, kRung),
                                  call_fixture::kB);
    checkOwns(answerTo(receiver, kTurn, {.second = Member{11, 152, 1}, .epoch = 2}), 2, 10, 2);
    // A frame waits for epoch 3, whose start it is too far from to name.
    checkOwns(answerTo(receiver, 2 * kTurn, {.second = Member{43, 152, kFar}, .epoch = 3}), 2, 10,
              2);
    // Epoch 1, left behind: its start lies before what the receiver expects.
    CHECK(!answerTo(receiver, 3 * kTurn, {.second = Member{6, 0, 1}, .epoch = 1}));
    // Marked far: a late frame of an epoch left behind, one too near and one too far for a later
    // epoch to have sent, and one of this epoch whose start is near.
    int turns = 3;
    const auto turn = [&] { return ++turns * kTurn; };
    for (const std::uint16_t seq : std::array<std::uint16_t, 3>{9, 40, 73})
        CHECK(!answerTo(receiver, turn(), {.second = Member{seq, 0, kFar}, .epoch = 1}));
    CHECK(!answerTo(receiver, turn(), {.second = Member{12, 304, kFar}, .epoch = 2}));
    // This epoch with another start, alone and beside the descriptor that names the right one.
    CHECK(!answerTo(receiver, turn(), {.second = Member{12, 304, 0}, .epoch = 2}));
    checkOwns(answerTo(receiver, turn(), {.head = headAt(2, 10), .second = Member{12, 304, 0}}), 2,
              10, 2);
    checkOwns(answerTo(receiver, turn(), {.second = Member{11, 152, 1}, .epoch = 2}), 2, 10, 2);
    // The next epoch opens where its descriptor says.
    checkOwns(answerTo(receiver, turn(), {.head = headAt(3, 12)}), 3, 12, 0);
}

// The sender's own limits end a call whose name never arrives: the receiver, which cannot see
// which answers were heard, never hangs up on a sender that may still be making progress.
ULTRA_TEST(aNameOwedForManyBurstsIsStillAskedFor) {
    engine::DataReceiver receiver(owedSetup(), call_fixture::kB);
    for (int k = 1; k <= 2 * link::kMaxBurstsWithoutProgress; ++k)
        checkOwns(answerTo(receiver, k * kTurn, {.head = headAt(0, 0)}), 0, 0, 0);
    CHECK(!receiver.mustClose());
}
