#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "ack_air.hpp"
#include "air.hpp"
#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"

namespace ultra::rx {

using test::ackOf;
using test::Air;
using test::Heard;
using test::kAckCode;
using test::kAckLead;
using test::kAckWindow;
using test::randomInfo;
using test::receiveAck;
using test::SentAck;
using test::sentBlocks;

namespace {

// A shorter tone ACK (link.md, the ACK's length follows the acknowledged burst): the same 56-bit
// block in 120 coded bits, 30 data symbols.
constexpr fec::CodeSpec kShortAck{.info_bits = 56, .air_bits = 120};

// The window over `sent`'s ACK, `base` samples into the stream, heard `delay` late, of `code`.
AckWindow windowOver(const SentAck& sent, SampleTime base, std::size_t delay, fec::CodeSpec code) {
    const SampleTime open = base + static_cast<SampleTime>(kAckLead + delay);
    return {.from = open,
            .to = open + static_cast<SampleTime>(kAckWindow),
            .cfo_hz = Air{}.dial_offset_hz,
            .accepts = sentBlocks(sent.infos),
            .code = code};
}

}  // namespace

// One receiver, two windows in a row, a short ACK then a full one: each window decodes the ACK of
// the length it names, at its start, the receiver taking each window's word, law and decoder.
ULTRA_TEST(eachWindowDecodesTheAckLengthItNames) {
    const SentAck first = ackOf(randomInfo(kShortAck.info_bits / 8, 41), kAckWindow / 3, kShortAck);
    const SentAck second = ackOf(randomInfo(kAckCode.info_bits / 8, 42), kAckWindow / 2);
    std::vector<float> audio = first.audio;
    audio.insert(audio.end(), second.audio.begin(), second.audio.end());
    const Heard heard = test::overTheAir(audio, Air{.snr_db = 0.0, .seed = 43});
    const std::span<const float> stream(heard.audio);
    AckReceiver receiver{Band::Wide};
    std::vector<AckEvent> events;
    receiver.expect(windowOver(first, 0, heard.delay, kShortAck));
    receiver.push(stream.first(first.audio.size()), events);
    CHECK(events.size() == 1);
    const auto base = static_cast<SampleTime>(first.audio.size());
    receiver.expect(windowOver(second, base, heard.delay, kAckCode));
    receiver.push(stream.subspan(first.audio.size()), events);
    CHECK(events.size() == 2);
    if (events.size() != 2) return;
    CHECK(events[0].decoded && events[0].info == first.infos[0]);
    CHECK(events[1].decoded && events[1].info == second.infos[0]);
    CHECK(events[0].end - events[0].start ==
          static_cast<SampleTime>(phy::ackSamples(kShortAck.air_bits, Band::Wide)));
    CHECK(events[1].end - events[1].start ==
          static_cast<SampleTime>(phy::ackSamples(kAckCode.air_bits, Band::Wide)));
    const auto truth = static_cast<double>(first.start + heard.delay);
    CHECK(std::abs(static_cast<double>(events[0].start) - truth) <= 16.0);
}

// A window names one length: a short ACK where the full one is due reads as no ACK, and the full
// ACK where the short one is due as well. The sender knows its burst's rung, so only that length
// is ever tried.
ULTRA_TEST(anAckOfAnotherLengthIsNoAck) {
    const SentAck shorter =
        ackOf(randomInfo(kShortAck.info_bits / 8, 51), kAckWindow / 2, kShortAck);
    const Heard short_heard = test::overTheAir(shorter.audio, Air{.snr_db = 10.0, .seed = 52});
    const std::vector<AckEvent> as_full = receiveAck(short_heard, sentBlocks(shorter.infos));
    CHECK(as_full.size() == 1 && !as_full[0].decoded);

    const SentAck full = ackOf(randomInfo(kAckCode.info_bits / 8, 53), kAckWindow / 2);
    const Heard full_heard = test::overTheAir(full.audio, Air{.snr_db = 10.0, .seed = 54});
    AckReceiver receiver{Band::Wide};
    std::vector<AckEvent> as_short;
    receiver.expect(windowOver(full, 0, full_heard.delay, kShortAck));
    receiver.push(full_heard.audio, as_short);
    CHECK(as_short.size() == 1 && !as_short[0].decoded);
}

}  // namespace ultra::rx
