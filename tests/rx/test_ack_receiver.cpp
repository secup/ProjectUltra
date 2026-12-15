#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/ack_receiver.hpp"
#include "sim/random.hpp"
#include "wire/ack_word.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;

constexpr fec::CodeSpec kAckCode{.info_bits = 56, .air_bits = phy::kAckAirBits};
constexpr std::size_t kLead = 48'000;
constexpr std::size_t kWindow = 72'000;  // 1.5 s: link's bound on when an ACK starts

// An ACK `offset` samples into a window that opens after kLead of silence.
struct Sent {
    std::vector<float> audio;
    std::vector<std::vector<std::uint8_t>> infos;
    std::size_t start;  // the ACK's first sample
};

// The ACK of the information block `info`.
Sent ackOf(std::vector<std::uint8_t> info, std::size_t offset) {
    Sent sent{.audio = std::vector<float>(kLead + offset, 0.0F),
              .infos = {std::move(info)},
              .start = kLead + offset};
    const fec::Codec codec(kAckCode);
    std::vector<std::uint8_t> air(kAckCode.air_bits / 8);
    codec.encode(sent.infos[0], air);
    std::vector<std::uint8_t> bits;
    bits.reserve(kAckCode.air_bits);
    for (std::size_t i = 0; i < kAckCode.air_bits; ++i)
        bits.push_back(static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1));
    phy::ackModulate(bits, test::kPeak, sent.audio);
    sent.audio.resize(kLead + kWindow + phy::ackSamples(kAckCode.air_bits) + kLead, 0.0F);
    return sent;
}

Sent ackAt(std::size_t offset, std::uint64_t seed) {
    return ackOf(test::randomInfo(kAckCode.info_bits / 8, seed), offset);
}

// The window's one event under `accepts`.
std::vector<AckEvent> receiveUnder(const Heard& heard, Acceptance accepts) {
    AckReceiver receiver(kAckCode);
    const SampleTime open = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = open,
                     .to = open + static_cast<SampleTime>(kWindow),
                     .cfo_hz = Air{}.dial_offset_hz,
                     .accepts = std::move(accepts)});
    std::vector<AckEvent> events;
    receiver.push(heard.audio, events);
    return events;
}

// wire's check under `key`, the key held by value (the acceptance outlives the caller's frame).
Acceptance ackUnder(std::uint32_t key) {
    return [key](std::span<const std::uint8_t> block) { return wire::ackAccepts(block, &key); };
}

std::vector<AckEvent> receive(const Sent& sent, const Heard& heard, std::size_t chunk = 0,
                              double cfo_hz = Air{}.dial_offset_hz) {
    AckReceiver receiver(kAckCode);
    const SampleTime open = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = open,
                     .to = open + static_cast<SampleTime>(kWindow),
                     .cfo_hz = cfo_hz,
                     .accepts = test::sentBlocks(sent.infos)});
    std::vector<AckEvent> events;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size();) {
        const std::size_t take = chunk == 0 ? audio.size() : std::min(chunk, audio.size() - at);
        receiver.push(audio.subspan(at, take), events);
        at += take;
    }
    return events;
}

}  // namespace

// wire to air and back (Codex on #109): an ACK word sealed under the call's ACK key, coded,
// modulated and heard at 0 dB decodes under that key to the same word. The same audio is refused
// under the bare pair key (the low 24 bits differ: 0x345678 against the call key's) and under the
// next call's seq.
ULTRA_TEST(aSealedAckDecodesUnderItsCallsKeyAlone) {
    constexpr std::uint32_t kPair = 0x12345678;
    const wire::AckWord word{.type = wire::AckType::Ack,
                             .group = 9,
                             .frame_mask = 0x0006,
                             .rung = kNoRung,
                             .drive = wire::DriveAdvice::Hold,
                             .move_epoch = 2};
    const std::uint32_t key = wire::ackKey(kPair, 0x1234);
    const std::array<std::uint8_t, wire::kAckBlockBytes> block = wire::sealAck(word, key);
    const Sent sent = ackOf({block.begin(), block.end()}, kWindow / 3);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = 40});
    const std::vector<AckEvent> events = receiveUnder(heard, ackUnder(key));
    CHECK(events.size() == 1 && events[0].decoded && events[0].info == sent.infos[0]);
    if (events.size() == 1 && events[0].info.size() == wire::kAckBlockBytes) {
        const std::optional<wire::AckWord> opened =
            wire::openAck(std::span<const std::uint8_t, wire::kAckBlockBytes>(
                events[0].info.data(), wire::kAckBlockBytes));
        CHECK(opened && *opened == word);
    }
    for (const std::uint32_t wrong : {kPair, wire::ackKey(kPair, 0x1235)}) {
        const std::vector<AckEvent> refused = receiveUnder(heard, ackUnder(wrong));
        CHECK(refused.size() == 1 && !refused[0].decoded);
    }
}

// An ACK anywhere in its window decodes, timed within a refinement step of its first sample.
ULTRA_TEST(anAckAnywhereInItsWindowDecodes) {
    for (std::size_t i = 0; i < 6; ++i) {
        const Sent sent = ackAt(i * (kWindow / 5), 10 + i);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = 10 + i});
        const std::vector<AckEvent> events = receive(sent, heard);
        CHECK(events.size() == 1);
        if (events.size() != 1) continue;
        CHECK(events[0].decoded && events[0].info == sent.infos[0]);
        const auto truth = static_cast<double>(sent.start + heard.delay);
        CHECK(std::abs(static_cast<double>(events[0].start) - truth) <= 16.0);
    }
}

// Near the floor: at -11 dB (AWGN, a 37 Hz dial, the peak-limited transmitter) every one of 20
// ACKs at random places in the window decodes (docs/design/rx.md, Tone ACK).
ULTRA_TEST(anAckDecodesAtMinus11Db) {
    std::size_t decoded = 0;
    for (std::uint64_t seed = 1; seed <= 20; ++seed) {
        sim::Random random(seed);
        const Sent sent = ackAt(static_cast<std::size_t>(random.uniform() * kWindow), seed);
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -11.0, .seed = seed});
        const std::vector<AckEvent> events = receive(sent, heard);
        decoded += events.size() == 1 && events[0].decoded ? 1 : 0;
    }
    CHECK(decoded == 20);
}

// With no threshold the acceptance is the only guard: a strong ACK whose block the window's
// acceptance refuses (sealed under another pair's key, or a stale one) is not decoded.
ULTRA_TEST(anAckTheAcceptanceRefusesIsNotDecoded) {
    const Sent sent = ackAt(kWindow / 2, 31);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 20.0, .seed = 31});
    const std::vector<std::vector<std::uint8_t>> other{
        test::randomInfo(kAckCode.info_bits / 8, 32)};
    AckReceiver receiver(kAckCode);
    const SampleTime open = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = open,
                     .to = open + static_cast<SampleTime>(kWindow),
                     .cfo_hz = Air{}.dial_offset_hz,
                     .accepts = test::sentBlocks(other)});
    std::vector<AckEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    if (events.size() != 1) return;
    CHECK(!events[0].decoded && events[0].info.empty());
    const auto truth = static_cast<double>(sent.start + heard.delay);
    CHECK(std::abs(static_cast<double>(events[0].start) - truth) <= 16.0);  // found, refused
    CHECK(receive(sent, heard).at(0).decoded);  // the same ACK under its own acceptance
}

// A window holding noise alone, or digital silence (a receiver fed zeros), decodes nothing; the
// silence gives no sync at all.
ULTRA_TEST(noiseOrSilenceDecodesNothing) {
    Sent sent = ackAt(0, 3);
    std::fill(sent.audio.begin(), sent.audio.end(), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 3});
    const std::vector<AckEvent> noise = receive(sent, heard);
    CHECK(noise.size() == 1 && !noise[0].decoded && noise[0].sync > 0.0);
    const Heard silence{.audio = std::vector<float>(heard.audio.size(), 0.0F), .delay = 0};
    const std::vector<AckEvent> none = receive(sent, silence);
    CHECK(none.size() == 1 && !none[0].decoded && none[0].sync == 0.0);
}

// From Codex's review: an ACK at the window's last start after digital silence (a muted input,
// the peer keyed late: most of the window's positions exactly zero) decodes, however clean. The
// noise median of a mostly silent window was 0 and the search reported it as silence. The same
// window with zeros in place of the ACK is empty.
ULTRA_TEST(aLateAckAfterDigitalSilenceDecodes) {
    const Sent sent = ackAt(kWindow, 41);
    const Heard raw{.audio = sent.audio, .delay = 0};
    const Heard zeros{.audio = std::vector<float>(sent.audio.size(), 0.0F), .delay = 0};
    for (const std::size_t chunk : {std::size_t{0}, std::size_t{480}}) {
        const std::vector<AckEvent> events = receive(sent, raw, chunk, 0.0);
        CHECK(events.size() == 1 && events[0].decoded && events[0].info == sent.infos[0]);
        if (events.size() == 1) CHECK(std::abs(events[0].start - SampleTime{120'000}) <= 16);
        const std::vector<AckEvent> none = receive(sent, zeros, chunk, 0.0);
        CHECK(none.size() == 1 && !none[0].decoded && none[0].sync == 0.0);
    }
}

// From Codex's review: a window opened kIdleHistory back is searched whole, the same as when it
// was set before the stream began: wide (from the ACK's start 1.5 s on) and narrow (`to` at
// `from`, which must not move).
ULTRA_TEST(aWindowOpenedAtTheLookbackIsSearchedWhole) {
    const Sent sent = ackAt(0, 51);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -6.0, .seed = 51});
    const SampleTime from = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    const auto idle = static_cast<std::size_t>(from + AckReceiver::kIdleHistory);
    for (const SampleTime width : {static_cast<SampleTime>(kWindow), SampleTime{0}}) {
        const AckWindow window{.from = from,
                               .to = from + width,
                               .cfo_hz = Air{}.dial_offset_hz,
                               .accepts = test::sentBlocks(sent.infos)};
        std::vector<AckEvent> early;
        std::vector<AckEvent> late;
        AckReceiver set_early(kAckCode);
        AckReceiver set_late(kAckCode);
        set_early.expect(window);
        set_early.push(std::span(heard.audio).first(idle), early);
        set_late.push(std::span(heard.audio).first(idle), late);
        set_late.expect(window);
        set_early.push(std::span(heard.audio).subspan(idle), early);
        set_late.push(std::span(heard.audio).subspan(idle), late);
        CHECK(early.size() == 1 && late.size() == 1);
        if (early.size() != 1 || late.size() != 1) continue;
        CHECK(early[0].decoded && early[0].info == sent.infos[0]);
        CHECK(late[0].sync == early[0].sync && late[0].start == early[0].start);
        CHECK(late[0].decoded == early[0].decoded && late[0].info == early[0].info);
    }
}

// The event is the same whatever the push sizes. An ACK the check refuses comes in the push that
// reaches the latest ACK's end plus decisionLag(), not before; one that decodes, in the push that
// reaches its own end plus decisionLag() (within the search step it was found on).
ULTRA_TEST(theEventComesByItsLagWhateverThePushes) {
    const Sent sent = ackAt(kWindow / 3, 21);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -6.0, .seed = 21});
    const std::vector<AckEvent> whole = receive(sent, heard);
    for (const std::size_t chunk : {std::size_t{1}, std::size_t{480}, std::size_t{4801}}) {
        const std::vector<AckEvent> pieces = receive(sent, heard, chunk);
        CHECK(pieces.size() == 1 && whole.size() == 1);
        if (pieces.size() != 1 || whole.size() != 1) continue;
        CHECK(pieces[0].decoded == whole[0].decoded && pieces[0].start == whole[0].start);
        CHECK(pieces[0].early == whole[0].early && pieces[0].attempts == whole[0].attempts);
    }
    const SampleTime open = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    const SampleTime to = open + static_cast<SampleTime>(kWindow);
    const auto ack = static_cast<SampleTime>(phy::ackSamples(kAckCode.air_bits));
    const auto refuse = [](std::span<const std::uint8_t>) { return false; };
    for (const bool decodes : {false, true}) {
        AckReceiver receiver(kAckCode);
        receiver.expect({.from = open,
                         .to = to,
                         .cfo_hz = Air{}.dial_offset_hz,
                         .accepts = decodes ? test::sentBlocks(sent.infos) : Acceptance(refuse)});
        const SampleTime own =
            static_cast<SampleTime>(sent.start + heard.delay) + ack + receiver.decisionLag();
        const auto due =
            static_cast<std::size_t>(decodes ? own - 200 : to + ack + receiver.decisionLag());
        std::vector<AckEvent> events;
        receiver.push(std::span(heard.audio).first(due - 1), events);
        CHECK(events.empty());
        receiver.push(std::span(heard.audio).subspan(due - 1, decodes ? 401 : 1), events);
        CHECK(events.size() == 1 && events[0].decoded == decodes && events[0].early == decodes);
        if (events.size() == 1) CHECK(events[0].attempts == 1);
    }
}

// win dev's review: a sync that is not an ACK's (another station's carrier, a chirp: anything
// that clears the bound) is decoded early and refused once its word would have ended; the ACK
// after it, a higher maximum, decodes early: two decodes in all, the same in sound-card pieces.
ULTRA_TEST(aSyncAloneBeforeTheAckCostsOneDecode) {
    const Sent sent = ackAt(kWindow, 61);
    Sent decoy = ackAt(0, 62);
    const auto sync_end = static_cast<std::ptrdiff_t>(
        decoy.start + phy::kAckSyncSymbols * static_cast<std::size_t>(phy::kRobustSymbolSamples));
    std::fill(decoy.audio.begin() + sync_end, decoy.audio.end(), 0.0F);
    std::vector<float> audio = sent.audio;
    for (std::size_t i = 0; i < audio.size(); ++i)
        audio[i] += 0.5F * decoy.audio[i];
    const Heard heard = test::overTheAir(audio, Air{.snr_db = 0.0, .seed = 61});
    for (const std::size_t chunk : {std::size_t{0}, std::size_t{480}}) {
        const std::vector<AckEvent> events = receive(sent, heard, chunk);
        CHECK(events.size() == 1);
        if (events.size() != 1) continue;
        CHECK(events[0].decoded && events[0].info == sent.infos[0]);
        CHECK(events[0].early && events[0].attempts == 2);
    }
}

// Noise alone: no window decodes, and the early decodes it adds stay within the bound's share
// (rx.md: at most 5 % of the windows decode a second time; measured none of 200). Each window in
// sound-card pieces, as a station reads it.
ULTRA_TEST(noiseAloneRarelyDecodesEarly) {
    constexpr int kWindows = 200;
    Sent quiet = ackAt(0, 3);
    std::fill(quiet.audio.begin(), quiet.audio.end(), 0.0F);
    int extra = 0;
    int decoded = 0;
    for (int w = 0; w < kWindows; ++w) {
        const Heard heard = test::overTheAir(
            quiet.audio, Air{.snr_db = 10.0, .seed = 700 + static_cast<std::uint64_t>(w)});
        const std::vector<AckEvent> events = receive(quiet, heard, 4800);
        CHECK(events.size() == 1);
        if (events.size() != 1) continue;
        decoded += events[0].decoded ? 1 : 0;
        extra += static_cast<int>(events[0].attempts) - 1;
        CHECK(events[0].attempts >= 1 && events[0].attempts <= 3);
    }
    std::printf("noise windows %d: decoded %d, early decodes beyond one %d\n", kWindows, decoded,
                extra);
    CHECK(decoded == 0);
    CHECK(extra <= kWindows / 10);
}

}  // namespace ultra::rx
