// A caller's first burst's header (CallBurst): its bytes, what a parser refuses, and the check of
// the station it calls, which knows neither its sender nor its seq.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

using Content = std::array<std::uint8_t, kShortContentBytes>;
using Block = std::array<std::uint8_t, kShortBlockBytes>;

constexpr StationHash kCaller{0xb4dc2c};
constexpr StationHash kCallee{0xeffaa8};
constexpr ControlFrame kBurst{0x0102, kCaller, kCallee, CallBurst{1, RungCode{4}, 450, 58}};

std::uint32_t calleeKey() {
    return callsignKey(makeCallsign("W1AW").value_or(Callsign{}));
}

Content packed(const ControlFrame& frame) {
    Content out{};
    packControl(frame, out);
    return out;
}

Block sealed(const ControlFrame& frame, std::uint32_t key) {
    Block block{};
    sealInfoBlock(packed(frame), key, block);
    return block;
}

}  // namespace

ULTRA_TEST(aCallBurstsHeaderMatchesThePinnedBytes) {
    CHECK((packed(kBurst) == Content{0x0c, 0x01, 0x02, 0xb4, 0xdc, 0x2c, 0xef, 0xfa, 0xa8, 0x01,
                                     0x04, 0x2d, 0x00, 0x3a, 0x00, 0x00}));
    const auto read = parseControl(packed(kBurst));
    CHECK(read.has_value());
    if (!read) return;
    CHECK(read->seq == 0x0102 && read->from == kCaller && read->to == kCallee);
    const auto* got = std::get_if<CallBurst>(&read->body);
    CHECK(got && got->frames == 1 && got->rung == RungCode{4} && got->deaf_after_ms == 450 &&
          got->payload_bytes == 58);
}

ULTRA_TEST(aCallBurstNamesItsMembersAndAnOfdmRung) {
    const Content good = packed(kBurst);
    const auto with = [&good](std::size_t at, std::uint8_t value) {
        Content content = good;
        content[at] = value;
        return parseControl(content).has_value();
    };
    for (unsigned i = 0; i < 256; ++i) {
        const auto byte = static_cast<std::uint8_t>(i);
        CHECK(with(9, byte) == (i >= 1 && i <= kMaxDescriptorFrames));
        CHECK(with(10, byte) == isOfdm(RungCode{byte}));
        CHECK(with(11, byte));
        CHECK(with(14, byte) == (i == 0) && with(15, byte) == (i == 0));
    }
    ControlFrame bad = kBurst;
    bad.to = kEveryStation;
    CHECK(!validCallBurst(bad));
    bad.to = kCaller;
    CHECK(!validCallBurst(bad));
    CHECK(validCallBurst(kBurst));
}

// The station called opens it with its own key alone; a twin of its hash, another station, a
// damaged block and every other kind open nothing.
ULTRA_TEST(onlyTheStationCalledOpensACallBurst) {
    const std::uint32_t key = callPairKey(kCaller, kCallee, calleeKey());
    CHECK(controlKey(kBurst, calleeKey()) == key);
    const Block block = sealed(kBurst, key);
    const auto opened = openCallBurst(block, {kCallee, calleeKey()});
    CHECK(opened && opened->from == kCaller && opened->seq == 0x0102);
    CHECK(!openCallBurst(block, {kCallee, calleeKey() + 1}));
    CHECK(!openCallBurst(block, {StationHash{0x123456}, calleeKey()}));
    CHECK(!openCallBurst(std::span(block).first(block.size() - 1), {kCallee, calleeKey()}));
    for (std::size_t bit = 0; bit < 8 * block.size(); ++bit) {
        Block damaged = block;
        damaged[bit / 8] = static_cast<std::uint8_t>(damaged[bit / 8] ^ (1U << (bit % 8)));
        CHECK(!openCallBurst(damaged, {kCallee, calleeKey()}));
    }
    // The pair key alone seals an ordinary descriptor: no call's.
    CHECK(!openCallBurst(sealed(kBurst, pairKey(kCaller, kCallee)), {kCallee, calleeKey()}));
    const ControlFrame third{0x0102, kCaller, kCallee,
                             ShortConnect{0x0a, kNoRung, 0, 450, ControlCode::Bits224}};
    CHECK(!openCallBurst(sealed(third, key), {kCallee, calleeKey()}));
    const CalledStation station{kCallee, calleeKey()};
    CHECK(!firstContactAccepts(block, &station));
}

// The Connect that follows an unanswered first burst says that its stream begins with the caller's
// callsign item, as that burst's did.
ULTRA_TEST(aConnectSaysWhetherItsStreamNamesTheCaller) {
    for (const bool named : {false, true}) {
        Connect connect{};
        connect.caller = makeCallsign("VE2ABC").value_or(Callsign{});
        connect.waveform_mask = catalogWaveformMask(Band::Wide);
        connect.callsign_item = named;
        std::vector<std::uint8_t> content(kLongContentBytes);
        packControl({7, hashCallsign(connect.caller), kCallee, connect}, content);
        const auto parsed = parseControl(content);
        CHECK(parsed && std::get<Connect>(parsed->body).callsign_item == named);
    }
}

}  // namespace ultra::wire
