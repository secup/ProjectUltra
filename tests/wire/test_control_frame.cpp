// Control frames: round trips of every kind, the refusals, and the first-contact check. The pinned
// bytes come from an independent Python implementation.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

using Bytes = std::vector<std::uint8_t>;

Callsign callsignOf(const char* text) {
    return makeCallsign(text).value_or(Callsign{});
}
StationHash hashOf(const char* text) {
    return hashCallsign(callsignOf(text));
}
// A station as a Connect's check sees it.
CalledStation stationOf(const char* text) {
    return {hashOf(text), callsignKey(callsignOf(text))};
}

Bytes packed(const ControlFrame& frame) {
    Bytes out(controlContentBytes(frame.body));
    packControl(frame, out);
    return out;
}

// Whether a frame survives pack, parse and pack unchanged.
bool roundTrips(const ControlFrame& frame) {
    const Bytes first = packed(frame);
    const std::optional<ControlFrame> parsed = parseControl(first);
    return parsed && packed(*parsed) == first && parsed->seq == frame.seq &&
           parsed->from == frame.from && parsed->to == frame.to &&
           parsed->body.index() == frame.body.index();
}

ControlFrame connectFrom(const char* caller, const char* answerer) {
    Connect connect{};
    connect.caller = callsignOf(caller);
    connect.waveform_mask = 0x0A;  // DPSK and spread, as robustWaveformMask()
    connect.forced_rung = kNoRung;
    connect.forced_codewords = 0;
    connect.deaf_after_ms = 450;
    ControlFrame frame{};
    frame.seq = 0x0102;
    frame.from = hashOf(caller);
    frame.to = hashOf(answerer);
    frame.body = connect;
    return frame;
}

Bytes sealed(const ControlFrame& frame, std::uint32_t key) {
    const Bytes content = packed(frame);
    Bytes block(content.size() + kCrcBytes);
    sealInfoBlock(content, key, block);
    return block;
}

Bytes hex(const char* text) {
    Bytes out;
    for (const char* p = text; p[0] != '\0' && p[1] != '\0'; p += 2) {
        const auto nibble = [](char c) {
            return static_cast<std::uint8_t>(c <= '9' ? c - '0' : c - 'a' + 10);
        };
        out.push_back(static_cast<std::uint8_t>((nibble(p[0]) << 4) | nibble(p[1])));
    }
    return out;
}

ControlFrame shortFrame(FrameBody body) {
    ControlFrame frame{};
    frame.seq = 0xFFFF;
    frame.from = hashOf("VE2ABC");
    frame.to = kEveryStation;
    frame.body = body;
    return frame;
}

// A descriptor: its receiver knows the header, seq 0 included.
ControlFrame descriptorFrame(const Descriptor& descriptor) {
    ControlFrame frame = shortFrame(descriptor);
    frame.seq = 0;
    frame.to = hashOf("W1AW");
    return frame;
}

// Whether a sealed Connect, its content changed at `at` to `value` and sealed again with the right
// key, still passes the CRC but fails first contact: the parse checks run, not only the CRC.
bool resealedRefused(std::size_t at, std::uint8_t value) {
    const ControlFrame call = connectFrom("VE2ABC", "W1AW");
    Bytes content = packed(call);
    content[at] = value;
    const CalledStation w1aw = stationOf("W1AW");
    const std::uint32_t key = callPairKey(call.from, call.to, w1aw.key);
    Bytes block(content.size() + kCrcBytes);
    sealInfoBlock(content, key, block);
    return infoBlockAccepts(block, &key) && !firstContactAccepts(block, &w1aw);
}

}  // namespace

ULTRA_TEST(callsignsPackAsPinned) {
    std::array<std::uint8_t, kCallsignBytes> out{};
    packCallsign(callsignOf("K1ABC-10"), out);
    CHECK(Bytes(out.begin(), out.end()) == hex("2dc0420c000000002800"));
    packCallsign(callsignOf("VE2ABC/MM12-15"), out);
    CHECK(Bytes(out.begin(), out.end()) == hex("58574108394d35c77c00"));
    CHECK(unpackCallsign(out) == makeCallsign("VE2ABC/MM12-15"));
}

ULTRA_TEST(malformedCallsignBytesAreRefused) {
    const Bytes good = hex("2dc0420c000000002800");  // K1ABC-10
    const auto refused = [](Bytes bytes) {
        return !unpackCallsign(std::span<const std::uint8_t, kCallsignBytes>(bytes.data(), 10));
    };
    Bytes gap = good;  // a character after the padding: K1ABC, pad, then 'A'
    gap[4] = 0x00;
    gap[5] = 0x01;
    CHECK(refused(gap));
    Bytes code38 = good;  // first character code 38
    code38[0] = static_cast<std::uint8_t>((38 << 2) | (code38[0] & 0x03));
    CHECK(refused(code38));
    Bytes trailing = good;  // a bit after the SSID
    trailing[9] = 0x01;
    CHECK(refused(trailing));
    CHECK(refused(hex("05300000000000000000")));  // "AS": two characters
}

ULTRA_TEST(aConnectMatchesThePinnedBytes) {
    const ControlFrame frame = connectFrom("VE2ABC", "W1AW");
    CHECK(packed(frame) ==
          hex("000102b4dc2ceffaa8585741083000000000000a00002d00000000000000000000000000"));
    CHECK(sealed(frame, controlKey(frame, stationOf("W1AW").key)) ==
          hex("53c3bc389d6ca30e75db01cd339102ffef9d69c16606ce3c69db9774a288344bc2cf1a1e9ec04cc4"));
}

ULTRA_TEST(everyKindRoundTrips) {
    CHECK(roundTrips(connectFrom("K1ABC-10", "VE2ABC/MM12")));
    ConnectAck ack{};
    ack.answerer = callsignOf("VE2ABC");
    ack.rung = RungCode{31};
    ack.codewords = 255;
    ack.selection_snr_db = 12.25F;
    ack.channel = ChannelVerdict::FastFading;
    ack.deaf_after_ms = 2550;
    ControlFrame frame = shortFrame(ack);
    CHECK(roundTrips(frame));
    frame.body = Ident{callsignOf("VE2ABC"), std::nullopt};
    CHECK(roundTrips(frame));
    CHECK(roundTrips(shortFrame(ConnectNak{RefusalReason::NotListening})));
    CHECK(roundTrips(shortFrame(ModeChange{RungCode{5}, 2, -20.0F, ModeChangeReason::Operator})));
    CHECK(roundTrips(shortFrame(Disconnect{})));
    CHECK(roundTrips(shortFrame(TurnOver{})));
    CHECK(roundTrips(shortFrame(TurnRequest{})));
    CHECK(roundTrips(shortFrame(FileCancel{})));
    CHECK(roundTrips(descriptorFrame(Descriptor{16, 3, RungCode{12}, true, 8191, 3})));
    CHECK(roundTrips(descriptorFrame(Descriptor{1, 1, RungCode{1}, false, 0, 0})));
}

ULTRA_TEST(fieldsKeepTheirValues) {
    const auto parsed =
        parseControl(packed(descriptorFrame(Descriptor{7, 2, RungCode{9}, true, 5000, 2})));
    const Descriptor* d = parsed ? std::get_if<Descriptor>(&parsed->body) : nullptr;
    CHECK(d != nullptr && d->frames == 7 && d->codewords == 2 && d->rung == RungCode{9} &&
          d->full_anchor && d->window_base == 5000 && d->move_epoch == 2);
    // The SNR scale: quarter-dB steps, a value beyond it sent as its end.
    const auto snr_after = [](float db) {
        const auto f = parseControl(
            packed(shortFrame(ModeChange{RungCode{1}, 1, db, ModeChangeReason::ChannelImproved})));
        const ModeChange* m = f ? std::get_if<ModeChange>(&f->body) : nullptr;
        return m != nullptr ? m->snr_db : -999.0F;
    };
    CHECK(snr_after(7.3F) == 7.25F);
    CHECK(snr_after(-35.0F) == kMinFrameSnrDb);
    CHECK(snr_after(60.0F) == kMaxFrameSnrDb);
    // deaf-after rounds up to 10 ms.
    ControlFrame call = connectFrom("VE2ABC", "W1AW");
    std::get<Connect>(call.body).deaf_after_ms = 451;
    const auto back = parseControl(packed(call));
    CHECK(back && std::get<Connect>(back->body).deaf_after_ms == 460);
    // Every waveform's bit passes; bit 0 names none and is refused, as in a ShortConnect.
    constexpr std::uint8_t kAllWaveforms = 0x0E;
    std::get<Connect>(call.body).waveform_mask = kAllWaveforms;
    const auto every = parseControl(packed(call));
    CHECK(every && std::get<Connect>(every->body).waveform_mask == kAllWaveforms);
    CHECK(!validWaveformMask(kAllWaveforms | 1U));
}

ULTRA_TEST(outOfRangeFieldsAreRefused) {
    const auto refused_with = [](const ControlFrame& frame, std::size_t at, std::uint8_t value) {
        Bytes bytes = packed(frame);
        bytes[at] = value;
        return !parseControl(bytes);
    };
    const ControlFrame call = connectFrom("VE2ABC", "W1AW");
    const ControlFrame desc = descriptorFrame(Descriptor{4, 1, RungCode{3}, false, 0, 0});
    CHECK(refused_with(call, 0, 12));     // no kind 12
    CHECK(refused_with(call, 19, 0x10));  // waveform mask bit 4: no such waveform
    CHECK(refused_with(call, 19, 0x0B));  // waveform mask bit 0: reserved
    CHECK(refused_with(call, 20, 32));    // rung 32
    CHECK(refused_with(desc, 9, 0));      // a burst of no frames
    CHECK(refused_with(desc, 9, 17));
    CHECK(refused_with(desc, 12, 2));     // flag bit 1
    CHECK(refused_with(desc, 13, 0x80));  // window bit 15
    CHECK(refused_with(shortFrame(ConnectNak{RefusalReason::Busy}), 9, 3));
    CHECK(refused_with(shortFrame(ModeChange{RungCode{1}, 1, 0.0F, ModeChangeReason::Operator}), 12,
                       3));
    // Every unused byte, of a short and of a long frame.
    bool all_refused = true;
    for (std::size_t at = 15; at < kShortContentBytes; ++at)
        all_refused = all_refused && refused_with(desc, at, 1);
    for (std::size_t at = 25; at < kLongContentBytes; ++at)  // 25: the callsign item's one bit
        all_refused = all_refused && refused_with(call, at, 2);
    CHECK(all_refused);
}

ULTRA_TEST(framesThatContradictThemselvesAreRefused) {
    const Bytes call = packed(connectFrom("VE2ABC", "W1AW"));
    CHECK(!parseControl(std::span<const std::uint8_t>(call).first(kShortContentBytes)));
    Bytes short_kind = packed(shortFrame(Disconnect{}));
    short_kind.resize(kLongContentBytes, 0);
    CHECK(!parseControl(short_kind));  // a short kind in a long frame
    Bytes stranger = call;             // the callsign is not the sender's
    stranger[5] ^= 1;
    CHECK(!parseControl(stranger));
    ControlFrame from_nobody = shortFrame(Disconnect{});
    from_nobody.from = kNoStation;
    CHECK(!parseControl(packed(from_nobody)));
    ControlFrame to_nobody = shortFrame(Disconnect{});
    to_nobody.to = kNoStation;
    CHECK(!parseControl(packed(to_nobody)));
}

ULTRA_TEST(firstContactAcceptsOnlyACallToThisStation) {
    const CalledStation b = stationOf("W1AW");
    const CalledStation c = stationOf("K1ABC");
    const ControlFrame call = connectFrom("VE2ABC", "W1AW");
    const Bytes block = sealed(call, callPairKey(call.from, b.me, b.key));
    CHECK(firstContactAccepts(block, &b));
    CHECK(!firstContactAccepts(block, &c));  // a call to another station
    // Sealed with any other key: the reverse direction, another pair, another callee, unbound.
    CHECK(!firstContactAccepts(sealed(call, callPairKey(b.me, call.from, b.key)), &b));
    CHECK(!firstContactAccepts(sealed(call, callPairKey(c.me, b.me, b.key)), &b));
    CHECK(!firstContactAccepts(sealed(call, callPairKey(call.from, b.me, c.key)), &b));
    CHECK(!firstContactAccepts(sealed(call, pairKey(call.from, b.me)), &b));
    // A sender that is not the callsign's, sealed consistently with that claimed sender.
    ControlFrame forged = call;
    forged.from = c.me;
    CHECK(!firstContactAccepts(sealed(forged, callPairKey(c.me, b.me, b.key)), &b));
    // Sealed for this station, but its header names another.
    ControlFrame misaddressed = call;
    misaddressed.to = c.me;
    CHECK(!firstContactAccepts(sealed(misaddressed, callPairKey(call.from, b.me, b.key)), &b));
    // A long frame that is not a Connect.
    ControlFrame ident = call;
    ident.body = Ident{callsignOf("VE2ABC"), callsignOf("W1AW")};
    CHECK(!firstContactAccepts(sealed(ident, callPairKey(call.from, b.me, b.key)), &b));
    // A short block.
    CHECK(!firstContactAccepts(
        sealed(shortFrame(Disconnect{}), callPairKey(call.from, b.me, b.key)), &b));
}

// N15TJZU's callsign hashes to W1AW's 24 bits: a call to W1AW names a twin's hash too, and only the
// key bound to the called callsign tells them apart.
ULTRA_TEST(aCallToAStationIsRefusedByItsHashTwin) {
    const CalledStation w1aw = stationOf("W1AW");
    const CalledStation twin = stationOf("N15TJZU");
    CHECK(twin.me == w1aw.me && twin.me.value == 0xEFFAA8U);
    CHECK(twin.key != w1aw.key);
    const ControlFrame call = connectFrom("VE2ABC", "W1AW");
    const Bytes block = sealed(call, callPairKey(call.from, w1aw.me, w1aw.key));
    CHECK(firstContactAccepts(block, &w1aw));
    CHECK(!firstContactAccepts(block, &twin));
}

ULTRA_TEST(firstContactRefusesEverySingleBitError) {
    const CalledStation b = stationOf("W1AW");
    const ControlFrame call = connectFrom("VE2ABC", "W1AW");
    const Bytes block = sealed(call, callPairKey(call.from, b.me, b.key));
    bool all_refused = true;
    for (std::size_t bit = 0; bit < block.size() * 8; ++bit) {
        Bytes damaged = block;
        damaged[bit / 8] ^= static_cast<std::uint8_t>(0x80U >> (bit % 8));
        all_refused = all_refused && !firstContactAccepts(damaged, &b);
    }
    CHECK(all_refused);
}

ULTRA_TEST(aDescriptorHasTheKnownHeader) {
    // From Codex's review; the bytes agree with the independent Python implementation.
    const ControlFrame d = descriptorFrame(Descriptor{7, 2, RungCode{9}, true, 5000, 2});
    Bytes bytes = packed(d);
    CHECK(bytes == hex("090000b4dc2ceffaa807020901538800"));
    CHECK(parseControl(bytes).has_value());
    CHECK(sealed(d, pairKey(d.from, d.to)) == hex("5ac2be389d6ca30e75e50e8d574b70e93c011974"));
    bytes[2] = 1;  // seq 1
    CHECK(!parseControl(bytes));
    bytes[2] = 0;
    bytes[1] = 1;  // seq 256
    CHECK(!parseControl(bytes));
}

ULTRA_TEST(firstContactRunsEveryParseCheck) {
    // Each change resealed with the right key: the CRC passes, the parse refuses.
    CHECK(resealedRefused(26, 1));     // an unused byte
    CHECK(resealedRefused(19, 0x10));  // waveform mask bit 4: no such waveform
    CHECK(resealedRefused(20, 32));    // rung 32
    CHECK(resealedRefused(18, 0x01));  // a callsign trailing bit
    CHECK(resealedRefused(9, 0x00));   // another callsign: not the sender's
}

ULTRA_TEST(everyKindByteAndSizeIsDispatchedSafely) {
    // Every kind byte on both sizes: only a kind of that size parses, and whatever parses packs
    // back to the same bytes.
    bool consistent = true;
    for (const std::size_t size : {kShortContentBytes, kLongContentBytes}) {
        Bytes bytes = size == kLongContentBytes ? packed(connectFrom("VE2ABC", "W1AW"))
                                                : packed(shortFrame(Disconnect{}));
        for (unsigned kind = 0; kind < 256; ++kind) {
            bytes[0] = static_cast<std::uint8_t>(kind);
            const std::optional<ControlFrame> frame = parseControl(bytes);
            if (!frame) continue;
            consistent =
                consistent && controlContentBytes(frame->body) == size && packed(*frame) == bytes;
        }
    }
    CHECK(consistent);
    for (const std::size_t size : {0U, 15U, 17U, 35U, 37U})
        CHECK(!parseControl(Bytes(size, 0)));
    const CalledStation b = stationOf("W1AW");
    for (const std::size_t size : {39U, 41U})
        CHECK(!firstContactAccepts(Bytes(size, 0), &b));
}

ULTRA_TEST(moreFieldsAreRefused) {
    ControlFrame broadcast = shortFrame(Disconnect{});
    broadcast.from = kEveryStation;
    CHECK(!parseControl(packed(broadcast)));
    ConnectAck ack{};
    ack.answerer = callsignOf("VE2ABC");
    ack.channel = ChannelVerdict::Flat;
    Bytes bytes = packed(shortFrame(ack));
    bytes[22] = 4;  // channel verdict 4
    CHECK(!parseControl(bytes));
    const ControlFrame ident =
        shortFrame(Ident{callsignOf("W1AW"), std::nullopt});  // not the sender's
    CHECK(!parseControl(packed(ident)));
    ack.answerer = callsignOf("W1AW");
    CHECK(!parseControl(packed(shortFrame(ack))));
}

// "VE2ABC TO W1AW": the peer's callsign (the addressee's) in bytes 19-28, or zero if unheard.
ULTRA_TEST(anIdentNamesBothEnds) {
    ControlFrame frame = shortFrame(Ident{callsignOf("VE2ABC"), callsignOf("W1AW")});
    frame.to = hashOf("W1AW");
    CHECK(roundTrips(frame));
    const Bytes bytes = packed(frame);
    std::array<std::uint8_t, kCallsignBytes> w1aw{};
    packCallsign(callsignOf("W1AW"), w1aw);
    CHECK(std::equal(w1aw.begin(), w1aw.end(), bytes.begin() + 19));
    frame.body = Ident{callsignOf("VE2ABC"), callsignOf("K1ABC")};  // not the addressee
    CHECK(!parseControl(packed(frame)));
    frame.body = Ident{callsignOf("VE2ABC"), callsignOf("VE2ABC")};  // itself
    frame.to = hashOf("VE2ABC");
    CHECK(!parseControl(packed(frame)));
    frame.body = Ident{callsignOf("VE2ABC"), std::nullopt};
    frame.to = hashOf("W1AW");
    CHECK(roundTrips(frame));
    const Bytes unnamed = packed(frame);
    CHECK(std::all_of(unnamed.begin() + 19, unnamed.end(), [](std::uint8_t b) { return b == 0; }));
    Bytes malformed = unnamed;
    malformed[30] = 1;  // past the callsign fields
    CHECK(!parseControl(malformed));
}

// An Ident is sealed under the public key, every other control frame under its call's.
ULTRA_TEST(onlyAnIdentIsSealedUnderThePublicKey) {
    ControlFrame frame = shortFrame(Ident{callsignOf("VE2ABC"), callsignOf("W1AW")});
    frame.to = hashOf("W1AW");
    const std::uint32_t callee = stationOf("W1AW").key;
    CHECK(controlKey(frame, callee) == publicKey());
    frame.body = Disconnect{};
    CHECK(controlKey(frame, callee) == callPairKey(frame.from, frame.to, callee));
}

}  // namespace ultra::wire
