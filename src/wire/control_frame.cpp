#include "wire/control_frame.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>
#include <variant>

#include "base/rung.hpp"
#include "wire/byte_cursor.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr unsigned kEpochShift = kWindowBaseBits;  // the move epoch above the window base
constexpr std::uint8_t kMaxEpoch = kEpochs - 1;

using detail::Reader;
using detail::Writer;

std::uint8_t snrByte(float db) {
    assert(!std::isnan(db));
    const float clamped = std::clamp(db, kMinFrameSnrDb, kMaxFrameSnrDb);
    return static_cast<std::uint8_t>(std::lround((clamped - kMinFrameSnrDb) * 4.0F));
}

float snrDb(std::uint8_t value) {
    return static_cast<float>(value) / 4.0F + kMinFrameSnrDb;
}

std::uint8_t deafByte(std::uint16_t ms) {
    assert(ms <= kMaxDeafMs);
    return static_cast<std::uint8_t>((ms + kDeafTickMs - 1) / kDeafTickMs);
}

std::uint16_t deafMs(std::uint8_t value) {
    return static_cast<std::uint16_t>(value * kDeafTickMs);
}

std::uint8_t rungByte(RungCode rung) {
    assert(rung.value <= kMaxRungCode);
    return rung.value;
}

// The full and short calls share their field encodings, including deaf time.
void packRequest(const auto& f, Writer& w) {
    assert(validWaveformMask(f.waveform_mask));
    w.byte(f.waveform_mask);
    w.byte(rungByte(f.forced_rung));
    w.byte(f.forced_codewords);
    w.byte(deafByte(f.deaf_after_ms));
}

// A chirp request's bit, the top of a byte whose field takes fewer bits (wire.md, Chirp length
// requests): version 2 refused it set.
constexpr std::uint8_t kShortBit = 0x80;

std::uint8_t shortBit(bool named_short) {
    return named_short ? kShortBit : std::uint8_t{0};
}

void packAnswer(const auto& f, Writer& w, std::uint8_t rung_flags = 0) {
    w.byte(static_cast<std::uint8_t>(rungByte(f.rung) | rung_flags));
    w.byte(f.codewords);
    w.byte(snrByte(f.selection_snr_db));
    w.byte(static_cast<std::uint8_t>(f.channel));
    w.byte(deafByte(f.deaf_after_ms));
}

void packFields(const Connect& f, Writer& w) {
    w.callsign(f.caller);
    packRequest(f, w);
    w.u16(f.payload_bytes);
    w.streamStart(f.callsign_item, f.continued);
}

void packFields(const ConnectAck& f, Writer& w) {
    w.callsign(f.answerer);
    packAnswer(f, w);
    w.u24(f.continue_at);
}

void packFields(const ShortConnect& f, Writer& w) {
    packRequest(f, w);
    w.byte(static_cast<std::uint8_t>(static_cast<std::uint8_t>(f.answer_code) |
                                     shortBit(f.reply_short)));
    w.u16(f.payload_bytes);
}

void packFields(const ShortConnectAck& f, Writer& w) {
    packAnswer(f, w, shortBit(f.data_short));
}

void packFields(const Ident& f, Writer& w) {
    w.callsign(f.station);
    if (f.peer) w.callsign(*f.peer);  // none named: the field stays zero
}

void packFields(const ConnectNak& f, Writer& w) {
    w.byte(static_cast<std::uint8_t>(f.reason));
}

void packFields(const ModeChange& f, Writer& w) {
    w.byte(rungByte(f.rung));
    w.byte(f.codewords);
    w.byte(snrByte(f.snr_db));
    w.byte(static_cast<std::uint8_t>(f.reason));
}

void packFields(const Descriptor& f, Writer& w) {
    assert(f.frames >= 1 && f.frames <= kMaxDescriptorFrames);
    assert(f.window_base <= kWindowBaseMask && f.move_epoch <= kMaxEpoch);
    w.byte(f.frames);
    w.byte(f.codewords);
    w.byte(rungByte(f.rung));
    w.byte(f.full_anchor ? 1 : 0);
    w.u16(static_cast<std::uint16_t>(f.window_base | (f.move_epoch << kEpochShift)));
}

void packFields(const CallBurst& f, Writer& w) {
    w.byte(f.frames);
    w.byte(rungByte(f.rung));
    w.byte(deafByte(f.deaf_after_ms));
    w.u16(f.payload_bytes);
}

void packFields(const TurnOver& f, Writer& w) {
    w.byte(static_cast<std::uint8_t>(f.word));
    w.u16(f.turn);
    w.byte(f.attempt);
    w.byte(rungByte(f.rung));
    w.byte(deafByte(f.deaf_after_ms));
}

// Disconnect, TurnRequest, FileCancel: no fields.
template <typename Empty>
void packFields(const Empty& /*fields*/, Writer& /*w*/) {
    static_assert(std::is_empty_v<Empty>);
}

std::optional<RungCode> rungOf(std::uint8_t value) {
    if (value > kMaxRungCode) return std::nullopt;
    return RungCode{value};
}

std::optional<RungCode> readRung(Reader& r) {
    return rungOf(r.byte());
}

template <typename Enum>
std::optional<Enum> readEnum(Reader& r, Enum last) {
    const std::uint8_t value = r.byte();
    if (value > static_cast<std::uint8_t>(last)) return std::nullopt;
    return static_cast<Enum>(value);
}

bool readRequest(Reader& r, auto& f) {
    f.waveform_mask = r.byte();
    const auto rung = readRung(r);
    f.forced_codewords = r.byte();
    f.deaf_after_ms = deafMs(r.byte());
    if (!rung || !validWaveformMask(f.waveform_mask)) return false;
    f.forced_rung = *rung;
    return true;
}

// `named_short`: the short answer's, the rung byte's top bit (the rung takes five: bits 5 and 6
// stay refused); the long answer has none.
bool readAnswer(Reader& r, auto& f, bool* named_short = nullptr) {
    std::uint8_t rung_byte = r.byte();
    if (named_short != nullptr) {
        *named_short = (rung_byte & kShortBit) != 0;
        rung_byte = static_cast<std::uint8_t>(rung_byte & ~kShortBit);
    }
    const auto rung = rungOf(rung_byte);
    f.codewords = r.byte();
    f.selection_snr_db = snrDb(r.byte());
    const auto channel = readEnum(r, ChannelVerdict::FastFading);
    f.deaf_after_ms = deafMs(r.byte());
    if (!rung || !channel) return false;
    f.rung = *rung;
    f.channel = *channel;
    return true;
}

std::optional<FrameBody> parseConnect(Reader& r) {
    const auto caller = r.callsign();
    Connect f{};
    if (!caller || !readRequest(r, f)) return std::nullopt;
    f.caller = *caller;
    f.payload_bytes = r.u16();
    if (!r.streamStart(f.callsign_item, f.continued)) return std::nullopt;
    return f;
}

std::optional<FrameBody> parseConnectAck(Reader& r) {
    const auto answerer = r.callsign();
    ConnectAck f{};
    if (!answerer || !readAnswer(r, f)) return std::nullopt;
    f.answerer = *answerer;
    f.continue_at = r.u24();
    return f;
}

std::optional<FrameBody> parseShortConnect(Reader& r) {
    ShortConnect f{0, kNoRung, 0, 0, ControlCode::Bits224};
    if (!readRequest(r, f)) return std::nullopt;
    const std::uint8_t code = r.byte();
    f.reply_short = (code & kShortBit) != 0;
    f.answer_code = static_cast<ControlCode>(code & ~kShortBit);
    f.payload_bytes = r.u16();
    return f;
}

std::optional<FrameBody> parseShortConnectAck(Reader& r) {
    ShortConnectAck f{};
    if (!readAnswer(r, f, &f.data_short)) return std::nullopt;
    return f;
}

std::optional<FrameBody> parseIdent(Reader& r) {
    const std::optional<Callsign> station = r.callsign();
    if (!station) return std::nullopt;
    if (r.restIsZero()) return Ident{*station, std::nullopt};  // no peer named
    const std::optional<Callsign> peer = r.callsign();
    return peer ? std::optional<FrameBody>{Ident{*station, peer}} : std::nullopt;
}

std::optional<FrameBody> parseConnectNak(Reader& r) {
    const std::optional<RefusalReason> reason = readEnum(r, RefusalReason::NotListening);
    if (!reason) return std::nullopt;
    return ConnectNak{*reason};
}

std::optional<FrameBody> parseModeChange(Reader& r) {
    ModeChange f{};
    const std::optional<RungCode> rung = readRung(r);
    f.codewords = r.byte();
    f.snr_db = snrDb(r.byte());
    const std::optional<ModeChangeReason> reason = readEnum(r, ModeChangeReason::Operator);
    if (!rung || !reason) return std::nullopt;
    f.rung = *rung;
    f.reason = *reason;
    return f;
}

std::optional<FrameBody> parseDescriptor(Reader& r) {
    Descriptor f{};
    f.frames = r.byte();
    f.codewords = r.byte();
    const std::optional<RungCode> rung = readRung(r);
    const std::uint8_t flags = r.byte();
    const std::uint16_t window = r.u16();
    if (!rung || f.frames < 1 || f.frames > kMaxDescriptorFrames || flags > 1 ||
        (window >> kEpochShift) > kMaxEpoch)
        return std::nullopt;
    f.rung = *rung;
    f.full_anchor = flags == 1;
    f.window_base = window & kWindowBaseMask;
    f.move_epoch = static_cast<std::uint8_t>(window >> kEpochShift);
    return f;
}

std::optional<FrameBody> parseCallBurst(Reader& r) {
    CallBurst f{};
    f.frames = r.byte();
    const std::optional<RungCode> rung = readRung(r);
    f.deaf_after_ms = deafMs(r.byte());
    f.payload_bytes = r.u16();
    if (!rung) return std::nullopt;
    f.rung = *rung;
    return f;
}

std::optional<FrameBody> parseTurnOver(Reader& r) {
    const auto word = readEnum(r, TurnWord::Empty);
    const std::uint16_t turn = r.u16();
    const std::uint8_t attempt = r.byte();
    const auto rung = readRung(r);
    if (!word || !rung) return std::nullopt;
    return TurnOver{*word, turn, attempt, *rung, deafMs(r.byte())};
}

std::optional<FrameBody> parseFields(std::size_t kind, Reader& r) {
    switch (kind) {
        case 0:
            return parseConnect(r);
        case 1:
            return parseConnectAck(r);
        case 2:
            return parseIdent(r);
        case 3:
            return parseConnectNak(r);
        case 4:
            return parseModeChange(r);
        case 5:
            return FrameBody{Disconnect{}};
        case 6:
            return parseTurnOver(r);
        case 7:
            return FrameBody{TurnRequest{}};
        case 8:
            return FrameBody{FileCancel{}};
        case 9:
            return parseDescriptor(r);
        case 10:
            return parseShortConnect(r);
        case 11:
            return parseShortConnectAck(r);
        case 12:
            return parseCallBurst(r);
        default:
            return std::nullopt;
    }
}

// The callsign a long frame carries: its sender's.
const Callsign* senderCallsign(const FrameBody& body) {
    if (const auto* f = std::get_if<Connect>(&body)) return &f->caller;
    if (const auto* f = std::get_if<ConnectAck>(&body)) return &f->answerer;
    if (const auto* f = std::get_if<Ident>(&body)) return &f->station;
    return nullptr;
}

static_assert(std::variant_size_v<FrameBody> == 13, "parseFields reads every kind");

// Connect, ConnectAck and Ident, the long kinds, are the first three.
constexpr std::uint8_t kLastLongKind = 2;
static_assert(std::is_same_v<std::variant_alternative_t<kLastLongKind, FrameBody>, Ident>);

}  // namespace

std::size_t controlContentBytes(const FrameBody& body) {
    return body.index() <= kLastLongKind ? kLongContentBytes : kShortContentBytes;
}

void packControl(const ControlFrame& frame, std::span<std::uint8_t> out) {
    assert(out.size() == controlContentBytes(frame.body));
    assert(validCallFrame(frame));
    // A descriptor's header is known to its receiver, seq 0 included (docs/design/wire.md).
    assert(!std::holds_alternative<Descriptor>(frame.body) || frame.seq == 0);
    std::fill(out.begin(), out.end(), std::uint8_t{0});
    Writer w(out);
    w.byte(static_cast<std::uint8_t>(frame.body.index()));
    w.u16(frame.seq);
    w.station(frame.from);
    w.station(frame.to);
    std::visit([&w](const auto& fields) { packFields(fields, w); }, frame.body);
}

std::optional<ControlFrame> parseControl(std::span<const std::uint8_t> in) {
    if (in.size() != kShortContentBytes && in.size() != kLongContentBytes) return std::nullopt;
    Reader r(in);
    const std::uint8_t kind = r.byte();
    ControlFrame frame{};
    frame.seq = r.u16();
    frame.from = r.station();
    frame.to = r.station();
    // The size must be the kind's before its fields are read: a long kind reads 36 bytes.
    const bool long_kind = kind <= kLastLongKind;
    if (in.size() != (long_kind ? kLongContentBytes : kShortContentBytes)) return std::nullopt;
    std::optional<FrameBody> body = parseFields(kind, r);
    if (!body || !r.restIsZero()) return std::nullopt;
    if (std::holds_alternative<Descriptor>(*body) && frame.seq != 0) return std::nullopt;
    if (frame.from == kNoStation || frame.from == kEveryStation || frame.to == kNoStation)
        return std::nullopt;
    const Callsign* callsign = senderCallsign(*body);
    if (callsign != nullptr && hashCallsign(*callsign) != frame.from) return std::nullopt;
    // An Ident's peer, if named, must be the addressee, a distinct station.
    if (const auto* ident = std::get_if<Ident>(&*body);
        ident != nullptr && ident->peer &&
        (hashCallsign(*ident->peer) != frame.to || frame.to == frame.from))
        return std::nullopt;
    frame.body = *body;
    if (!validCallFrame(frame)) return std::nullopt;
    return frame;
}

std::uint32_t controlKey(const ControlFrame& frame, std::uint32_t callee_key) {
    return std::holds_alternative<Ident>(frame.body)
               ? publicKey()
               : callPairKey(frame.from, frame.to, callee_key);
}

std::optional<ControlFrame> openControl(std::span<const std::uint8_t> info) {
    if (info.size() != kShortBlockBytes && info.size() != kLongBlockBytes) return std::nullopt;
    std::array<std::uint8_t, kLongContentBytes> buffer{};
    const auto content = std::span(buffer).first(contentBytes(info.size()));
    openInfoBlock(info, content);
    return parseControl(content);
}

}  // namespace ultra::wire
