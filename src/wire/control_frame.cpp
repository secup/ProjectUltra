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
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

constexpr std::size_t kFieldsAt = 9;
constexpr std::uint8_t kMaxDescriptorFrames = 16;
constexpr unsigned kEpochShift = kWindowBaseBits;  // the move epoch above the window base
constexpr std::uint8_t kMaxEpoch = kEpochs - 1;

class Writer {
   public:
    explicit Writer(std::span<std::uint8_t> out) : out_(out) {}
    void byte(std::uint8_t value) { out_[at_++] = value; }
    void u16(std::uint16_t value) {
        byte(static_cast<std::uint8_t>(value >> 8));
        byte(static_cast<std::uint8_t>(value));
    }
    void station(StationHash hash) {
        byte(static_cast<std::uint8_t>(hash.value >> 16));
        u16(static_cast<std::uint16_t>(hash.value));
    }
    void callsign(const Callsign& callsign) {
        packCallsign(callsign, out_.subspan(at_).first<kCallsignBytes>());
        at_ += kCallsignBytes;
    }

   private:
    std::span<std::uint8_t> out_;
    std::size_t at_ = 0;
};

class Reader {
   public:
    explicit Reader(std::span<const std::uint8_t> in) : in_(in) {}
    std::uint8_t byte() { return in_[at_++]; }
    std::uint16_t u16() {
        const auto high = static_cast<std::uint16_t>(byte() << 8);
        return static_cast<std::uint16_t>(high | byte());
    }
    StationHash station() {
        const std::uint32_t high = std::uint32_t{byte()} << 16;
        return {high | u16()};
    }
    std::optional<Callsign> callsign() {
        const auto field = in_.subspan(at_).first<kCallsignBytes>();
        at_ += kCallsignBytes;
        return unpackCallsign(field);
    }
    // Whether every byte after the fields read is zero.
    bool restIsZero() const {
        return std::all_of(in_.begin() + static_cast<std::ptrdiff_t>(at_), in_.end(),
                           [](std::uint8_t b) { return b == 0; });
    }

   private:
    std::span<const std::uint8_t> in_;
    std::size_t at_ = 0;
};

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

void packAnswer(const auto& f, Writer& w) {
    w.byte(rungByte(f.rung));
    w.byte(f.codewords);
    w.byte(snrByte(f.selection_snr_db));
    w.byte(static_cast<std::uint8_t>(f.channel));
    w.byte(deafByte(f.deaf_after_ms));
}

void packFields(const Connect& f, Writer& w) {
    w.callsign(f.caller);
    packRequest(f, w);
}

void packFields(const ConnectAck& f, Writer& w) {
    w.callsign(f.answerer);
    packAnswer(f, w);
}

void packFields(const ShortConnect& f, Writer& w) {
    packRequest(f, w);
    w.byte(static_cast<std::uint8_t>(f.answer_code));
}

void packFields(const ShortConnectAck& f, Writer& w) {
    packAnswer(f, w);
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

// Disconnect, TurnOver, TurnRequest, FileCancel: no fields.
template <typename Empty>
void packFields(const Empty& /*fields*/, Writer& /*w*/) {
    static_assert(std::is_empty_v<Empty>);
}

std::optional<RungCode> readRung(Reader& r) {
    const std::uint8_t value = r.byte();
    if (value > kMaxRungCode) return std::nullopt;
    return RungCode{value};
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

bool readAnswer(Reader& r, auto& f) {
    const auto rung = readRung(r);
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
    return f;
}

std::optional<FrameBody> parseConnectAck(Reader& r) {
    const auto answerer = r.callsign();
    ConnectAck f{};
    if (!answerer || !readAnswer(r, f)) return std::nullopt;
    f.answerer = *answerer;
    return f;
}

std::optional<FrameBody> parseShortConnect(Reader& r) {
    ShortConnect f;  // readRequest supplies the common fields, the next byte supplies the code.
    if (!readRequest(r, f)) return std::nullopt;
    f.answer_code = static_cast<ControlCode>(r.byte());
    return f;
}

std::optional<FrameBody> parseShortConnectAck(Reader& r) {
    ShortConnectAck f{};
    if (!readAnswer(r, f)) return std::nullopt;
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
            return FrameBody{TurnOver{}};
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

static_assert(std::variant_size_v<FrameBody> == 12, "parseFields reads every kind");

// Connect, ConnectAck and Ident, the long kinds, are the first three.
constexpr std::uint8_t kLastLongKind = 2;
static_assert(std::is_same_v<std::variant_alternative_t<kLastLongKind, FrameBody>, Ident>);

}  // namespace

bool validShortCall(const ControlFrame& frame) {
    const auto unicast = [](StationHash id) {
        return id != kNoStation && id.value < kEveryStation.value;
    };
    if (!unicast(frame.from) || !unicast(frame.to) || frame.from == frame.to) return false;
    if (const auto* f = std::get_if<ShortConnect>(&frame.body)) {
        return validWaveformMask(f->waveform_mask) && f->forced_rung.value <= kMaxRungCode &&
               f->deaf_after_ms <= kMaxDeafMs &&
               (f->answer_code == ControlCode::Bits224 || f->answer_code == ControlCode::Bits336);
    }
    const auto* f = std::get_if<ShortConnectAck>(&frame.body);
    return f && rungOfCode(f->rung) != nullptr && !std::isnan(f->selection_snr_db) &&
           f->channel <= ChannelVerdict::FastFading && f->deaf_after_ms <= kMaxDeafMs;
}

std::size_t controlContentBytes(const FrameBody& body) {
    const bool long_frame = std::holds_alternative<Connect>(body) ||
                            std::holds_alternative<ConnectAck>(body) ||
                            std::holds_alternative<Ident>(body);
    return long_frame ? kLongContentBytes : kShortContentBytes;
}

void packControl(const ControlFrame& frame, std::span<std::uint8_t> out) {
    assert(out.size() == controlContentBytes(frame.body));
    assert(!isShortCall(frame.body) || validShortCall(frame));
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
    if (isShortCall(frame.body) && !validShortCall(frame)) return std::nullopt;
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
