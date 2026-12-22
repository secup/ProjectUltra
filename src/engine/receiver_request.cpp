// Control's requests applied on the receiver side (receiver_request.hpp): the call's acceptance
// as the receiver's expectation, a data expectation, an ACK window.

#include "engine/receiver_request.hpp"

#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "fec/codec.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/signature.hpp"

namespace ultra::engine {

sync::CfoPrior namedChirpPrior(Band band, const HeardChirp& frame, SampleTime from) {
    const SampleTime latest = from + session::CallControl::longFrameSamples(band) +
                              session::kMaxDeafAfter + session::kMaxAnswerLateness;
    const double span = std::isfinite(frame.span_hz) ? frame.span_hz : sync::kMaxChirpCfoHz;
    const double age_s = secondsFromSamples(latest - frame.start);
    return {
        .hz = frame.cfo_hz, .bound_hz = span + sync::kDialDriftHzPerS * age_s, .certified = false};
}

namespace {

// A signature's block with the awaited station pinned: its hash, the info's first 3 bytes.
rx::KnownBlock signatureKnown(wire::SignatureKind kind, wire::StationHash station) {
    const std::optional<wire::ControlCode> code = kind == wire::SignatureKind::Answer
                                                      ? std::optional(wire::ControlCode::Bits224)
                                                      : std::nullopt;
    const auto info = wire::packSignature({kind, station, 0, code});
    return {.code = tx::signatureCode(kind),
            .values = {info[0], info[1], info[2], 0},
            .mask = {0xFF, 0xFF, 0xFF, 0}};
}

// Only the caller knows frame 4. At this code no other reply can complete its exchange.
void expectShortReply(rx::Expectation& expected, const AcceptanceRequest& request,
                      wire::StationHash me) {
    if (request.kind != session::Acceptance::FromPeer || !request.short_code) return;
    const auto code = tx::shortCallCode(*request.short_code);
    if (!code) return;
    auto bits = wire::knownShortConnectAck(request.call_seq, request.peer, me, request.keys.callee);
    if (!bits) return;
    expected.known.push_back({.code = *code,
                              .values = std::move(bits->values),
                              .mask = std::move(bits->mask),
                              .scope = rx::KnownBlock::Scope::Required});
}

// The burst of a caller this station cannot name before its header: a call request to it, sealed as
// a Connect is, whose claimed sender and seq give its members' key.
rx::OfdmBurstExpectation firstBurstExpectation(RungCode cap, const AcceptanceRequest& request,
                                               const ReadingStation& station) {
    rx::OfdmBurstExpectation burst = ofdmBurstExpectation(
        station.band, cap, sync::ChirpOrder::UpDown, station.me, station.reducer);
    const wire::CalledStation called{station.me, request.keys.own};
    burst.first_contact = [called, band = station.band](
                              std::span<const std::uint8_t> info) -> std::optional<rx::FirstBurst> {
        const std::optional<wire::ControlFrame> frame = wire::openCallBurst(info, called);
        if (!frame) return std::nullopt;
        const auto& head = std::get<wire::CallBurst>(frame->body);
        if (!bandCarries(band, head.rung)) return std::nullopt;
        const fec::CodeSpec code = rx::dataShapeOf(*rungOfCode(head.rung)).code;
        const std::uint32_t data =
            wire::dataKey(wire::callPairKey(frame->from, called.me, called.key), frame->seq);
        return rx::FirstBurst{
            .from = frame->from,
            .descriptor = {.frames = head.frames,
                           .codewords =
                               static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
                           .rung = head.rung,
                           .full_anchor = true,
                           .window_base = 0,
                           .move_epoch = 0},
            .accepts = [data](std::span<const std::uint8_t> block, const fec::CodeSpec& spec) {
                return rx::isDataCode(spec) && wire::infoBlockAccepts(block, &data);
            }};
    };
    return burst;
}

}  // namespace

std::vector<fec::CodeSpec> controlCodes(std::optional<wire::ControlCode> short_code) {
    std::vector<fec::CodeSpec> codes;
    for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
        codes.push_back(tx::controlCode(tx::kControlModulation, bytes));
    if (!short_code) return codes;
    if (const auto awaited = tx::shortCallCode(*short_code)) codes.push_back(*awaited);
    return codes;
}

rx::Expectation callExpectation(const AcceptanceRequest& request, const ReadingStation& station) {
    const session::ControlCheck control(request.kind, station.me, request.peer, request.short_code,
                                        request.keys);
    const session::SignatureCheck signatures(station.me, request.signature_calls,
                                             request.answer_from);
    rx::Expectation expectation{.accepts = control, .known = {}, .read_budget = station.budget};
    expectation.short_chirp = request.short_chirp;
    expectation.controls = controlCodes(request.short_code);
    expectShortReply(expectation, request, station.me);
    if (request.first_burst)
        expectation.ofdm_burst = firstBurstExpectation(*request.first_burst, request, station);
    if (!signatures.awaitsAny()) return expectation;
    expectation.accepts = [control, signatures](std::span<const std::uint8_t> info,
                                                const fec::CodeSpec& code) {
        return signatures(info, code) || control(info, code);
    };
    if (request.signature_calls)
        expectation.known.push_back(signatureKnown(wire::SignatureKind::Call, station.me));
    if (request.answer_from != wire::kNoStation)
        expectation.known.push_back(
            signatureKnown(wire::SignatureKind::Answer, request.answer_from));
    return expectation;
}

void applyAcceptance(rx::RobustReceiver& receiver, const AcceptanceRequest& request,
                     const ReadingStation& station) {
    receiver.setExpectation(callExpectation(request, station), request.from);
    if (request.kind == session::Acceptance::FromPeer) receiver.newSession(request.from);
}

bool applyRequest(rx::RobustReceiver& receiver, rx::AckReceiver& acks,
                  const ReceiverRequest& request, const ReadingStation& station,
                  SampleTime consumed) {
    switch (request.kind) {
        case ReceiverRequest::Kind::Acceptance:
            applyAcceptance(receiver, request.acceptance, station);
            break;
        case ReceiverRequest::Kind::Expectation:
            if (request.first_burst != rx::kNoFirstBurst)
                receiver.newSession(request.from, request.first_burst);
            receiver.setExpectation(request.expectation, request.from);
            break;
        case ReceiverRequest::Kind::ShortChirp:
            receiver.nameShortChirp(request.short_chirp, request.from);
            break;
        case ReceiverRequest::Kind::AckWindow:
            if (consumed > request.window.from + rx::AckReceiver::kIdleHistory) return false;
            acks.expect(request.window);
            break;
    }
    return true;
}

}  // namespace ultra::engine
