#include "engine/data_receiver.hpp"

#include <algorithm>
#include <cassert>
#include <optional>
#include <utility>

#include "engine/closed_burst.hpp"
#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "fec/codec.hpp"
#include "link/stream_piece.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/rx_event.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

// The rung each side's controller is built at when the call starts on the other side: the side's
// rung nearest the boundary, meaningful only once the call enters it.
RungCode entryRung(Band band, bool ofdm) {
    return ofdm ? kOfdmRungCodes.front() : robustRungsOf(band).back();
}

// A step-down from the OFDM side flips the mark at each robust rung: the one just below the
// boundary rung heads its burst in the OFDM order (the boundary never heard). None at the floor.
std::optional<RungCode> sameOrderStepDown(Band band) {
    return rungBelow(band, robustRungsOf(band).back());
}

RungCode sideFirst(Band band, RungCode first, bool ofdm) {
    return isRobust(first) != ofdm ? first : entryRung(band, ofdm);
}

// The call's full rates (fullRate): the peer sends at its deaf-after, this station acks at its own.
rate::LadderRate callLadder(const session::DataSetup& setup) {
    return rate::ladderOf([setup](RungCode rung) {
        return fullRate(setup.band, rung, setup.peer_deaf_after, setup.deaf_after);
    });
}

// A valid descriptor proves its rung. Otherwise a decoded member proves the rung read.
std::optional<RungCode> provenRung(const std::vector<rx::RxEvent>& events,
                                   const std::vector<bool>& refused, RungCode read_at) {
    const auto& head = events.front();
    if (head.kind == rx::RxEventKind::DescriptorDecoded && head.descriptor)
        return head.descriptor->rung;
    for (std::size_t i = 0; i < events.size(); ++i)
        if (events[i].kind == rx::RxEventKind::FrameDecoded && !refused[i]) return read_at;
    return std::nullopt;
}

// Without proof, answer only if every possible sender rung has the same ACK shape.
const tx::AckShape* ackShapeOf(Band band, std::optional<RungCode> proven, RungCode highest) {
    return proven ? &tx::ackShapeFor(band, *proven) : unprovenAckShape(band, highest);
}

}  // namespace

DataReceiver::DataReceiver(const session::DataSetup& setup, wire::StationHash me,
                           const rate::OfdmReducer* reducer, RateSetup command,
                           std::optional<rx::ReadBudget> read_budget)
    : me_(me),
      peer_(setup.peer),
      band_(setup.band),
      payload_bytes_(setup.payload_bytes),
      // A first burst's caller may ask after its ACK with frame 3, at the declining code.
      asked_code_(setup.by_burst ? std::optional(wire::kDecliningCode) : std::nullopt),
      control_(session::Acceptance::FromPeer, me, setup.peer, asked_code_, setup.keys),
      data_key_(wire::dataKey(wire::callPairKey(setup.peer, me, setup.keys.callee), setup.seq)),
      ack_key_(wire::ackKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq)),
      timing_{.my_deaf_after = setup.deaf_after, .peer_deaf_after = setup.peer_deaf_after},
      file_(setup.callsign_item ? setup.peer : wire::kNoStation, setup.payload_bytes),
      // The sender's burst in this station's samples (heardChirpToEnd, engine.md).
      commander_(setup.first_rung,
                 [this](RungCode rung) {
                     const auto members =
                         burst_members_.value_or(streamWindow(band_, rung, payload_bytes_));
                     return heardChirpToEnd(band_, rung, members, burst_clock_ratio_, burst_chirp_);
                 }),
      side_(setup.first_rung),
      rate_(setup.band, sideFirst(setup.band, setup.first_rung, false), callLadder(setup)),
      commands_(command.commands),
      wishes_(ofdmController(reducer, command.commands ? command.policy : std::nullopt,
                             {.band = setup.band,
                              .first = sideFirst(setup.band, setup.first_rung, true),
                              .payload_bytes = setup.payload_bytes,
                              .full_rate = callLadder(setup)}),
              std::move(command.scripted)),
      reducer_(reducer),
      read_budget_(read_budget) {
    assert(setup.role == session::CallRole::Answerer);
}

bool DataReceiver::isData(const rx::RxEvent& event) {
    if (isDescriptor(event)) return true;  // an OFDM burst's head: its verdict, then the members
    return rx::isDataShape(event.modulation, event.code);
}

DataOutcome DataReceiver::event(const rx::RxEvent& event, SampleTime input_latency) {
    assert(isData(event));
    DataOutcome outcome;
    if (event.path_cfo) path_cfo_ = event.path_cfo;
    OpenBurst& burst = open_.of(event);
    outcome.rx_burst = burst.number;
    // A decoded descriptor announces the sender's epoch (link.md, The receiver adopts a re-cut from
    // the descriptor): a new one is adopted from its window base, a repeat is not read.
    if (event.kind == rx::RxEventKind::DescriptorDecoded && event.descriptor)
        (void)arq_.adopt(event.descriptor->move_epoch, event.descriptor->window_base,
                         wire::kWindowBaseBits);
    const MemberRead read = readMember(event);
    if (!isDescriptor(event)) {
        outcome.read = read;
        outcome.read->slot = static_cast<std::uint16_t>(
            std::count_if(burst.events.begin(), burst.events.end(),
                          [](const rx::RxEvent& e) { return !isDescriptor(e); }));
        outcome.read->information = event.evidence.data_evidence.information;
    }
    const bool refused = read.reading == MemberReading::Refused;
    outcome.evidence =
        read.reading == MemberReading::Decoded || event.kind == rx::RxEventKind::DescriptorDecoded;
    // A second burst's, not the first one's read again: it follows the first one's answer.
    const bool follows = event.evidence.start - input_latency > answered_from_.value_or(0);
    if (outcome.evidence && burst_closed_ && follows) caller_went_on_ = true;
    outcome.accepted = arq_.takeAccepted();
    for (const link::StreamPiece& piece : arq_.takeDelivered()) {
        file_.add(piece.offset, piece.bytes);
        outcome.covered.push_back(
            {.offset = piece.offset, .length = static_cast<std::uint32_t>(piece.bytes.size())});
    }
    burst.events.push_back(event);
    burst.refused.push_back(refused);
    if (event.last) {
        const auto before = marks();
        const bool may_be_asked = asked_code_.has_value();
        outcome.ack = close(open_.take(event), input_latency, outcome);
        if (outcome.ack) outcome.ack->rx_burst = outcome.rx_burst;
        outcome.expectation_changed = marks() != before || may_be_asked != asked_code_.has_value();
    }
    return outcome;
}

// A member's block into ARQ, if it decoded and parses. A descriptor, or a block of no data rung's
// size, reads as Failed (no data); a decoded block wire will not parse or that contradicts the
// stream held, as Refused.
MemberRead DataReceiver::readMember(const rx::RxEvent& event) {
    MemberRead read;
    const std::optional<RungCode> shape = rx::rungOfShape(event.modulation, event.code);
    const std::size_t block_bytes = shape ? dataBlockBytes(band_, *shape) : 0;
    if (event.kind != rx::RxEventKind::FrameDecoded || block_bytes == 0 ||
        event.info.size() != block_bytes)
        return read;
    std::vector<std::uint8_t> content(wire::contentBytes(block_bytes));
    wire::openInfoBlock(event.info, content);
    const std::optional<wire::DataFrame> frame = wire::parseData(content);
    if (!frame ||
        !arq_.belongs(frame->header.move_epoch, frame->header.seq, frame->header.from_origin)) {
        read.reading = MemberReading::Refused;
        return read;
    }
    const wire::DataHeader& header = frame->header;
    read = {.slot = 0,
            .reading = MemberReading::Decoded,
            .epoch = header.move_epoch,
            .seq = header.seq,
            .copies = event.copies};
    // A frame of an epoch not yet adopted is staged; a duplicate is still this call's DATA.
    const bool kept = arq_.receiveIn(
        header.move_epoch, header.seq,
        {.offset = header.offset,
         .bytes = std::vector<std::uint8_t>(frame->payload.begin(), frame->payload.end())});
    if (kept && !frame->payload.empty()) file_.observeEnd(header.offset + frame->payload.size());
    return read;
}

// A decoded descriptor alone still settles its rung (rule (b), engine.md): the commander follows
// it as it follows a member, so the next burst is expected there. Nothing is measured or answered.
void DataReceiver::closeOnDescriptor(const rx::RxEvent& head, SampleTime input_latency,
                                     DataOutcome& outcome) {
    if (head.kind != rx::RxEventKind::DescriptorDecoded || !head.descriptor) return;
    const RungCode rung = head.descriptor->rung;
    burst_clock_ratio_ = head.evidence.clock_ratio;
    burst_chirp_ = head.evidence.chirp_length;
    burst_members_ = announcedMembers(head);
    static_cast<void>(commander_.burst(anchorStart(head.evidence, band_) - input_latency,
                                       head.evidence.chirp_order == sync::ChirpOrder::DownUp,
                                       rung));
    settle(rung, false);
    outcome.scripted = wishes_.descriptorOnly(commander_, rung);
    side_.commanded(commander_.ackRung());
}

std::optional<AckJob> DataReceiver::close(const OpenBurst& burst, SampleTime input_latency,
                                          DataOutcome& outcome) {
    const std::vector<rx::RxEvent>& events = burst.events;
    reply_window_.reset();  // answered, or not: the window was that burst's
    const std::vector<bool>& refused = burst.refused;
    const ClosedBurst closed{
        .events = &events, .refused = &refused, .input_latency = input_latency};
    outcome.settled = settlementOf(closed, burst.number);
    burst_closed_ = true;
    if (caller_went_on_) asked_code_.reset();
    // An OFDM burst opens with its descriptor's verdict; the rung is its members' (M5 S3).
    const auto first_member = std::find_if(events.begin(), events.end(),
                                           [](const rx::RxEvent& e) { return !isDescriptor(e); });
    if (first_member == events.end()) {
        closeOnDescriptor(events.front(), input_latency, outcome);
        return std::nullopt;
    }
    const std::optional<RungCode> read_at =
        rx::rungOfShape(first_member->modulation, first_member->code);
    if (!read_at) return std::nullopt;
    const std::optional<RungCode> proven = provenRung(events, refused, *read_at);
    const rx::FrameEvidence& chirp = events.front().evidence;
    burst_clock_ratio_ = chirp.clock_ratio;
    burst_chirp_ = chirp.chirp_length;
    burst_members_ = announcedMembers(events.front());
    const RungCode highest = commander_.highestNamed();  // before the burst moves the commander
    const std::optional<SampleTime> end =
        commander_.burst(anchorStart(chirp, band_) - input_latency,
                         chirp.chirp_order == sync::ChirpOrder::DownUp, proven);
    // No end: the mark named no burst and no DATA decoded. rx read the chirp at its best guess of a
    // shape, which says nothing of the sender's rung; weighed, it could queue a command that a
    // later, unrelated ACK carries. Nothing is answered or learned.
    if (!end) return std::nullopt;
    // The peer had finished before this station's last answer could begin, so it heard that one:
    // the same transmission read again (its chirp found twice), neither answered nor weighed again.
    if (answered_from_ && *end <= *answered_from_) return std::nullopt;
    if (proven) settle(*proven, outcome.settled->decoded > 0);
    const bool nameless = namesCaller() && !caller();
    const tx::AckShape* shape = ackShapeOf(band_, proven, highest);
    wish(events, refused, *read_at, proven, outcome);
    side_.commanded(commander_.ackRung());
    if (shape == nullptr) return std::nullopt;
    // While the caller's name is owed, only a proven burst is answered, and only by a word that
    // owns to the hole at offset zero (link.md, The callsign item).
    if (nameless && !mustClose() && !(proven && arq_.atOrigin())) return std::nullopt;
    return answer(*shape, *end, closed, proven.value_or(*read_at));
}

// The answer to a burst that ends at `end`, from a sender at `own_rung`: its plan, the next
// burst's acquisition (anchor_optional) and anchor (next_short).
AckJob DataReceiver::answer(const tx::AckShape& shape, SampleTime end, ClosedBurst closed,
                            RungCode own_rung) {
    link::AckPlan plan =
        link::planAck(arq_, end, timing_, commander_.ackRung(), wire::DriveAdvice::Hold);
    if (mustClose()) plan.word.type = wire::AckType::Close;
    // Judged at the latest end the ACK can have (keyed within the answer envelope of its
    // not_before): the tracker's bound only grows, so the bit holds wherever it actually ends.
    const SampleTime latest_ack_end =
        plan.not_before + wire::kMaxAnswerLateness + shape.rendered_samples;
    plan.word.anchor_optional = anchorOptional(latest_ack_end, closed.input_latency);
    // Judged at the rung the ACK commands, or the sender's own without a command.
    const RungCode next_rung = plan.word.rung != kNoRung ? plan.word.rung : own_rung;
    const std::optional<HeardChirp> named_from =
        plan.word.type == wire::AckType::Ack
            ? nextBurstNamedFrom(band_, timing_, closed, next_rung, latest_ack_end)
            : std::nullopt;
    plan.word.next_short = named_from.has_value();
    answered_from_ = plan.not_before;
    return AckJob{.word = plan.word,
                  .key = ack_key_,
                  .shape = &shape,
                  .not_before = plan.not_before,
                  .named_from = named_from};
}

void DataReceiver::settle(RungCode rung, bool accepted) {
    const SideChange change = side_.settle(rung, accepted);
    if (change.crossing_failed) rate_.crossingFailed();
    if (change.crossing_held) rate_.crossingHeld();
    if (change.retire_command) commander_.retire();
    if (!change.enter) return;
    if (side_.ofdm())
        wishes_.enter(*change.enter);
    else
        rate_.enter(*change.enter);
}

// rate weighs the burst at the rung its events were read at, not the commander's, by the active
// side's controller: a burst read on the other side's shape weighs nothing.
void DataReceiver::wish(const std::vector<rx::RxEvent>& events, const std::vector<bool>& refused,
                        RungCode read_at, std::optional<RungCode> proven, DataOutcome& outcome) {
    // A burst the OFDM wishes do not close (a robust one): a script link dropped still ends.
    if (isRobust(read_at) || !side_.ofdm()) outcome.scripted = wishes_.reconcile(commander_);
    if (isRobust(read_at) == side_.ofdm()) return;
    if (!side_.ofdm()) {
        if (!commands_) return;
        std::vector<rate::FrameReading> readings;
        for (std::size_t i = 0; i < events.size(); ++i) {
            std::optional<rate::FrameReading> reading = rate::readingOf(events[i], read_at);
            if (!reading) continue;
            reading->decoded = reading->decoded && !refused[i];
            readings.push_back(*reading);
        }
        commander_.want(rate_.burst(read_at, readings));
        return;
    }
    const std::optional<wire::Descriptor> descriptor =
        events.front().kind == rx::RxEventKind::DescriptorDecoded ? events.front().descriptor
                                                                  : std::nullopt;
    const std::vector<rate::OfdmSlot> slots =
        ofdmSlots(events, refused,
                  descriptor ? std::optional<std::size_t>(descriptor->frames) : std::nullopt);
    const std::vector<link::StreamInterval> held = arq_.heldAhead();
    const std::vector<link::StreamInterval> claimed = arq_.claimed();
    std::optional<std::vector<std::size_t>> lacks = file_.missingRuns(held);
    std::optional<std::vector<std::size_t>> unclaimed = file_.missingRuns(claimed);
    const rate::OfdmBurstView view{
        .descriptor = descriptor ? std::optional<RungCode>(descriptor->rung) : std::nullopt,
        .read_rung = read_at,
        .slots = slots,
        .announced = descriptor ? descriptor->frames : std::size_t{0},
        .owed = lacks && unclaimed ? std::optional(rate::OwedRuns{
                                         .hold = std::move(*lacks),
                                         .unreported_frames = held.size() - claimed.size(),
                                         .change = std::move(*unclaimed)})
                                   : std::nullopt,
        .unreported_bytes = static_cast<double>(arq_.unreportedBytes())};
    outcome.scripted = wishes_.burst(commander_, view, proven);
}

std::pair<std::optional<RungCode>, std::optional<RungCode>> DataReceiver::marks() const {
    return {commander_.rungFor(false), commander_.rungFor(true)};
}

rx::Expectation DataReceiver::expectation() const {
    rx::Expectation expected;
    expected.read_budget = read_budget_;
    expected.controls = controlCodes(asked_code_);  // control_'s
    const std::uint32_t data = data_key_;
    // A DATA block of any rung under the call's data key (an OFDM call's rung moves with its
    // descriptor). A control frame still needs the code for its kind.
    expected.accepts = [control = control_, data](std::span<const std::uint8_t> info,
                                                  const fec::CodeSpec& code) {
        return rx::isDataCode(code) ? wire::infoBlockAccepts(info, &data) : control(info, code);
    };
    // Each mark's rung (link's RungCommander): a robust one as that order's burst, an OFDM one as
    // the OFDM burst, headed by the anchor in that order, its descriptor naming the rung and the
    // named rung read on its loss (the current mark's, where both marks name OFDM rungs). The
    // chirp order keeps the waveforms apart: every change touching a robust rung flips the mark,
    // so an OFDM rung and a robust rung never share one. A call has no type: with an OFDM burst
    // expected, the other order holds the robust rung nearest the boundary unless its mark names
    // one, its own order the rung two flips down (read on a lost descriptor), and every robust
    // shape besides (rate.md, The crossing and the connect pick).
    for (const bool mark : {false, true}) {
        const std::optional<RungCode> rung = commander_.rungFor(mark);
        if (!rung) continue;
        if (isRobust(*rung)) {
            (mark ? expected.down_up_burst : expected.burst) = burstExpectation(band_, *rung);
        } else if (!expected.ofdm_burst || mark == commander_.mark()) {
            expected.ofdm_burst = ofdmBurstExpectation(
                band_, *rung, mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown, me_,
                reducer_);
            expected.ofdm_burst->from = peer_;
            expected.ofdm_burst->window = streamWindow(band_, *rung, payload_bytes_);
            expected.ofdm_burst->reply_window = reply_window_;
            expected.ofdm_burst->accepts = expected.accepts;
        }
    }
    if (expected.ofdm_burst) {
        std::optional<rx::BurstExpectation>& across =
            expected.ofdm_burst->order == sync::ChirpOrder::DownUp ? expected.burst
                                                                   : expected.down_up_burst;
        if (!across) across = burstExpectation(band_, entryRung(band_, false));
        std::optional<rx::BurstExpectation>& same =
            expected.ofdm_burst->order == sync::ChirpOrder::DownUp ? expected.down_up_burst
                                                                   : expected.burst;
        if (const std::optional<RungCode> two_flips = sameOrderStepDown(band_); !same && two_flips)
            same = burstExpectation(band_, *two_flips);
    }
    for (const RungCode rung : robustRungsOf(band_))
        expected.other_bursts.push_back(burstExpectation(band_, rung));
    return expected;
}

SampleTime DataReceiver::openBurstAnswerBound(SampleTime input_latency) const {
    const std::optional<SampleTime> anchor = open_.latestAnchor(band_);
    if (!anchor) return 0;
    // The heard burst's first event, its anchor (or where it would start): the peer's lead is
    // already behind it, and from it the burst ends within the longest RF burst
    // (kMaxBurstSamples, not the wall span).
    return link::replyNotBefore(*anchor - input_latency + kMaxBurstSamples,
                                timing_.peer_deaf_after);
}

}  // namespace ultra::engine
