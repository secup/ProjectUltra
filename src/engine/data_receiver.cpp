#include "engine/data_receiver.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <optional>
#include <utility>

#include "engine/data_geometry.hpp"
#include "fec/codec.hpp"
#include "link/stream_piece.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/rx_event.hpp"
#include "session/chirp_naming.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

bool isDescriptor(const rx::RxEvent& event) {
    return event.kind == rx::RxEventKind::DescriptorDecoded ||
           event.kind == rx::RxEventKind::DescriptorLost;
}

// The trace counts members wire refused as undecoded, as rate does.
// The burst's last frame decoded and accepted, as a peer frame a name is read from: its air start,
// CFO and span. None when no frame of the burst decoded.
std::optional<HeardChirp> lastDecoded(const std::vector<rx::RxEvent>& events,
                                      const std::vector<bool>& refused, SampleTime input_latency) {
    for (std::size_t i = events.size(); i-- > 0;) {
        const rx::RxEvent& event = events[i];
        if (event.kind != rx::RxEventKind::FrameDecoded || refused[i] || isDescriptor(event))
            continue;
        return HeardChirp{.start = event.evidence.start - input_latency,
                          .cfo_hz = event.evidence.cfo_hz,
                          .span_hz = event.evidence.cfo_span_hz};
    }
    return std::nullopt;
}

BurstSettled settlementOf(const std::vector<rx::RxEvent>& events, const std::vector<bool>& refused,
                          std::uint32_t rx_burst, SampleTime input_latency) {
    assert(!events.empty());
    BurstSettled settled{.rx_burst = rx_burst,
                         .chirp_at = events.front().evidence.start - input_latency,
                         .read_rung = std::nullopt,
                         .descriptor_rung = std::nullopt,
                         .descriptor_epoch = std::nullopt,
                         .decoded = 0,
                         .failed = 0};
    for (std::size_t i = 0; i < events.size(); ++i) {
        const rx::RxEvent& event = events[i];
        if (isDescriptor(event)) {
            if (event.kind == rx::RxEventKind::DescriptorDecoded && event.descriptor) {
                settled.descriptor_rung = event.descriptor->rung;
                settled.descriptor_epoch = event.descriptor->move_epoch;
            }
            continue;
        }
        if (!settled.read_rung) settled.read_rung = rx::rungOfShape(event.modulation, event.code);
        const bool decoded = event.kind == rx::RxEventKind::FrameDecoded && !refused[i];
        ++(decoded ? settled.decoded : settled.failed);
    }
    return settled;
}

// The rung each side's controller is built at when the call starts on the other side: the side's
// rung nearest the boundary (rung 3, rung 4), meaningful only once the call enters it.
RungCode entryRung(bool ofdm) {
    return ofdm ? kOfdmRungCodes.front() : kRobustRungCodes.back();
}

// A step-down from the OFDM side flips the mark at each robust rung: the one just below the
// boundary rung heads its burst in the OFDM order (the boundary never heard). None at the floor.
std::optional<RungCode> sameOrderStepDown() {
    if (kRobustRungCodes.size() < 2) return std::nullopt;
    return kRobustRungCodes[kRobustRungCodes.size() - 2];
}

RungCode sideFirst(RungCode first, bool ofdm) {
    return isRobust(first) != ofdm ? first : entryRung(ofdm);
}

// The call's full rates (fullRate): the peer sends at its deaf-after, this station acks at its own.
rate::LadderRate callLadder(const session::DataSetup& setup) {
    return rate::ladderOf([setup](RungCode rung) {
        return fullRate(setup.band, rung, setup.peer_deaf_after, setup.deaf_after);
    });
}

// The OFDM controller with a policy, on the call's full rates. nullopt without a policy or a
// reducer; a policy make() refuses is a configuration the station's check refused first.
std::optional<rate::OfdmController> ofdmController(
    const rate::OfdmReducer* reducer, const std::optional<rate::OfdmRatePolicy>& policy,
    RungCode first, Band band, const rate::LadderRate& full_rate) {
    if (!reducer || !policy) return std::nullopt;
    std::optional<rate::OfdmController> controller = rate::OfdmController::make(
        *reducer,
        {.geometry = phy::ofdmOf(band), .first = first, .full_rate = full_rate, .policy = *policy});
    assert(controller.has_value());
    return controller;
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
    return proven ? &tx::ackShapeFor(*proven) : unprovenAckShape(band, highest);
}

}  // namespace

DataReceiver::DataReceiver(const session::DataSetup& setup, wire::StationHash me,
                           const rate::OfdmReducer* reducer, RateSetup command,
                           std::optional<rx::ReadBudget> read_budget)
    : me_(me),
      peer_(setup.peer),
      band_(setup.band),
      control_(session::Acceptance::FromPeer, me, setup.peer, std::nullopt, setup.keys),
      data_key_(wire::dataKey(wire::callPairKey(setup.peer, me, setup.keys.callee), setup.seq)),
      ack_key_(wire::ackKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq)),
      timing_{.my_deaf_after = setup.deaf_after, .peer_deaf_after = setup.peer_deaf_after},
      file_(setup.callsign_item ? setup.peer : wire::kNoStation, setup.payload_bytes),
      // The sender's burst in this station's samples (heardChirpToEnd, engine.md).
      commander_(setup.first_rung,
                 [this](RungCode rung) {
                     const auto members = burst_members_.value_or(dataWindow(band_, rung));
                     return heardChirpToEnd(band_, rung, members, burst_clock_ratio_, burst_chirp_);
                 }),
      side_(setup.first_rung),
      rate_(sideFirst(setup.first_rung, false), callLadder(setup)),
      commands_(command.commands),
      wishes_(ofdmController(reducer, command.commands ? command.policy : std::nullopt,
                             sideFirst(setup.first_rung, true), setup.band, callLadder(setup)),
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
    outcome.rx_burst = bursts_closed_ + 1;
    // rx closes every burst it opens with one `last`; a chirp before it ends one rx gave up.
    if (event.path_cfo) path_cfo_ = event.path_cfo;
    if (!burst_.empty() && burst_.front().evidence.start != event.evidence.start) {
        burst_.clear();
        refused_.clear();
    }
    // A decoded descriptor announces the sender's epoch (link.md, The receiver adopts a re-cut from
    // the descriptor): a new one is adopted from its window base, a repeat is not read.
    if (event.kind == rx::RxEventKind::DescriptorDecoded && event.descriptor)
        (void)arq_.adopt(event.descriptor->move_epoch, event.descriptor->window_base,
                         wire::kWindowBaseBits);
    const MemberRead read = readMember(event);
    if (!isDescriptor(event)) {
        outcome.read = read;
        outcome.read->slot = static_cast<std::uint16_t>(std::count_if(
            burst_.begin(), burst_.end(), [](const rx::RxEvent& e) { return !isDescriptor(e); }));
    }
    const bool refused = read.reading == MemberReading::Refused;
    outcome.evidence = read.reading == MemberReading::Decoded;
    outcome.accepted = arq_.takeAccepted();
    for (const link::StreamPiece& piece : arq_.takeDelivered()) {
        file_.add(piece.offset, piece.bytes);
        outcome.covered.push_back(
            {.offset = piece.offset, .length = static_cast<std::uint32_t>(piece.bytes.size())});
    }
    burst_.push_back(event);
    refused_.push_back(refused);
    if (event.last) {
        const auto before = marks();
        outcome.ack = close(input_latency, outcome);
        outcome.expectation_changed = marks() != before;
    }
    return outcome;
}

// A member's block into ARQ, if it decoded and parses. A descriptor, or a block of no data rung's
// size, reads as Failed (no data); a decoded block wire will not parse, as Refused.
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
    if (!frame) {
        read.reading = MemberReading::Refused;
        return read;
    }
    const wire::DataHeader& header = frame->header;
    read = {.slot = 0,
            .reading = MemberReading::Decoded,
            .epoch = header.move_epoch,
            .seq = header.seq};
    // A robust frame marked epoch_rebase starts its epoch at its own seq.
    if (header.epoch_rebase) (void)arq_.adopt(header.move_epoch, header.seq, 16);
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

void closeAck(AckJob& ack) {
    ack.word.type = wire::AckType::Close;
    ack.word.anchor_optional = false;
    ack.word.next_short = false;
    ack.named_from.reset();
}

std::optional<AckJob> DataReceiver::close(SampleTime input_latency, DataOutcome& outcome) {
    const std::vector<rx::RxEvent> events = std::exchange(burst_, {});
    reply_window_.reset();  // answered, or not: the window was that burst's
    const std::vector<bool> refused = std::exchange(refused_, {});
    outcome.settled = settlementOf(events, refused, ++bursts_closed_, input_latency);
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
    // No end: the mark named no burst and no DATA decoded. rx read the chirp at its best guess of
    // a shape, which says nothing of the sender's rung; weighed, it could queue a command that a
    // later, unrelated ACK carries (Codex on v2-engine-data). Nothing is answered or learned.
    if (!end) return std::nullopt;
    if (proven) settle(*proven, outcome.settled->decoded > 0);
    const tx::AckShape* shape = ackShapeOf(band_, proven, highest);
    wish(events, refused, *read_at, proven, outcome);
    side_.commanded(commander_.ackRung());
    if (shape == nullptr) return std::nullopt;
    link::AckPlan plan =
        link::planAck(arq_, *end, timing_, commander_.ackRung(), wire::DriveAdvice::Hold);
    if (mustClose()) plan.word.type = wire::AckType::Close;
    // Judged at the latest end the ACK can have (keyed within the answer envelope of its
    // not_before): the tracker's bound only grows, so the bit holds wherever it actually ends.
    plan.word.anchor_optional = anchorOptional(
        plan.not_before + wire::kMaxAnswerLateness + shape->rendered_samples, input_latency);
    const std::optional<HeardChirp> named_from = lastDecoded(events, refused, input_latency);
    if (named_from && plan.word.type == wire::AckType::Ack)
        plan.word.next_short = nameNext(plan.word.rung != kNoRung ? plan.word.rung
                                                                  : proven.value_or(*read_at),
                                        chirp.channel_snr_db) == sync::ChirpLength::Short;
    return AckJob{.word = plan.word,
                  .key = ack_key_,
                  .shape = shape,
                  .not_before = plan.not_before,
                  .rx_burst = bursts_closed_,
                  .named_from = plan.word.next_short ? named_from : std::nullopt};
}

// The next burst's anchor (sync.md, The receiver names it): at `rung`, the one this ACK commands
// or the sender's own, from this station's reading of the burst it answers, at what that burst
// lost costs the call (missedTurnSamples: the sender's wait for an ACK it cannot read, then the
// burst again behind the Full anchor).
sync::ChirpLength DataReceiver::nameNext(RungCode rung, double reading_db) const {
    return session::dataChirpFor(
        band_, rung, reading_db,
        missedTurnSamples(band_, rung, timing_.peer_deaf_after, timing_.my_deaf_after));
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

// rate weighs the burst at the rung its events were read at, not the commander's (Mac on #141),
// by the active side's controller: a burst read on the other side's shape weighs nothing.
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
    const rate::OfdmBurstView view{
        .descriptor = descriptor ? std::optional<RungCode>(descriptor->rung) : std::nullopt,
        .read_rung = read_at,
        .slots = slots,
        .announced = descriptor ? descriptor->frames : std::size_t{0}};
    outcome.scripted = wishes_.burst(commander_, view, proven);
}

std::pair<std::optional<RungCode>, std::optional<RungCode>> DataReceiver::marks() const {
    return {commander_.rungFor(false), commander_.rungFor(true)};
}

rx::Expectation DataReceiver::expectation() const {
    rx::Expectation expected;
    expected.read_budget = read_budget_;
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
            expected.ofdm_burst = ofdmBurstExpectation(*rung, mark);
            expected.ofdm_burst->accepts = expected.accepts;
        }
    }
    if (expected.ofdm_burst) {
        std::optional<rx::BurstExpectation>& across =
            expected.ofdm_burst->order == sync::ChirpOrder::DownUp ? expected.burst
                                                                   : expected.down_up_burst;
        if (!across) across = burstExpectation(band_, entryRung(false));
        std::optional<rx::BurstExpectation>& same =
            expected.ofdm_burst->order == sync::ChirpOrder::DownUp ? expected.down_up_burst
                                                                   : expected.burst;
        if (const std::optional<RungCode> two_flips = sameOrderStepDown(); !same && two_flips)
            same = burstExpectation(band_, *two_flips);
    }
    for (const RungCode rung : kRobustRungCodes)
        expected.other_bursts.push_back(burstExpectation(band_, rung));
    return expected;
}

rx::OfdmBurstExpectation DataReceiver::ofdmBurstExpectation(RungCode rung, bool mark) const {
    // tx's one definition of the descriptor (M5 S3), on the call's geometry.
    const tx::OfdmDescriptorShape descriptor = tx::ofdmDescriptorShape(phy::ofdmOf(band_));
    return rx::OfdmBurstExpectation{
        .geometry = &phy::ofdmOf(band_),
        .descriptor_shape = descriptor.shape,
        .descriptor_code = descriptor.code,
        .settled_rung = rung,
        .window = dataWindow(band_, rung),
        .from = peer_,
        .to = me_,
        .order = mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown,
        .accepts = {},
        .reducer = reducer_,
        .reply_window = reply_window_};
}

SampleTime DataReceiver::openBurstAnswerBound(SampleTime input_latency) const {
    if (burst_.empty()) return 0;
    // The heard burst's first event, its anchor (or where it would start): the peer's lead is
    // already behind it, and from it the burst ends within the longest RF burst
    // (kMaxBurstSamples, not the wall span).
    const SampleTime start = anchorStart(burst_.front().evidence, band_) - input_latency;
    return link::replyNotBefore(start + kMaxBurstSamples, timing_.peer_deaf_after);
}

}  // namespace ultra::engine
